#include "rx_pn_clock.h"
#include "pn1000.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

typedef struct {
    uint32_t tick;
    uint16_t chip;
    bool started;
    unsigned samples;
    double square,peak,min,max;
} Trace;

static void trace(Trace *t,const RxCodeModel *m,uint32_t origin,uint32_t now,
                  uint32_t end,double period,double initial)
{
    if(!t->started) {
        t->tick=RX_CodeFirstEdge(m,now+RX_TIMER_HZ/500U,&t->chip);
        t->started=true;
    }
    /* In hardware the circular DMA queue has already committed >128 us
       of edges. Continue the old queue before publishing the next model. */
    const uint32_t lead=RX_TIMER_HZ/4000U;
    while((int32_t)(t->tick-(end+lead))<=0) {
        double elapsed=(uint32_t)(t->tick-origin);
        double expected=initial+t->chip*period/RX_CODE_CHIPS+RX_CODE_CAL_TICKS;
        double e=RX_WrapSigned(elapsed-expected,period);
        if(elapsed>0.7*RX_TIMER_HZ) {
            if(!t->samples)t->min=t->max=e;
            t->min=fmin(t->min,e);t->max=fmax(t->max,e);
            t->peak=fmax(t->peak,fabs(e));t->square+=e*e;++t->samples;
        }
        const uint16_t next=RX_CodeFollowingTransition(t->chip);
        const uint32_t edge=RX_CodeNextEdge(m,t->tick,t->chip,next);
        assert((int32_t)(edge-t->tick)>=150);
        t->chip=next;t->tick=edge;
    }
}

static double fractional_delay(const RxCodeModel *m,uint32_t tick)
{
    return RX_Wrap(m->delay_ticks-(int32_t)(tick-m->ref_tick),m->period_ticks)/m->period_ticks;
}

static void run(double ppm,bool noisy)
{
    RxTracking tracking;RX_TrackingReset(&tracking);
    RxPnClock clock;RX_PnClockReset(&clock);
    RxPnFilter direct;RX_PnFilterReset(&direct);
    Trace old={0},fit={0},stable={0};
    const uint32_t origin=0xffff0000U;
    const double period=RX_FRAME_TICKS*(1.0+ppm/1e6);
    const double initial=15343.0;
    uint32_t elapsed=0;
    unsigned fast=0,locked=0;
    double phase_jump=0.0;
    for(unsigned n=0;n<1700U;++n) {
        const uint32_t tick=origin+elapsed;
        const double delay=RX_Wrap(initial-elapsed,period);
        /* Approximate the measured 19.5 ns RMS phase discriminator scale
           with bounded deterministic noise and isolated 50 ns excursions. */
        double noise=noisy?(4.0*sin(n*1.73)+2.2*sin(n*0.53)+1.5*sin(n*0.031)+
                      ((n%47==17)?-11.0:((n%53==30)?9.0:0.0))):0.0;
        RxObservation o={0};
        o.delay_samples=(float)(RX_Wrap(delay+noise,period)/RX_SAMPLE_TICKS);
        o.coherence=0.98f;o.frequency_hz=4000000.0f;o.phase_rad=0.2f;
        RX_TrackingAccept(&tracking,tick,&o);
        /* The board currently processes one 1 ms frame every ~6.6 ms.
           Use actual uneven frame intervals and 6 ms processing delay. */
        const unsigned frames=(n%19==0)?10U:((n%3==0)?7U:6U);
        const uint32_t next_elapsed=elapsed+frames*RX_FRAME_TICKS;
        const uint32_t now=tick+6U*RX_FRAME_TICKS,end=origin+next_elapsed+6U*RX_FRAME_TICKS;
        if(tracking.locked) {
            const bool prior_ready=clock.ready;
            const RxCodeModel prior=clock.model;
            assert(RX_PnClockObserve(&clock,&tracking.code,
                                     (double)o.delay_samples*RX_SAMPLE_TICKS,now));
            RX_PnFilterObserve(&direct,&tracking.code);
            if(prior_ready&&clock.ready) {
                double e=RX_WrapSigned(fractional_delay(&clock.model,now)-
                                       fractional_delay(&prior,now),1.0)*period;
                phase_jump=fmax(phase_jump,fabs(e));
            }
            if(elapsed>RX_TIMER_HZ) {++locked;if(clock.fast)++fast;}
            trace(&old,&tracking.code,origin,now,end,period,initial);
            trace(&fit,&direct.model,origin,now,end,period,initial);
            trace(&stable,&clock.model,origin,now,end,period,initial);
        }
        elapsed=next_elapsed;
    }
    assert(clock.ready&&stable.samples>10000U);
    const double scale=1e9/RX_TIMER_HZ;
    const double raw=sqrt(old.square/old.samples)*scale;
    const double previous=sqrt(fit.square/fit.samples)*scale;
    const double rms=sqrt(stable.square/stable.samples)*scale;
    printf("PN %s %+.0f ppm: raw %.2f ns RMS, direct fit %.2f ns RMS, continuous %.2f ns RMS / span %.2f ns / peak %.2f ns, fast %u/%u, phase step %.6f ns\n",
           noisy?"noisy":"clean",ppm,raw,previous,rms,(stable.max-stable.min)*scale,
           stable.peak*scale,fast,locked,phase_jump*scale);
    fflush(stdout);
    if(noisy)assert(rms<0.60*raw);
    else assert(rms<raw+3.0);
    assert(stable.peak<16.0); /* <=80 ns model-only margin around +100 ns */
    assert(phase_jump<1e-5);
    if(locked>0U)assert(fast<locked/10U+1U);
}

static void holdover(void)
{
    RxPnClock c;RX_PnClockReset(&c);
    const uint32_t origin=0xffff0000U;
    const double p=199998.0;
    for(unsigned i=0;i<100U;++i) {
        uint32_t elapsed=i*6U*RX_FRAME_TICKS;
        RxCodeModel m={origin+elapsed,RX_Wrap(15000.0-elapsed,p),p};
        RX_PnClockObserve(&c,&m,m.delay_ticks,m.ref_tick+6U*RX_FRAME_TICKS);
    }
    assert(c.ready);
    const RxCodeModel prev=c.model;
    const uint32_t next=c.last_now+RX_TIMER_HZ/10U; /* 100 ms measurement gap */
    const uint32_t elapsed=(uint32_t)(next-origin);
    RxCodeModel m={next,RX_Wrap(15000.0-elapsed,p),p};
    assert(RX_PnClockObserve(&c,&m,m.delay_ticks,next));
    assert(c.ready&&!c.measurement.ready);
    assert(fabs(RX_WrapSigned(fractional_delay(&prev,next)-
                              fractional_delay(&c.model,next),1.0))<1e-10);
    RX_PnClockReset(&c);assert(!c.ready&&!c.valid);
}

static void drift_and_wrap(void)
{
    RxPnClock c;RX_PnClockReset(&c);
    RxTracking tracking;RX_TrackingReset(&tracking);
    const uint32_t origin=0xfff00000U;
    RxCodeModel truth={origin,15000.0,199998.0};
    double peak=0.0,late_peak=0.0;
    unsigned fast_count=0,wrong_warmup=0;
    /* Run long enough to cross the 32-bit TIM2 clock wrap repeatedly.
       Model a modest but abrupt 0.2 ppm rate change at t=2.1 s;
       real temperature changes are normally more gradual. */
    for(unsigned i=0U;i<7200U;++i) {
        uint32_t tick=origin+i*6U*RX_FRAME_TICKS;
        double remain=fractional_delay(&truth,tick);
        if(i==350U)truth=(RxCodeModel){tick,remain*(199998.04),199998.04};
        else truth=(RxCodeModel){tick,remain*truth.period_ticks,truth.period_ticks};
        RxObservation o={0};
        /* Independent correlation noise at the same order as lab readings. */
        double noise=3.5*sin(i*1.71)+1.5*sin(i*0.73);
        o.delay_samples=(float)(RX_Wrap(truth.delay_ticks+noise,truth.period_ticks)/RX_SAMPLE_TICKS);
        o.phase_rad=0.1f;o.frequency_hz=4000000.0f;o.coherence=0.97f;
        RX_TrackingAccept(&tracking,tick,&o);
        if(!tracking.locked)continue;
        const uint32_t now=tick+6U*RX_FRAME_TICKS;
        assert(RX_PnClockObserve(&c,&tracking.code,
                                 (double)o.delay_samples*RX_SAMPLE_TICKS,now));
        double error=RX_WrapSigned(fractional_delay(&c.model,now)-
                                   fractional_delay(&truth,now),1.0)*truth.period_ticks*5.0;
        if(i>=350U&&i<1000U)peak=fmax(peak,fabs(error));
        if(i>=1000U) {
            late_peak=fmax(late_peak,fabs(error));
            if(c.warming)++wrong_warmup;
        }
        if(i>=350U&&c.fast)++fast_count;
    }
    printf("PN 0.2 ppm step: peak %.2f ns, settled peak %.2f ns, fast %u, spurious warmup %u\n",
           peak,late_peak,fast_count,wrong_warmup);
    fflush(stdout);
    assert(peak<95.0);
    assert(late_peak<30.0&&wrong_warmup==0U);
}

int main(void)
{
    run(-10,true);run(0,true);run(100,true);run(-100,true);
    run(250,true);run(-250,true);
    run(0,false);run(250,false);run(-250,false);
    holdover();
    drift_and_wrap();
    puts("PASS: continuous PN clock under measured-cadence skipped frames, clock offsets, phase continuity, wrap and holdover");
    return 0;
}
