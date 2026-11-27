#include "rx_pn_filter.h"
#include "pn1000.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

typedef struct {
    uint32_t tick;
    uint16_t chip;
    bool started;
    unsigned samples;
    double square, peak, min, max;
} EdgeTrace;

static void trace(EdgeTrace *out,const RxCodeModel *model,uint32_t origin,
                  uint32_t now,uint32_t end,double period,double initial_delay)
{
    if(!out->started) {
        out->tick=RX_CodeFirstEdge(model,now+RX_TIMER_HZ/500U,&out->chip);
        out->started=true;
    }
    /* Model the schedule through the next observation, with 128 queued
       transition times already committed (roughly 250 us of lead). */
    const uint32_t queue_lead=RX_TIMER_HZ/4000U;
    while((int32_t)(out->tick-(end+queue_lead))<=0) {
        const double elapsed=(uint32_t)(out->tick-origin);
        const double expected=initial_delay+out->chip*period/RX_CODE_CHIPS+RX_CODE_CAL_TICKS;
        const double err=RX_WrapSigned(elapsed-expected,period);
        assert(F_PN1000[out->chip]!=F_PN1000[(out->chip+RX_CODE_CHIPS-1)%RX_CODE_CHIPS]);
        if(elapsed>0.30*RX_TIMER_HZ) {
            if(!out->samples)out->min=out->max=err;
            if(err>out->max)out->max=err;
            if(err<out->min)out->min=err;
            out->square+=err*err;
            if(fabs(err)>out->peak)out->peak=fabs(err);
            ++out->samples;
        }
        const uint16_t next=RX_CodeFollowingTransition(out->chip);
        const uint32_t tick=RX_CodeNextEdge(model,out->tick,out->chip,next);
        assert((int32_t)(tick-out->tick)>=150);
        out->tick=tick;
        out->chip=next;
    }
}

static void code_trace(double ppm,bool noisy)
{
    RxTracking t;RX_TrackingReset(&t);
    RxPnFilter f;RX_PnFilterReset(&f);
    EdgeTrace raw={0},smooth={0};
    const uint32_t origin=0xffff0000U;
    const double period=RX_FRAME_TICKS*(1.0+ppm/1e6);
    const double initial_delay=15343.0;
    uint32_t elapsed=0;
    for(unsigned n=0;n<1800U;++n) {
        const uint32_t tick=origin+elapsed;
        const double ideal=RX_Wrap(initial_delay-elapsed,period);
        const double noise=noisy?(5.0*sin(n*1.71)+3.0*sin(n*0.43)+
                         ((n%37==11)?20.0:((n%37==25)?-20.0:0.0))):0.0;
        RxObservation o={0};
        o.delay_samples=(float)(RX_Wrap(ideal+noise,period)/RX_SAMPLE_TICKS);
        o.frequency_hz=4000000.0f;
        o.phase_rad=0.7f;
        o.coherence=0.98f;
        RX_TrackingAccept(&t,tick,&o);
        const uint32_t next_elapsed=elapsed+RX_FRAME_TICKS*((n%19==0)?8U:((n%5==0)?3U:1U));
        if(t.locked) {
            RX_PnFilterObserve(&f,&t.code);
            trace(&raw,&t.code,origin,tick,origin+next_elapsed,period,initial_delay);
            trace(&smooth,&f.model,origin,tick,origin+next_elapsed,period,initial_delay);
        }
        elapsed=next_elapsed;
    }
    assert(f.ready&&t.locked&&raw.samples>10000&&smooth.samples>10000);
    const double scale=1e9/RX_TIMER_HZ;
    const double raw_rms=sqrt(raw.square/raw.samples)*scale;
    const double new_rms=sqrt(smooth.square/smooth.samples)*scale;
    printf("PN %s %+4.0f ppm: raw RMS %.2f ns / span %.2f ns, fit RMS %.2f ns / span %.2f ns / absolute peak %.2f ns\n",
           noisy?"noisy":"clean",ppm,raw_rms,(raw.max-raw.min)*scale,new_rms,(smooth.max-smooth.min)*scale,smooth.peak*scale);
    if(noisy) {
        assert(new_rms<raw_rms*0.5);
        assert(smooth.max-smooth.min<raw.max-raw.min);
    } else {
        assert(new_rms<raw_rms+2.0);
    }
    assert(smooth.peak<5.0); /* <=25 ns algorithmic peak, not end-to-end */
    assert(fabs(f.model.period_ticks-period)<3.0);
    /* A stale gap must discard pre-gap epochs, and re-arm with raw delay. */
    RxCodeModel restart=t.code;
    restart.ref_tick+=RX_TIMER_HZ/10U;
    RX_PnFilterObserve(&f,&restart);
    assert(!f.ready&&f.used==1U&&f.model.ref_tick==restart.ref_tick);
    RX_PnFilterReset(&f);
    assert(!f.valid&&!f.ready&&f.used==0U);
}

int main(void)
{
    code_trace(0.0,true);
    code_trace(+100.0,true);
    code_trace(-100.0,true);
    code_trace(+250.0,true);
    code_trace(-250.0,true);
    code_trace(0.0,false);
    code_trace(+250.0,false);
    code_trace(-250.0,false);
    puts("PASS: output-only PN fit, skipped observations, timer wrap and reset");
    return 0;
}
