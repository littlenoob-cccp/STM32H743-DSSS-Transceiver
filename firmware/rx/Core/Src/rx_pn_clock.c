#include "rx_pn_clock.h"
#include <math.h>
#include <string.h>

static double limit(double x,double lo,double hi)
{
    return x<lo?lo:(x>hi?hi:x);
}

static double delay_at(const RxCodeModel *m,uint32_t now)
{
    return RX_Wrap(m->delay_ticks-(int32_t)(now-m->ref_tick),m->period_ticks);
}

/* Re-anchor a numerically controlled code clock without moving its phase.
 * Express its remaining cycle as a fraction, not an absolute delay, so
 * changing the period never injects a discrete phase step. */
static RxCodeModel advance_clock(const RxCodeModel *m,uint32_t now,double period)
{
    double fraction=delay_at(m,now)/m->period_ticks;
    return (RxCodeModel){now,fraction*period,period};
}

void RX_PnClockReset(RxPnClock *c)
{
    memset(c,0,sizeof *c);
}

static void acquire_clock(RxPnClock *c,const RxCodeModel *m,uint32_t now)
{
    c->model=advance_clock(m,now,m->period_ticks);
    c->rate_period_ticks=m->period_ticks;
    c->last_now=now;
    c->error_ticks=0.0;c->filtered_error_ticks=0.0;
    c->detector_ticks=0.0;c->fast_until=now;
    c->trim_ticks_per_period=0.0;
    c->far_count=0U;c->far_sign=0;c->fast=false;c->warming=false;c->fast_hold=false;
}

bool RX_PnClockObserve(RxPnClock *c,const RxCodeModel *raw,
                       double observed_delay_ticks,uint32_t now)
{
    if(!isfinite(raw->period_ticks)||!isfinite(raw->delay_ticks)||
       !isfinite(observed_delay_ticks)||
       raw->period_ticks<RX_FRAME_TICKS*0.9997||
       raw->period_ticks>RX_FRAME_TICKS*1.0003)return false;
    /* Fit the actual correlation peak, not the output of the fast code
       loop that is shared with carrier despreading. Long-term epoch
       differences therefore estimate rate without the old loop's lag. */
    RxCodeModel observed=*raw;
    observed.delay_ticks=observed_delay_ticks;
    RX_PnFilterObserveWindow(&c->measurement,&observed,192U,960U);
    if(!c->valid) {
        c->valid=true;
        acquire_clock(c,raw,now);
        return true;
    }
    /* Continue the existing fast acquisition until several code epochs
       can establish a real independent clock rate. One initial phase
       alignment is permitted here, before entering narrow tracking. */
    if(!c->ready) {
        if(c->measurement.ready) {
            acquire_clock(c,&c->measurement.model,now);
            c->ready=true;c->narrow_since=now;c->warming=true;
        } else acquire_clock(c,raw,now);
        return true;
    }
    int32_t delta=(int32_t)(now-c->last_now);
    if(delta<=0)return false;
    double dt=fmin(0.05,(double)delta/RX_TIMER_HZ);
    c->last_now=now;
    if(!c->measurement.ready) {
        /* A brief correlated-frame gap cannot move the hardware clock:
           hold the last command until a new rate/phase fit is available. */
        c->model=advance_clock(&c->model,now,c->model.period_ticks);
        return true;
    }
    /* A large coherent offset may be genuine, e.g. after handoff or a
       clock-rate change. Detect it from the actual correlations, not
       the slow regression, and require persistence before widening. */
    double instantaneous=RX_WrapSigned(observed_delay_ticks-
                             delay_at(&c->model,raw->ref_tick),c->model.period_ticks);
    c->detector_ticks+=dt/(0.035+dt)*limit(instantaneous-c->detector_ticks,-28.0,28.0);
    if(fabs(c->detector_ticks)>10.0) {
        int sign=c->detector_ticks>0.0?1:-1;
        if(sign!=c->far_sign) {c->far_count=1U;c->far_sign=sign;}
        else if(c->far_count<8U)++c->far_count;
    } else {c->far_count=0U;c->far_sign=0;}
    /* Keep the short window temporarily while the long window ages out
       a genuine clock change. The oscillator itself remains continuous. */
    if(c->far_count>=3U) {c->fast_until=now+RX_TIMER_HZ;c->fast_hold=true;}
    if(c->fast_hold&&(int32_t)(now-c->fast_until)>=0)c->fast_hold=false;
    if(c->warming&&(uint32_t)(now-c->narrow_since)>=RX_TIMER_HZ/5U)c->warming=false;
    c->fast=c->warming||c->fast_hold;
    RxCodeModel short_model;
    const RxCodeModel *m=&c->measurement.model;
    if(c->fast&&RX_PnFilterEstimate(&c->measurement,100U,&short_model))m=&short_model;
    const double present=delay_at(&c->model,now);
    const double target=delay_at(m,now);
    double e=RX_WrapSigned(target-present,c->model.period_ticks);
    c->error_ticks=e;
    const double rate_tau=c->fast?0.025:0.50;
    c->rate_period_ticks+=dt/(rate_tau+dt)*
                           (m->period_ticks-c->rate_period_ticks);
    const double phase_tau=c->fast?0.025:0.15;
    const double innovation=limit(e-c->filtered_error_ticks,
                                  c->fast?-60.0:-12.0,c->fast?60.0:12.0);
    c->filtered_error_ticks+=dt/(phase_tau+dt)*innovation;

    /* DLL/NCO steering: apply a phase correction as a SMALL rate change
       spread over many code periods, never as a new edge phase. The
       steady-state dead zone is 0.6 tick (3 ns). */
    double v=c->filtered_error_ticks;
    if(!c->fast) {
        const double magnitude=fmax(0.0,fabs(v)-0.6);
        v=v<0.0?-magnitude:magnitude;
    }
    const double correction_time=c->fast?0.045:0.40;
    const double trim_limit=c->fast?2.0:0.18;
    c->trim_ticks_per_period=limit(v*c->rate_period_ticks/
                                   (RX_TIMER_HZ*correction_time),-trim_limit,trim_limit);
    double commanded=limit(c->rate_period_ticks+c->trim_ticks_per_period,
                           RX_FRAME_TICKS*0.9997,RX_FRAME_TICKS*1.0003);
    c->model=advance_clock(&c->model,now,commanded);
    return true;
}
