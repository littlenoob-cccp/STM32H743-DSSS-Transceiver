#include "rx_pn_filter.h"
#include <math.h>
#include <string.h>

void RX_PnFilterReset(RxPnFilter *f)
{
    memset(f,0,sizeof *f);
}

static void append(RxPnFilter *f)
{
    f->points[f->next]=(RxPnFitPoint){f->epoch,f->offset};
    f->next=(f->next+1U)%f->capacity;
    if(f->used<f->capacity)++f->used;
}

static void seed(RxPnFilter *f,const RxCodeModel *raw,
                 unsigned capacity,unsigned span_epochs)
{
    RX_PnFilterReset(f);
    f->capacity=capacity;f->span_epochs=span_epochs;
    f->valid=true;
    f->model=*raw;
    f->last_tick=raw->ref_tick;
    f->last_delay=raw->delay_ticks;
    f->offset=raw->delay_ticks;
    append(f);
}

/* Fit epoch time minus nominal elapsed time, relative to the newest
 * sample. Centered sums keep the fit well-conditioned across TIM2 wrap.
 * A second pass winsorizes isolated phase residuals but retains real drift. */
static bool fit(const RxPnFilter *f,unsigned span_epochs,
                double *intercept,double *slope,bool robust)
{
    double sx=0.0,sy=0.0,sxx=0.0,sxy=0.0,minx=0.0,maxx=0.0;
    unsigned n=0;
    for(unsigned i=0;i<f->used;++i) {
        double x=(double)(f->points[i].epoch-f->epoch);
        if(x< -(double)span_epochs)continue;
        double y=f->points[i].offset-f->offset;
        if(robust) {
            const double pred=*intercept+*slope*x;
            const double e=y-pred;
            if(e>6.0)y=pred+6.0;
            else if(e< -6.0)y=pred-6.0;
        }
        if(n==0U||x<minx)minx=x;
        if(n==0U||x>maxx)maxx=x;
        sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;
        ++n;
    }
    if(n<6U||maxx-minx<12.0)return false;
    const double den=n*sxx-sx*sx;
    if(!(den>0.0))return false;
    *slope=(n*sxy-sx*sy)/den;
    *intercept=(sy-*slope*sx)/n;
    return true;
}

static bool estimate(const RxPnFilter *f,unsigned span_epochs,
                     RxCodeModel *m,double *residual)
{
    double intercept=0.0,slope=0.0;
    if(!fit(f,span_epochs,&intercept,&slope,false))return false;
    (void)fit(f,span_epochs,&intercept,&slope,true);
    double period=RX_FRAME_TICKS+slope;
    if(period<RX_FRAME_TICKS*0.9997)period=RX_FRAME_TICKS*0.9997;
    if(period>RX_FRAME_TICKS*1.0003)period=RX_FRAME_TICKS*1.0003;
    *m=(RxCodeModel){f->last_tick,RX_Wrap(f->last_delay+intercept,period),period};
    if(residual)*residual=-intercept;
    return true;
}

bool RX_PnFilterEstimate(const RxPnFilter *f,unsigned span_epochs,RxCodeModel *m)
{
    return f->valid&&estimate(f,span_epochs,m,NULL);
}

void RX_PnFilterObserve(RxPnFilter *f,const RxCodeModel *raw)
{
    RX_PnFilterObserveWindow(f,raw,RX_PN_FIT_POINTS,160U);
}

void RX_PnFilterObserveWindow(RxPnFilter *f,const RxCodeModel *raw,
                              unsigned capacity,unsigned span_epochs)
{
    if(!isfinite(raw->period_ticks)||!isfinite(raw->delay_ticks)||
       !(raw->period_ticks>0.0))return;
    if(capacity<6U||capacity>RX_PN_MAX_FIT_POINTS||span_epochs<12U)return;
    if(!f->valid||f->capacity!=capacity||f->span_epochs!=span_epochs) {
        seed(f,raw,capacity,span_epochs);return;
    }
    const int32_t dt=(int32_t)(raw->ref_tick-f->last_tick);
    if(dt==0)return;
    if(dt<0||dt>(int32_t)(RX_TIMER_HZ/20U)) {
        seed(f,raw,capacity,span_epochs);return;
    }
    /* Convert each wrapped code delay into an unwrapped ROM epoch.
       Sampling may skip entire frames; the nominal period suffices for
       determining the integer number of periods even at +/-300 ppm. */
    const double advance=dt+raw->delay_ticks-f->last_delay;
    const double epochs_d=advance/RX_FRAME_TICKS;
    const int32_t epochs=(int32_t)(epochs_d+(epochs_d>=0.0?0.5:-0.5));
    f->epoch+=epochs;
    f->offset+=advance-epochs*(double)RX_FRAME_TICKS;
    f->last_tick=raw->ref_tick;
    f->last_delay=raw->delay_ticks;
    append(f);

    if(!estimate(f,span_epochs,&f->model,&f->residual_ticks)) {
        /* Once fitted, a temporary lack of points is not a reason to
           replace the clean model with one noisy observation. */
        if(!f->ready)f->model=*raw;
        return;
    }
    f->ready=true;
}
