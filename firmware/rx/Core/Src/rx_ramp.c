#include "rx_ramp.h"
#include <math.h>

uint32_t RX_DdsRampWordAt(const RxDdsRampPlan *p,uint32_t tick)
{
    const int32_t age=(int32_t)(tick-p->tick);
    if(age<0 || (uint32_t)age>RX_DDS_RAMP_MAX_AGE_TICKS ||
       !isfinite(p->frequency_hz)||!isfinite(p->rate_hz_s)||
       !isfinite(p->mclk_hz)||p->mclk_hz<=0.0)
        return 0U;
    /* A constant word realizes the mean frequency over its coming hold.
       Advance the phase continuously; never reset the DDS accumulator. */
    double dt=((double)age+0.5*RX_DDS_RAMP_PERIOD_TICKS)/RX_TIMER_HZ;
    double hz=p->frequency_hz+p->rate_hz_s*dt;
    hz=fmin(RX_CARRIER_HZ+10000.0,fmax(RX_CARRIER_HZ-10000.0,hz));
    return (uint32_t)llround(268435456.0*hz/p->mclk_hz);
}

void RX_DdsHistoryStart(RxDdsWordHistory *h,uint32_t tick,uint32_t word)
{
    h->start_tick=tick;h->initial_word=word;h->count=0U;h->overflow=false;
}

bool RX_DdsHistoryAppend(RxDdsWordHistory *h,uint32_t tick,uint32_t word)
{
    if(h->overflow||h->count>=RX_DDS_HISTORY_CAPACITY||!word) {
        h->overflow=true;
        return false;
    }
    const uint32_t last=h->count?h->events[h->count-1U].tick:h->start_tick;
    if((int32_t)(tick-last)<0||(uint32_t)(tick-h->start_tick)>RX_TIMER_HZ/10U) {
        h->overflow=true;
        return false;
    }
    h->events[h->count++]=(RxDdsWordEvent){tick,word};
    return true;
}

void RX_DdsHistoryCursorInit(RxDdsHistoryCursor *c,const RxDdsWordHistory *h)
{
    *c=(RxDdsHistoryCursor){h->start_tick,h->initial_word,0U,0U};
}

bool RX_DdsHistoryAdvance(RxDdsHistoryCursor *c,const RxDdsWordHistory *h,uint32_t tick)
{
    if(h->overflow||!c->word||h->count>RX_DDS_HISTORY_CAPACITY||
       (int32_t)(tick-c->tick)<0||(uint32_t)(tick-h->start_tick)>RX_TIMER_HZ/10U)
        return false;
    while(c->next<h->count&&(int32_t)(tick-h->events[c->next].tick)>=0) {
        const RxDdsWordEvent *e=&h->events[c->next++];
        if((int32_t)(e->tick-c->tick)<0||!e->word)return false;
        c->word_ticks+=(uint64_t)c->word*(uint32_t)(e->tick-c->tick);
        c->tick=e->tick;c->word=e->word;
    }
    c->word_ticks+=(uint64_t)c->word*(uint32_t)(tick-c->tick);
    c->tick=tick;
    return true;
}
