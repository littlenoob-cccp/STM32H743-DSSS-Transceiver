#ifndef RX_PN_CLOCK_H
#define RX_PN_CLOCK_H

#include "rx_pn_filter.h"

/* Independent clock used ONLY by PF10. The code FFT, correlation,
 * tracking.code and AD9834 feedback path are not driven by this clock. */
typedef struct {
    RxPnFilter measurement;
    RxCodeModel model;
    double rate_period_ticks;
    double error_ticks;
    double filtered_error_ticks;
    double detector_ticks;
    double trim_ticks_per_period;
    uint32_t last_now, narrow_since, fast_until;
    unsigned far_count;
    int far_sign;
    bool valid, ready, fast, warming, fast_hold;
} RxPnClock;

void RX_PnClockReset(RxPnClock *c);
bool RX_PnClockObserve(RxPnClock *c,const RxCodeModel *raw,
                        double observed_delay_ticks,uint32_t now);

#endif
