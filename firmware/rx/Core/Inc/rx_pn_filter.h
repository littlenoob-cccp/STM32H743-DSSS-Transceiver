#ifndef RX_PN_FILTER_H
#define RX_PN_FILTER_H

#include "rx_tracking.h"

/* Output-only timebase estimator. Never feed this model back to RX_Track
 * or the carrier loop: those continue to use the raw tracking model. */
#define RX_PN_FIT_POINTS 48U
#define RX_PN_MAX_FIT_POINTS 192U
typedef struct {
    int64_t epoch;
    double offset;
} RxPnFitPoint;

typedef struct {
    RxCodeModel model;
    RxPnFitPoint points[RX_PN_MAX_FIT_POINTS];
    uint32_t last_tick;
    double last_delay, offset, residual_ticks;
    int64_t epoch;
    unsigned used, next, capacity, span_epochs;
    bool valid, ready;
} RxPnFilter;

void RX_PnFilterReset(RxPnFilter *f);
void RX_PnFilterObserve(RxPnFilter *f,const RxCodeModel *raw);
void RX_PnFilterObserveWindow(RxPnFilter *f,const RxCodeModel *raw,
                              unsigned capacity,unsigned span_epochs);
bool RX_PnFilterEstimate(const RxPnFilter *f,unsigned span_epochs,RxCodeModel *model);

#endif
