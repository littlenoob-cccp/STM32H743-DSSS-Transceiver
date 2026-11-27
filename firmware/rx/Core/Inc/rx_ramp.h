#ifndef RX_RAMP_H
#define RX_RAMP_H
#include "rx_config.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t tick;
    double frequency_hz;
    double rate_hz_s;
    double mclk_hz;
} RxDdsRampPlan;

typedef struct { uint32_t tick,word; } RxDdsWordEvent;
#define RX_DDS_HISTORY_CAPACITY 40U
typedef struct {
    uint32_t start_tick,initial_word;
    unsigned count;
    bool overflow;
    RxDdsWordEvent events[RX_DDS_HISTORY_CAPACITY];
} RxDdsWordHistory;

typedef struct {
    uint32_t tick,word;
    unsigned next;
    uint64_t word_ticks;
} RxDdsHistoryCursor;

uint32_t RX_DdsRampWordAt(const RxDdsRampPlan *plan,uint32_t tick);
void RX_DdsHistoryStart(RxDdsWordHistory *h,uint32_t tick,uint32_t word);
bool RX_DdsHistoryAppend(RxDdsWordHistory *h,uint32_t tick,uint32_t word);
void RX_DdsHistoryCursorInit(RxDdsHistoryCursor *c,const RxDdsWordHistory *h);
bool RX_DdsHistoryAdvance(RxDdsHistoryCursor *c,const RxDdsWordHistory *h,uint32_t tick);
#endif
