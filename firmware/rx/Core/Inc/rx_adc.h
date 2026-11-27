#ifndef RX_ADC_H
#define RX_ADC_H
#include "main.h"
#include <stdbool.h>
extern volatile uint32_t rx_adc_produced, rx_adc_dropped, rx_adc_fault;
extern volatile uint32_t rx_adc_epoch_tick, rx_adc_gate_bracket_ticks;
extern volatile uint32_t rx_adc_copy_cycles;
typedef union {
    uint32_t words[RX_FRAME_SAMPLES / 2U];
    uint16_t samples[RX_FRAME_SAMPLES];
} RxAdcFrame;
HAL_StatusTypeDef RX_AdcInit(void);
HAL_StatusTypeDef RX_AdcStart(void);
void RX_AdcStop(void);
bool RX_AdcTake(RxAdcFrame *frame, uint32_t *sample_tick);
#endif
