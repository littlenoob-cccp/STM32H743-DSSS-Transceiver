#ifndef RX_PREDICTOR_H
#define RX_PREDICTOR_H

#include "rx_config.h"
#include <stdbool.h>
#include <stdint.h>

/* State is phase in cycles, frequency offset in Hz, and frequency rate
 * in Hz/s, all referred to the input ADC observation's TIM2 timestamp. */
typedef struct {
    double x[3];
    double p[3][3];
    uint32_t tick;
    unsigned observations;
    bool valid;
} RxCarrierPredictor;

void RX_PredictorReset(RxCarrierPredictor *k);
bool RX_PredictorObserve(RxCarrierPredictor *k,uint32_t tick,double phase_rad,
                         double frequency_hz,double initial_slew_hz_s);
bool RX_PredictorAt(const RxCarrierPredictor *k,uint32_t tick,
                    double *phase_rad,double *frequency_hz,double *slew_hz_s);

#endif
