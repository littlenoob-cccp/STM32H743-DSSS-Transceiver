#ifndef RX_DSP_H
#define RX_DSP_H
#include <stdint.h>
#include <stdbool.h>
#include "rx_config.h"

typedef struct {
    float delay_samples; /* first local chip-0 relative to sample zero, modulo 20000 */
    float frequency_hz;  /* absolute input frequency, in receiver clock units */
    float phase_rad;     /* carrier cosine phase at middle of observation block */
    float coherence;
    float peak_ratio;
    float rms_codes;
    uint16_t minimum, maximum;
} RxObservation;

void RX_DspInit(void);
bool RX_Acquire(const uint16_t data[RX_FRAME_SAMPLES], RxObservation *out);
bool RX_Track(const uint16_t data[RX_FRAME_SAMPLES], float predicted_delay,
              float predicted_frequency, unsigned search_radius, RxObservation *out);
double RX_Wrap(double x, double period);
double RX_WrapSigned(double x, double period);

#endif
