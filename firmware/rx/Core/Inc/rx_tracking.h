#ifndef RX_TRACKING_H
#define RX_TRACKING_H
#include "rx_dsp.h"
#include "rx_predictor.h"
#include "rx_ramp.h"

/* One timebase: unsigned 32-bit TIM2 at 200 MHz. All intervals are less
 * than half a wrap; use signed differences for time arithmetic. */
typedef struct {
    uint32_t ref_tick;
    double delay_ticks;
    double period_ticks;
} RxCodeModel;

typedef struct {
    RxCodeModel code;
    uint32_t carrier_tick;
    double carrier_phase;
    double carrier_hz;
    double carrier_coarse_hz;
    double carrier_slew_hz_s;
    double code_error_ticks;
    double carrier_error_rad;
    unsigned good, bad;
    bool valid, locked;
} RxTracking;

void RX_TrackingReset(RxTracking *t);
void RX_TrackingAccept(RxTracking *t, uint32_t sample_tick, const RxObservation *o);
void RX_TrackingReject(RxTracking *t);
float RX_TrackingDelayAt(const RxTracking *t, uint32_t sample_tick);
double RX_TrackingPhaseAt(const RxTracking *t, uint32_t tick);

/* Generate edges only for transitions of the local ROM, never input bits. */
uint16_t RX_CodeFollowingTransition(uint16_t chip);
uint32_t RX_CodeFirstEdge(const RxCodeModel *m, uint32_t after, uint16_t *chip);
uint32_t RX_CodeNextEdge(const RxCodeModel *m, uint32_t last_tick, uint16_t previous_chip,
                         uint16_t next_chip);

typedef struct {
    uint32_t midpoint_tick;
    double midpoint_fraction;
    double frequency_hz;
    uint32_t tuning_word;
    unsigned sample_count;
    /* Variable-FTW observations reference the mean measured S1 edge phase
       via the integral of the actual word history up to evaluated_tick. */
    bool variable_word;
    uint32_t evaluated_tick;
    double word_ticks_from_center;
} RxFeedbackObservation;

bool RX_FeedbackAnalyze(const uint32_t *timestamps, unsigned count,
                        uint32_t tuning_word, RxFeedbackObservation *observation);
bool RX_FeedbackAnalyzeVariable(const uint32_t *timestamps,unsigned count,
                        const RxDdsWordHistory *history,uint32_t evaluated_tick,
                        RxFeedbackObservation *observation);

typedef struct {
    double mclk_hz;
    double measured_hz;
    double phase_error_rad;
    double requested_hz;
    double frequency_bias_hz;
    double filtered_target_hz;
    double narrow_base_hz;
    double control_phase_rad;
    double acquire_phase_rad;
    double wide_trim_hz;
    double wide_input_hz;
    double wide_slew_hz_s;
    double wide_period_s;
    uint32_t last_mid_tick;
    uint32_t control_phase_tick;
    bool have_mid;
    bool narrow_tracking;
    bool wide_trim_active;
    bool wide_predictive;
    bool phase_adjusted;
    uint8_t acquire_phase_count;
    uint8_t narrow_movement_count;
    uint8_t wide_stable_batches;
    int8_t narrow_movement_direction;
    int16_t phase_steps;
    unsigned good, bad;
    bool locked;
    RxCarrierPredictor predictor;
} RxDdsLoop;
void RX_DdsLoopReset(RxDdsLoop *d);
bool RX_DdsLoopUpdate(RxDdsLoop *d, const RxTracking *t,
                      const RxFeedbackObservation *feedback, uint32_t now_tick);
uint32_t RX_DdsTuningWord(double requested_hz, double mclk);
uint32_t RX_DdsLoopTuningWord(const RxDdsLoop *d, uint32_t applied_word);
unsigned RX_DdsLoopFeedbackCount(const RxDdsLoop *d, const RxTracking *t);
bool RX_DdsLoopRampPlan(const RxDdsLoop *d,RxDdsRampPlan *plan);
#endif
