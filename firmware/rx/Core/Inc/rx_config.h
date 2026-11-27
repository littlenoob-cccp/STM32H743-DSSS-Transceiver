#ifndef RX_CONFIG_H
#define RX_CONFIG_H

/* Independent receiver: use the existing 25 MHz H743 clock and AD9226 PCB. */
#define RX_TIMER_HZ             200000000UL
#define RX_TJC_BAUD_RATE          115200U /* UART7 PB4 TX / PB3 RX, 8N1 */
#define RX_SAMPLE_RATE          20000000UL
#define RX_CHIP_RATE             1000000UL
#define RX_CODE_CHIPS            1000U
#define RX_SAMPLES_PER_CHIP      (RX_SAMPLE_RATE / RX_CHIP_RATE)
#define RX_FRAME_SAMPLES         (RX_CODE_CHIPS * RX_SAMPLES_PER_CHIP)
#define RX_SAMPLE_TICKS          (RX_TIMER_HZ / RX_SAMPLE_RATE)
#define RX_FRAME_TICKS           (RX_FRAME_SAMPLES * RX_SAMPLE_TICKS)
#define RX_CARRIER_HZ            4000000.0
#define RX_FREQ_SEARCH_HZ        7000.0

/* Keep the successful AD9226 DCMI edge setting from the original project. */
#define RX_DCMI_FALLING_EDGE     0U
#define RX_ADC_OFFSET_BINARY     1U

/* Timestamp of first accepted pixel relative to PF11 falling: estimated,
 * MUST calibrate on hardware. ADC has seven conversion clocks; same-edge
 * DCMI capture normally reads the preceding output word (one extra clock).
 * Cable, analog input and DDS modulator delays are included in B' calibration. */
#define RX_DCMI_GATE_TICKS       20
#define RX_ADC_PIPELINE_SAMPLES  8
#define RX_CODE_CAL_TICKS       (-28)    /* 240 ns measured lag - 140 ns advance = +100 ns target */
#define RX_DDS_MCLK_HZ           75000000.0
#ifndef RX_DDS_NARROW_PI
#define RX_DDS_NARROW_PI          1U /* 0: legacy PLL without the removed FLL */
#endif
#ifndef RX_DDS_WIDE_TRIM
#define RX_DDS_WIDE_TRIM          1U /* 0: compare with previous wide loop */
#endif
#ifndef RX_DDS_WIDE_TRIM_STEP_HZ
#define RX_DDS_WIDE_TRIM_STEP_HZ  1.00 /* Settled-wide correction, not total FTW change */
#endif
#ifndef RX_DDS_WIDE_FAST_FEEDBACK
#define RX_DDS_WIDE_FAST_FEEDBACK 1U /* 0: use the original batch length throughout */
#endif
/* Keep an 8.192 ms nominal batch while observing two quantization positions
 * at 4 MHz / 75 MHz instead of repeatedly observing the same one. */
#define RX_FEEDBACK_DIV          2U
#define RX_FEEDBACK_EDGES        (32768U / RX_FEEDBACK_DIV)
#define RX_FEEDBACK_SWEEP_EDGES  (RX_FEEDBACK_EDGES / 2U)
#ifndef RX_FEEDBACK_FAST_EDGES
#define RX_FEEDBACK_FAST_EDGES   (3U * RX_FEEDBACK_EDGES / 8U)
#endif
#ifndef RX_DDS_FAST_CLOCK_FILTER
#define RX_DDS_FAST_CLOCK_FILTER 1U /* attenuate noisy frequency fits on very short batches */
#endif
#ifndef RX_DDS_WIDE_SLEW_TAU_S
#define RX_DDS_WIDE_SLEW_TAU_S   0.040
#endif
#ifndef RX_DDS_WIDE_FREQ_BLEND
#define RX_DDS_WIDE_FREQ_BLEND   0.30
#endif
#ifndef RX_DDS_PREDICTIVE
#define RX_DDS_PREDICTIVE        1U
#endif
#ifndef RX_DDS_RAMP_SCHEDULE
#define RX_DDS_RAMP_SCHEDULE     1U /* fixed-rate DDS updates, only in settled wide mode */
#endif
#ifndef RX_DDS_RAMP_PERIOD_TICKS
#define RX_DDS_RAMP_PERIOD_TICKS (RX_TIMER_HZ / 500U) /* 2 ms */
#endif
#define RX_DDS_RAMP_MAX_AGE_TICKS (RX_TIMER_HZ / 25U)
#ifndef RX_PREDICTOR_JERK_PSD
#define RX_PREDICTOR_JERK_PSD    1500.0
#endif
#ifndef RX_PREDICTOR_PHASE_VAR
#define RX_PREDICTOR_PHASE_VAR   0.0001
#endif
#ifndef RX_PREDICTOR_FREQ_VAR
#define RX_PREDICTOR_FREQ_VAR    4.0
#endif
#define RX_FEEDBACK_TIMEOUT_MS   35U
#define RX_EDGE_QUEUE            128U
#ifndef RX_PN_CONTINUOUS_CLOCK
#define RX_PN_CONTINUOUS_CLOCK   1U /* 0: exact original PF10 model */
#endif

#define RX_MIN_RMS_CODES         6.0f
#define RX_MIN_COHERENCE         0.42f
#define RX_MIN_ACQUIRE_RATIO     1.55f
#define RX_LOCK_GOOD_FRAMES      3U
#define RX_LOCK_BAD_FRAMES       3U
#define RX_PI                    3.14159265358979323846
#define RX_TWO_PI                (2.0 * RX_PI)

#endif
