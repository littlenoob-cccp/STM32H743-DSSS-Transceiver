#include "rx_app.h"
#include "rx_adc.h"
#include "rx_outputs.h"
#include "rx_tracking.h"
#include "ad9834.h"
#include "tjc_lock.h"
#include <math.h>

volatile RxDiagnostic rx_diag;
volatile RxDdsLogEntry rx_dds_log[RX_DDS_LOG_LENGTH];
volatile uint32_t rx_dds_log_total;
_Static_assert((RX_DDS_LOG_LENGTH & (RX_DDS_LOG_LENGTH - 1U)) == 0U,
               "DDS log length must be a power of two");
_Static_assert(sizeof(RxDdsLogEntry) == 32U, "DDS log layout used by SWD tools");
static RxAdcFrame sample_frame __attribute__((section(".rx_work"),aligned(32)));
static RxTracking tracking;
static RxDdsLoop dds;
static uint32_t last_frame_ms,feedback_started_ms,last_feedback_ms;
static uint32_t feedback_pending;

static void show_locks(void)
{
    uint32_t code=tracking.locked&&rx_pn_active&&rx_pn_started&&!rx_pn_fault;
    uint32_t carrier=tracking.locked&&dds.locked&&rx_diag.dds_feedback_ok;
    /* S1 remains available during acquisition. Expose A' only when the
       existing carrier loop has confirmed real input and feedback lock. */
    if(AD9834_SetAnalogOutput(carrier!=0U)!=HAL_OK)carrier=0U;
    rx_diag.code_locked=code;rx_diag.carrier_locked=carrier;
    rx_diag.dds_narrow_tracking=carrier&&dds.narrow_tracking;
    uint32_t on=(code?RX_CODE_LED_PIN:0U)|(carrier?RX_CARRIER_LED_PIN:0U);
    GPIOB->BSRR=on|((uint32_t)((RX_CODE_LED_PIN|RX_CARRIER_LED_PIN)&~on)<<16U);
}

static void drop_lock(void)
{
    RX_DdsScheduleStop();
    RX_CodeOutputStop();RX_FeedbackAbort();feedback_pending=0;
    RX_TrackingReset(&tracking);RX_DdsLoopReset(&dds);
    rx_diag.dds_feedback_ok=0;rx_diag.state=1;show_locks();
    /* No received carrier remains. Stop the idle digital oscillator as
       well; a new successful acquisition will program its real frequency. */
    (void)AD9834_SetTuningWord(0U);
}

HAL_StatusTypeDef RX_AppInit(void)
{
    RX_TrackingReset(&tracking);RX_DdsLoopReset(&dds);
    RX_DspInit();
    if(RX_OutputsInit()!=HAL_OK) {rx_diag.error=1;return HAL_ERROR;}
    if(AD9834_Init()!=HAL_OK) {rx_diag.error=2;return HAL_ERROR;}
    TJC_LockInit();
    if(RX_AdcInit()!=HAL_OK||RX_AdcStart()!=HAL_OK) {rx_diag.error=3;return HAL_ERROR;}
    last_frame_ms=HAL_GetTick();rx_diag.state=1;
    return HAL_OK;
}

static void frame_process(uint32_t tick)
{
    RxObservation o;
    bool was_valid=tracking.valid;
    uint32_t cycle=DWT->CYCCNT;
    bool ok;
    if(!tracking.valid) {++rx_diag.acquisitions;ok=RX_Acquire(sample_frame.samples,&o);}
    else {
        uint32_t delta=tick-tracking.code.ref_tick;
        /* Widen the tracking window after skipped DMA frames. */
        unsigned radius=4U+2U*(delta/RX_FRAME_TICKS);
        ok=RX_Track(sample_frame.samples,RX_TrackingDelayAt(&tracking,tick),(float)tracking.carrier_hz,radius,&o);
    }
    rx_diag.dsp_cycles=DWT->CYCCNT-cycle;
    ++rx_diag.frames;rx_diag.otr=(GPIOF->IDR&ADC_OTR_PIN)!=0U;
    rx_diag.minimum=o.minimum;rx_diag.maximum=o.maximum;
    rx_diag.adc_rms=o.rms_codes;rx_diag.coherence=o.coherence;
    if(!was_valid)rx_diag.peak_ratio=o.peak_ratio;
    if(ok&&!rx_diag.otr) {
        RX_TrackingAccept(&tracking,tick,&o);
        rx_diag.carrier_hz=(float)tracking.carrier_hz;
        rx_diag.code_delay_samples=o.delay_samples;
        rx_diag.code_period_ticks=(float)tracking.code.period_ticks;
        rx_diag.code_error_ns=(float)(tracking.code_error_ticks*(1e9/RX_TIMER_HZ));
        rx_diag.state=tracking.locked?3:2;
        if(tracking.locked) {
            if(!rx_pn_active) (void)RX_CodeOutputStart(&tracking.code,o.delay_samples);
            else RX_CodeOutputUpdate(&tracking.code,o.delay_samples);
        }
    } else {
        RX_TrackingReject(&tracking);
        if(was_valid&&!tracking.valid) {++rx_diag.losses;drop_lock();}
    }
}

static void log_dds_batch(uint32_t tick,uint32_t measured_ftw,bool valid,unsigned count)
{
    const uint32_t total = rx_dds_log_total;
    volatile RxDdsLogEntry *entry = &rx_dds_log[total & (RX_DDS_LOG_LENGTH - 1U)];
    entry->sequence = 0;
    __DMB();
    entry->tick = tick;
    entry->measured_ftw = measured_ftw;
    entry->applied_ftw = ad9834_frequency_word;
    entry->phase_error_rad = valid ? (float)dds.phase_error_rad : 0.0f;
    entry->control_phase_rad = valid ? (float)dds.control_phase_rad : 0.0f;
    entry->carrier_slew_hz_s = (float)tracking.carrier_slew_hz_s;
    entry->phase_word = ad9834_phase_word;
    entry->flags = valid ? RX_DDS_LOG_VALID |
                    (dds.locked ? RX_DDS_LOG_LOCKED : 0U) |
                    (dds.narrow_tracking ? RX_DDS_LOG_NARROW : 0U) |
                    (dds.wide_trim_active ? RX_DDS_LOG_WIDE_TRIM : 0U) |
                    (count<RX_FEEDBACK_EDGES ? RX_DDS_LOG_SHORT : 0U) |
                    (count<RX_FEEDBACK_SWEEP_EDGES ? RX_DDS_LOG_SETTLED_SHORT : 0U) |
                    (dds.wide_predictive ? RX_DDS_LOG_PREDICTIVE : 0U) : 0U;
    entry->movement_batches = valid ? dds.narrow_movement_count : 0U;
    __DMB();
    entry->sequence = total + 1U;
    __DMB();
    rx_dds_log_total = total + 1U;
}

/* Change the DDS between feedback batches so each batch measures one FTW
 * and phase word. Without S1, track provisional frequency without declaring lock. */
static void carrier_process(uint32_t now)
{
    RxFeedbackObservation observation;
    if(feedback_pending && RX_FeedbackTake(&observation)) {
        feedback_pending=0;last_feedback_ms=now;
        const uint32_t tick = observation.variable_word?observation.evaluated_tick:TIM2->CNT;
        const bool valid = RX_DdsLoopUpdate(&dds,&tracking,&observation,tick);
        if(valid) {
            rx_diag.dds_feedback_ok=1;
            rx_diag.dds_measured_hz=(float)dds.measured_hz;
            rx_diag.phase_error_rad=(float)dds.phase_error_rad;
            RxDdsRampPlan ramp;
            if(!RX_DdsLoopRampPlan(&dds,&ramp)||!RX_DdsSchedulePublish(&ramp)) {
                RX_DdsScheduleStop();
                uint32_t command=RX_DdsLoopTuningWord(&dds,ad9834_frequency_word);
                (void)AD9834_SetTuningWord(command);
                AD9834_AdjustPhase(dds.phase_steps);
            }
            rx_diag.dds_command_hz=(float)(ad9834_frequency_word * dds.mclk_hz / 268435456.0);
        } else {RX_DdsScheduleStop();rx_diag.dds_feedback_ok=0;dds.locked=false;}
        log_dds_batch(tick,observation.tuning_word,valid,observation.sample_count);
    } else if(feedback_pending && (rx_feedback_fault || (uint32_t)(now-feedback_started_ms)>RX_FEEDBACK_TIMEOUT_MS)) {
        RX_DdsScheduleStop();RX_FeedbackAbort();feedback_pending=0;last_feedback_ms=now;
        if(!rx_feedback_fault) ++rx_diag.feedback_timeouts;
        rx_diag.dds_feedback_ok=0;dds.locked=false;dds.good=0;
        dds.acquire_phase_count=0;
        dds.narrow_movement_count=0;
        dds.wide_stable_batches=0;
        dds.wide_trim_active=false;
        dds.wide_predictive=false;
        RX_PredictorReset(&dds.predictor);
        log_dds_batch(TIM2->CNT,ad9834_frequency_word,false,0U);
    }
    if(!tracking.valid || feedback_pending || (uint32_t)(now-last_feedback_ms)<1U)return;
    if(!rx_diag.dds_feedback_ok) {
        RX_DdsScheduleStop();
        rx_diag.dds_command_hz=(float)tracking.carrier_hz;
        (void)AD9834_SetTuningWord(RX_DdsTuningWord(tracking.carrier_hz,dds.mclk_hz));
    }
    if(RX_FeedbackStart(ad9834_frequency_word,RX_DdsLoopFeedbackCount(&dds,&tracking))) {
        feedback_pending=1;feedback_started_ms=now;
    }
}

void RX_AppProcess(void)
{
    uint32_t now=HAL_GetTick();
    uint32_t tick;
    if(RX_AdcTake(&sample_frame,&tick)) {
        last_frame_ms=now;frame_process(tick);
        now=HAL_GetTick();
    }
    if(rx_adc_fault||(uint32_t)(now-last_frame_ms)>50U) {
        ++rx_diag.adc_restarts;drop_lock();
        if(RX_AdcStart()!=HAL_OK)rx_diag.error=4;
        last_frame_ms=HAL_GetTick();
    }
    /* If a compare DMA deadline was missed, do not leave B' falsely locked
       at a static level until the 32-bit timer wraps. Re-arm from next frame. */
    if(rx_pn_active && (int32_t)(TIM2->CNT-TIM2->CCR1)>2000) {
        RX_CodeOutputStop();rx_pn_fault=0x80000U;
    }
    RX_CodeOutputService();
    carrier_process(now);show_locks();
    TJC_LockService(rx_diag.carrier_locked != 0U, rx_diag.code_locked != 0U);
}
