#ifndef RX_APP_H
#define RX_APP_H
#include "main.h"

typedef struct {
    uint32_t state;          /* 0 boot, 1 acquisition, 2 confirmation, 3 tracking */
    uint32_t error;
    uint32_t frames,acquisitions,losses,adc_restarts;
    uint32_t code_locked,carrier_locked,dds_feedback_ok;
    uint32_t otr,minimum,maximum,dsp_cycles;
    float adc_rms,coherence,peak_ratio,carrier_hz,dds_measured_hz,dds_command_hz;
    float phase_error_rad,code_delay_samples,code_period_ticks,code_error_ns;
    uint32_t feedback_timeouts;
    uint32_t dds_narrow_tracking; /* 1 fixed-frequency smoothing, 0 wide tracking */
} RxDiagnostic;
extern volatile RxDiagnostic rx_diag;

#define RX_DDS_LOG_LENGTH 256U
#define RX_DDS_LOG_VALID  0x01U
#define RX_DDS_LOG_LOCKED 0x02U
#define RX_DDS_LOG_NARROW 0x04U
#define RX_DDS_LOG_WIDE_TRIM 0x10U
#define RX_DDS_LOG_SHORT     0x20U
#define RX_DDS_LOG_SETTLED_SHORT 0x40U
#define RX_DDS_LOG_PREDICTIVE 0x80U

typedef struct {
    uint32_t sequence; /* Written last. Zero means this slot is being updated. */
    uint32_t tick;
    uint32_t measured_ftw;
    uint32_t applied_ftw;
    float phase_error_rad;
    float control_phase_rad;
    float carrier_slew_hz_s;
    uint16_t phase_word;
    uint8_t flags;
    uint8_t movement_batches;
} RxDdsLogEntry;
extern volatile RxDdsLogEntry rx_dds_log[RX_DDS_LOG_LENGTH];
extern volatile uint32_t rx_dds_log_total;

HAL_StatusTypeDef RX_AppInit(void);
void RX_AppProcess(void);
#endif
