#ifndef RX_OUTPUTS_H
#define RX_OUTPUTS_H
#include "main.h"
#include "rx_tracking.h"
extern volatile uint32_t rx_pn_active,rx_pn_fault,rx_feedback_fault;
extern volatile uint32_t rx_pn_started;
extern volatile uint32_t rx_pn_clock_ready,rx_pn_clock_updates,rx_pn_clock_fast,rx_pn_clock_cycles;
extern volatile float rx_pn_clock_error_ns,rx_pn_clock_filtered_ns,rx_pn_clock_trim_ns;
extern volatile double rx_pn_clock_base_period,rx_pn_clock_command_period;
HAL_StatusTypeDef RX_OutputsInit(void);
HAL_StatusTypeDef RX_CodeOutputStart(const RxCodeModel *model,float observed_delay_samples);
void RX_CodeOutputUpdate(const RxCodeModel *model,float observed_delay_samples);
void RX_CodeOutputStop(void);
void RX_CodeOutputService(void);
bool RX_FeedbackStart(uint32_t ftw, unsigned count);
bool RX_FeedbackTake(RxFeedbackObservation *observation);
void RX_FeedbackAbort(void);
bool RX_FeedbackBusy(void);
bool RX_DdsSchedulePublish(const RxDdsRampPlan *plan);
void RX_DdsScheduleStop(void);
extern volatile uint32_t rx_dds_scheduler_ticks,rx_dds_scheduler_writes,
                         rx_dds_scheduler_late,rx_dds_scheduler_stale,
                         rx_dds_scheduler_max_cycles,rx_dds_feedback_cycles;
#endif
