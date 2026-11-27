#ifndef __APP_AD9959_H
#define __APP_AD9959_H

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

HAL_StatusTypeDef APP_AD9959_Init(void);
void APP_AD9959_Process(void);

extern volatile uint32_t app_ad9959_apply_count;
extern volatile uint32_t app_ad9959_run_count;
extern volatile uint32_t app_ad9959_stop_count;
extern volatile uint32_t app_ad9959_last_frequency;
extern volatile uint16_t app_ad9959_last_amplitude;
extern volatile uint16_t app_ad9959_last_phase_cdeg;
extern volatile uint16_t app_ad9959_last_phase_word;
extern volatile uint8_t app_ad9959_last_channel;
extern volatile uint8_t app_ad9959_running;

#ifdef __cplusplus
}
#endif

#endif /* __APP_AD9959_H */
