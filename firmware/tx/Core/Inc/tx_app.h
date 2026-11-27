#ifndef TX_APP_H
#define TX_APP_H
#include "main.h"

/* Normally-open momentary pushbuttons to GND, one toggle per debounced press. */
#define TX_KEY_A_PIN  GPIO_PIN_12
#define TX_KEY_C_PIN  GPIO_PIN_13
#define TX_KEY_FM_PIN GPIO_PIN_14
#define TX_KEY_HOLD_PIN GPIO_PIN_15
#define TX_KEY_PORT   GPIOB
#define TX_B_PIN      GPIO_PIN_4
#define TX_AMPLITUDE_A 1023U
#define TX_AMPLITUDE_C 1023U

extern volatile uint32_t tx_init_step;
extern volatile uint32_t tx_error;
extern volatile uint32_t tx_timer_hz;
extern volatile uint32_t tx_timer_arr;
extern volatile uint32_t tx_frequency_hz;
extern volatile uint32_t tx_dma_remaining;
extern volatile uint32_t tx_control_update_count;
extern volatile uint8_t tx_amp_pending;
extern volatile uint32_t tx_amp_attempt_count;
extern volatile uint8_t tx_a_enabled;
extern volatile uint8_t tx_c_enabled;
extern volatile uint8_t tx_fm_enabled;
extern volatile uint8_t tx_fm_held;

HAL_StatusTypeDef TX_App_Init(void);
void TX_App_Process(void);
#endif
