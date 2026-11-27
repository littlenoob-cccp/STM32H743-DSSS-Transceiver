#ifndef MAIN_H
#define MAIN_H
#include "stm32h7xx_hal.h"
#include "rx_config.h"

/* AD9226 original PCB routing, unchanged.  PF11 -> PB7; PB14 -> CLK & PA6. */
#define ADC_HSYNC_PIN GPIO_PIN_4
#define ADC_PIXCLK_PIN GPIO_PIN_6
#define ADC_VSYNC_PIN GPIO_PIN_7
#define ADC_CLK_PIN GPIO_PIN_14
#define ADC_VSYNC_OUT_PIN GPIO_PIN_11
#define ADC_OTR_PIN GPIO_PIN_7
#define ADC_D_PB (GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_8|GPIO_PIN_9)
#define ADC_D_PC (GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12)
#define ADC_D_PD GPIO_PIN_2

/* AD9834 original F407 driver mapping; only FSYNC is moved PA4 -> PA3. */
#define DDS_FSYNC_PIN GPIO_PIN_3
#define DDS_SCLK_PIN GPIO_PIN_5
#define DDS_SDATA_PIN GPIO_PIN_7
#define DDS_RESET_PIN GPIO_PIN_0
#define DDS_SLEEP_PIN GPIO_PIN_1
#define DDS_FSELECT_PIN GPIO_PIN_10
#define DDS_PSELECT_PIN GPIO_PIN_11

/* Receiver functions. TIM2 schedules code edges; TIM3 triggers GPIO DMA. */
#define RX_PN_OUT_PIN GPIO_PIN_10      /* PF10 -> B' (SMA ADC-F10) */
#define RX_DDS_FB_SMA_PIN GPIO_PIN_14  /* PF14 (SMA ADC-F14), high impedance */
#define RX_DDS_FB_PIN GPIO_PIN_1       /* PA1 TIM2_CH2 <- PF14 via board jumper */
#define RX_CODE_LED_PIN GPIO_PIN_12    /* PB12 active high */
#define RX_CARRIER_LED_PIN GPIO_PIN_13 /* PB13 active high */

void Error_Handler(void);
#endif
