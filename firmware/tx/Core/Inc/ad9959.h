#ifndef __AD9959_H
#define __AD9959_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* AD9959 module clock: 25 MHz reference multiplied by the on-chip PLL. */
#define AD9959_REFCLK_HZ          25000000ULL
#define AD9959_PLL_MULTIPLIER     20ULL
#define AD9959_SYSCLK_HZ          (AD9959_REFCLK_HZ * AD9959_PLL_MULTIPLIER)
#define AD9959_MAX_OUTPUT_HZ      200000000UL

/* AD9959 register addresses. */
#define AD9959_REG_CSR            0x00U
#define AD9959_REG_FR1            0x01U
#define AD9959_REG_FR2            0x02U
#define AD9959_REG_CFR            0x03U
#define AD9959_REG_CFTW0          0x04U
#define AD9959_REG_CPOW0          0x05U
#define AD9959_REG_ACR            0x06U

#define AD9959_CHANNEL_0          0U
#define AD9959_CHANNEL_1          1U
#define AD9959_CHANNEL_2          2U
#define AD9959_CHANNEL_3          3U

extern volatile HAL_StatusTypeDef ad9959_debug_status;
extern volatile uint32_t ad9959_debug_step;
extern volatile uint32_t ad9959_spi_error;

void AD9959_SetSafeState(void);
HAL_StatusTypeDef AD9959_Init(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef AD9959_Reset(void);
HAL_StatusTypeDef AD9959_SelectChannel(uint8_t channel);
HAL_StatusTypeDef AD9959_SetFrequency(uint8_t channel, uint32_t frequency_hz);
HAL_StatusTypeDef AD9959_SetAmplitude(uint8_t channel, uint16_t amplitude);
HAL_StatusTypeDef AD9959_SetPhaseRaw(uint8_t channel, uint16_t phase_word);
HAL_StatusTypeDef AD9959_SetPhaseCentiDegrees(uint8_t channel,
                                              uint16_t phase_cdeg);
HAL_StatusTypeDef AD9959_SetChannel(uint8_t channel,
                                    uint32_t frequency_hz,
                                    uint16_t amplitude,
                                    uint16_t phase_cdeg);
HAL_StatusTypeDef AD9959_IOUpdate(void);

#ifdef __cplusplus
}
#endif

#endif /* __AD9959_H */
