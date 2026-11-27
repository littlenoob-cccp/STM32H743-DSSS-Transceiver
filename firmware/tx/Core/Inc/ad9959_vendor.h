#ifndef __AD9959_VENDOR_H
#define __AD9959_VENDOR_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AD9959_VENDOR_CH0 0x10U
#define AD9959_VENDOR_CH1 0x20U
#define AD9959_VENDOR_CH2 0x40U
#define AD9959_VENDOR_CH3 0x80U

extern volatile uint32_t ad9959_vendor_step;
extern volatile uint32_t ad9959_vendor_write_count;
extern volatile uint8_t ad9959_vendor_last_address;
extern volatile uint8_t ad9959_vendor_last_data[4];
extern volatile uint8_t ad9959_vendor_last_length;
/* Set after the software PLL configuration/wait sequence; not a lock detect. */
extern volatile uint8_t ad9959_vendor_pll_configured;
extern volatile uint8_t ad9959_vendor_cycle_counter_ok;
extern volatile uint8_t ad9959_vendor_init_verified;
extern volatile uint8_t ad9959_vendor_init_attempts;
extern volatile uint32_t ad9959_vendor_init_csr;
extern volatile uint32_t ad9959_vendor_init_fr1;
extern volatile uint32_t ad9959_vendor_last_frequency_word;
extern volatile uint32_t ad9959_vendor_last_frequency_hz;
extern volatile uint8_t ad9959_vendor_modulation_test_running;
extern volatile uint8_t ad9959_vendor_modulation_profile_level;
extern volatile uint32_t ad9959_vendor_modulation_toggle_count;
extern volatile uint8_t ad9959_vendor_last_fr1[3];
extern volatile uint8_t ad9959_vendor_last_cfr[4][3];
extern volatile uint32_t ad9959_vendor_last_cw1[4];
extern volatile uint32_t ad9959_vendor_last_ftw0[4];

void AD9959_Vendor_InitPins(void);
void AD9959_Vendor_Intserve(void);
void AD9959_Vendor_Reset(void);
void AD9959_Vendor_WriteData(uint8_t register_address,
                              uint8_t number_of_registers,
                              const uint8_t *register_data);
void AD9959_Vendor_Init(void);
void AD9959_Vendor_InitAfterPowerUp(void);
uint32_t AD9959_Vendor_ReadRegister(uint8_t address, uint8_t bytes);
void AD9959_Vendor_SetFrequency(uint8_t channel, uint32_t frequency_hz);
void AD9959_Vendor_SetAmplitude(uint8_t channel, uint16_t amplitude);
/* Numerical channel index (0..3). Gate only the analog DAC. */
void AD9959_Vendor_SetDacEnabled(uint8_t channel, uint8_t enabled);
void AD9959_Vendor_SetPhase(uint8_t channel, uint16_t phase_word);
/* Original millisecond update sequence for reset/startup. */
void AD9959_Vendor_IOUpdate(void);
/* Short update for the running FM loop only. */
void AD9959_Vendor_IOUpdateFast(void);
void AD9959_Vendor_RunFixedTest(void);
/* Modulation APIs use a numeric channel index (0..3), not a CSR mask. */
HAL_StatusTypeDef AD9959_Vendor_ConfigASK2(uint8_t channel,
                                           uint32_t carrier_hz,
                                           uint16_t amplitude_0,
                                           uint16_t amplitude_1,
                                           uint16_t phase_cdeg);
HAL_StatusTypeDef AD9959_Vendor_ConfigFSK2(uint8_t channel,
                                           uint32_t frequency_0_hz,
                                           uint32_t frequency_1_hz,
                                           uint16_t amplitude,
                                           uint16_t phase_cdeg);
/* Configure into the input buffers; caller commits with IOUpdate. */
HAL_StatusTypeDef AD9959_Vendor_ConfigPSK2Buffered(uint8_t channel,
                                                  uint32_t carrier_hz,
                                                  uint16_t amplitude,
                                                  uint16_t phase_0_cdeg,
                                                  uint16_t phase_1_cdeg);
HAL_StatusTypeDef AD9959_Vendor_ConfigPSK2(uint8_t channel,
                                           uint32_t carrier_hz,
                                           uint16_t amplitude,
                                           uint16_t phase_0_cdeg,
                                           uint16_t phase_1_cdeg);
HAL_StatusTypeDef AD9959_Vendor_SetProfileLevel(uint8_t channel,
                                                uint8_t level);
HAL_StatusTypeDef AD9959_Vendor_DisableModulation(uint8_t channel);
void AD9959_Vendor_RunModulationDemo(void);
void AD9959_Vendor_ModulationDemoTask(void);

#ifdef __cplusplus
}
#endif

#endif /* __AD9959_VENDOR_H */
