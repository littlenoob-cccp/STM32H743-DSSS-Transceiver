#ifndef RX_AD9834_H
#define RX_AD9834_H
#include "main.h"
#include <stdbool.h>
extern volatile uint32_t ad9834_frequency_word;
extern volatile uint16_t ad9834_phase_word;
extern volatile uint32_t ad9834_analog_enabled;
HAL_StatusTypeDef AD9834_Init(void);
HAL_StatusTypeDef AD9834_SetTuningWord(uint32_t word);
HAL_StatusTypeDef AD9834_SetAnalogOutput(bool enabled);
void AD9834_AdjustPhase(int16_t steps);
#endif
