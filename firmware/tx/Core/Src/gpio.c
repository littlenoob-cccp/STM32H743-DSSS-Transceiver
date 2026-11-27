/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins
     PH0-OSC_IN (PH0)   ------> RCC_OSC_IN
     PH1-OSC_OUT (PH1)   ------> RCC_OSC_OUT
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /* Set all AD9959 output latches before enabling the output drivers. */
  HAL_GPIO_WritePin(GPIOA,
                    AD9959_PS1_Pin|AD9959_PS0_Pin|AD9959_SDIO3_Pin
                    |AD9959_PWRDN_Pin|AD9959_RESET_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB,
                    AD9959_UPDATE_Pin|AD9959_SCLK_Pin|AD9959_PS2_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AD9959_PS3_GPIO_Port,
                    AD9959_PS3_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port,
                    AD9959_SDIO0_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AD9959_CS_GPIO_Port,
                    AD9959_CS_Pin,
                    GPIO_PIN_SET);

  /* PA2=P1, PA7=P0, PA8=SDIO3, PA9=PDC and PA10=RESET. */
  GPIO_InitStruct.Pin = AD9959_PS1_Pin|AD9959_PS0_Pin|AD9959_SDIO3_Pin
                        |AD9959_PWRDN_Pin|AD9959_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PB0=IO_UPDATE, PB1=SCLK and PB10=P2. */
  GPIO_InitStruct.Pin = AD9959_UPDATE_Pin|AD9959_SCLK_Pin|AD9959_PS2_Pin;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* PC0=P3. */
  GPIO_InitStruct.Pin = AD9959_PS3_Pin;
  HAL_GPIO_Init(AD9959_PS3_GPIO_Port, &GPIO_InitStruct);

  /* PG0=CS and PG10=SDIO0. */
  GPIO_InitStruct.Pin = AD9959_CS_Pin|AD9959_SDIO0_Pin;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* SDIO1 and SDIO2 are unused in single-bit serial mode. */
  GPIO_InitStruct.Pin = AD9959_SDIO2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(AD9959_SDIO2_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = AD9959_SDIO1_Pin;
  HAL_GPIO_Init(AD9959_SDIO1_GPIO_Port, &GPIO_InitStruct);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
