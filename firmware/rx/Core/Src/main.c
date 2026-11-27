#include "main.h"
#include "rx_app.h"

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc={0};RCC_ClkInitTypeDef cl={0};
    if(HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY)!=HAL_OK)Error_Handler();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)){}
    osc.OscillatorType=RCC_OSCILLATORTYPE_HSE;osc.HSEState=RCC_HSE_ON;
    osc.PLL.PLLState=RCC_PLL_ON;osc.PLL.PLLSource=RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM=5;osc.PLL.PLLN=160;osc.PLL.PLLP=2;osc.PLL.PLLQ=4;osc.PLL.PLLR=2;
    osc.PLL.PLLRGE=RCC_PLL1VCIRANGE_2;osc.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;
    if(HAL_RCC_OscConfig(&osc)!=HAL_OK)Error_Handler();
    cl.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|
        RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D1PCLK1|RCC_CLOCKTYPE_D3PCLK1;
    cl.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;cl.SYSCLKDivider=RCC_SYSCLK_DIV1;
    cl.AHBCLKDivider=RCC_HCLK_DIV2;cl.APB1CLKDivider=RCC_APB1_DIV2;
    cl.APB2CLKDivider=RCC_APB2_DIV2;cl.APB3CLKDivider=RCC_APB3_DIV2;cl.APB4CLKDivider=RCC_APB4_DIV2;
    if(HAL_RCC_ClockConfig(&cl,FLASH_LATENCY_2)!=HAL_OK)Error_Handler();
    __HAL_RCC_TIMCLKPRESCALER(RCC_TIMPRES_DESACTIVATED);
    if(HAL_RCC_GetSysClockFreq()!=400000000U||HAL_RCC_GetHCLKFreq()!=200000000U||
       HAL_RCC_GetPCLK1Freq()!=100000000U||HAL_RCC_GetPCLK2Freq()!=100000000U) Error_Handler();
}

static void Cache_Config(void)
{
    /* D2 SRAM1 is dedicated to timer compare and capture DMA buffers.
       Mark this aligned 128 KiB normal/non-cacheable so CPU and DMA see the
       same data, while AXI SRAM-based DSP arrays benefit from D-cache. */
    MPU_Region_InitTypeDef mpu={0};
    HAL_MPU_Disable();
    mpu.Enable=MPU_REGION_ENABLE;mpu.Number=MPU_REGION_NUMBER0;
    mpu.BaseAddress=0x30000000UL;mpu.Size=MPU_REGION_SIZE_128KB;
    mpu.SubRegionDisable=0;mpu.TypeExtField=MPU_TEX_LEVEL1;
    mpu.AccessPermission=MPU_REGION_FULL_ACCESS;mpu.DisableExec=MPU_INSTRUCTION_ACCESS_DISABLE;
    mpu.IsShareable=MPU_ACCESS_SHAREABLE;mpu.IsCacheable=MPU_ACCESS_NOT_CACHEABLE;
    mpu.IsBufferable=MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&mpu);
    /* D2 SRAM2 contains only the ADC DMA ring. The CPU invalidates each
       completed half before reading; cached burst reads keep the copy
       below the one-millisecond DMA overwrite interval. */
    mpu.Number=MPU_REGION_NUMBER1;
    mpu.BaseAddress=0x30020000UL;
    mpu.IsShareable=MPU_ACCESS_NOT_SHAREABLE;
    mpu.IsCacheable=MPU_ACCESS_CACHEABLE;
    mpu.IsBufferable=MPU_ACCESS_BUFFERABLE;
    HAL_MPU_ConfigRegion(&mpu);HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
    SCB_EnableICache();SCB_EnableDCache();
}

int main(void)
{
    Cache_Config();
    HAL_Init();SystemClock_Config();
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR=0xc5acce55UL;DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    if(RX_AppInit()!=HAL_OK)Error_Handler();
    while(1)RX_AppProcess();
}

void HAL_MspInit(void) { __HAL_RCC_SYSCFG_CLK_ENABLE(); }
void SysTick_Handler(void) { HAL_IncTick(); }
void Error_Handler(void) { __disable_irq();while(1){} }
