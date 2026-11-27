#include "rx_adc.h"

/* Same board and 12-bit packing as the existing AD9226 project. This receiver
 * keeps the clock running and uses half/full DMA events for continuous timing. */
#define HALF_WORDS (RX_FRAME_SAMPLES / 2U)
#define RING_WORDS (HALF_WORDS * 2U)
_Static_assert(RING_WORDS<=65535U && (RING_WORDS%4U)==0U,"DCMI DMA count");
_Static_assert((HALF_WORDS * sizeof(uint32_t)) % 32U == 0U,"ADC cache-line alignment");
static uint32_t adc_ring[RING_WORDS] __attribute__((section(".adc_buffer"),aligned(32)));
static DMA_HandleTypeDef adc_dma;
static DCMI_HandleTypeDef camera;
static TIM_HandleTypeDef adc_clock;
volatile uint32_t rx_adc_produced, rx_adc_dropped, rx_adc_fault;
volatile uint32_t rx_adc_epoch_tick, rx_adc_gate_bracket_ticks;
volatile uint32_t rx_adc_copy_cycles;
static uint32_t last_taken;

static void gpio_af(GPIO_TypeDef *port, uint32_t pins, uint32_t af, uint32_t pull)
{
    GPIO_InitTypeDef g={0};
    g.Pin=pins; g.Mode=GPIO_MODE_AF_PP; g.Pull=pull;
    g.Speed=GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate=af;
    HAL_GPIO_Init(port,&g);
}

static void gpio_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    gpio_af(GPIOA,ADC_PIXCLK_PIN,GPIO_AF13_DCMI,GPIO_NOPULL);
    gpio_af(GPIOA,ADC_HSYNC_PIN,GPIO_AF13_DCMI,GPIO_PULLDOWN);
    gpio_af(GPIOB,ADC_D_PB|ADC_VSYNC_PIN,GPIO_AF13_DCMI,GPIO_NOPULL);
    gpio_af(GPIOC,ADC_D_PC,GPIO_AF13_DCMI,GPIO_NOPULL);
    gpio_af(GPIOD,ADC_D_PD,GPIO_AF13_DCMI,GPIO_NOPULL);
    gpio_af(GPIOB,ADC_CLK_PIN,GPIO_AF1_TIM1,GPIO_NOPULL);
    GPIOF->BSRR=ADC_VSYNC_OUT_PIN;
    GPIO_InitTypeDef g={0};
    g.Pin=ADC_VSYNC_OUT_PIN;g.Mode=GPIO_MODE_OUTPUT_PP;g.Speed=GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOF,&g);
    g.Pin=ADC_OTR_PIN;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOF,&g);
}

static void dma_half(DMA_HandleTypeDef *h) { (void)h; __DMB(); ++rx_adc_produced; }
static void dma_full(DMA_HandleTypeDef *h) { (void)h; __DMB(); ++rx_adc_produced; }
static void dma_error(DMA_HandleTypeDef *h) { rx_adc_fault=0x10000U|h->ErrorCode; }
void DMA2_Stream1_IRQHandler(void) { HAL_DMA_IRQHandler(&adc_dma); }
void DCMI_IRQHandler(void)
{
    uint32_t status=DCMI->RISR;
    DCMI->ICR=status & 0x1fU;
    if(status&(DCMI_FLAG_OVRRI|DCMI_FLAG_ERRRI)) rx_adc_fault=0x20000U|status;
}

HAL_StatusTypeDef RX_AdcInit(void)
{
    gpio_init();
    __HAL_RCC_DMA2_CLK_ENABLE(); __HAL_RCC_D2SRAM2_CLK_ENABLE();
    __HAL_RCC_DCMI_CLK_ENABLE(); __HAL_RCC_TIM1_CLK_ENABLE();
    adc_dma.Instance=DMA2_Stream1;
    adc_dma.Init.Request=DMA_REQUEST_DCMI;
    adc_dma.Init.Direction=DMA_PERIPH_TO_MEMORY;
    adc_dma.Init.PeriphInc=DMA_PINC_DISABLE; adc_dma.Init.MemInc=DMA_MINC_ENABLE;
    adc_dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_WORD;
    adc_dma.Init.MemDataAlignment=DMA_MDATAALIGN_WORD;
    adc_dma.Init.Mode=DMA_CIRCULAR; adc_dma.Init.Priority=DMA_PRIORITY_VERY_HIGH;
    adc_dma.Init.FIFOMode=DMA_FIFOMODE_ENABLE;
    adc_dma.Init.FIFOThreshold=DMA_FIFO_THRESHOLD_FULL;
    adc_dma.Init.MemBurst=DMA_MBURST_INC4;adc_dma.Init.PeriphBurst=DMA_PBURST_SINGLE;
    if(HAL_DMA_Init(&adc_dma)!=HAL_OK) return HAL_ERROR;
    adc_dma.XferHalfCpltCallback=dma_half;
    adc_dma.XferCpltCallback=dma_full;
    adc_dma.XferErrorCallback=dma_error;
    HAL_NVIC_SetPriority(DMA2_Stream1_IRQn,4,0);HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
    HAL_NVIC_SetPriority(DCMI_IRQn,5,0); HAL_NVIC_EnableIRQ(DCMI_IRQn);

    adc_clock.Instance=TIM1;adc_clock.Init.Prescaler=0;
    adc_clock.Init.CounterMode=TIM_COUNTERMODE_UP;
    adc_clock.Init.Period=RX_TIMER_HZ/RX_SAMPLE_RATE-1U;
    adc_clock.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
    adc_clock.Init.RepetitionCounter=0;
    adc_clock.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_DISABLE;
    if(HAL_TIM_PWM_Init(&adc_clock)!=HAL_OK) return HAL_ERROR;
    TIM_OC_InitTypeDef pwm={0};
    pwm.OCMode=TIM_OCMODE_PWM1; pwm.Pulse=(RX_TIMER_HZ/RX_SAMPLE_RATE)/2U;
    pwm.OCPolarity=TIM_OCPOLARITY_HIGH;pwm.OCNPolarity=TIM_OCNPOLARITY_HIGH;
    pwm.OCIdleState=TIM_OCIDLESTATE_RESET;pwm.OCNIdleState=TIM_OCNIDLESTATE_RESET;
    if(HAL_TIM_PWM_ConfigChannel(&adc_clock,&pwm,TIM_CHANNEL_2)!=HAL_OK) return HAL_ERROR;
    if(HAL_TIMEx_PWMN_Start(&adc_clock,TIM_CHANNEL_2)!=HAL_OK) return HAL_ERROR;
    HAL_Delay(2); /* AD9226 pipeline settled; sample clock then remains continuous. */
    return HAL_OK;
}

void RX_AdcStop(void)
{
    GPIOF->BSRR=ADC_VSYNC_OUT_PIN; /* close frame before aborting DMA */
    DCMI->IER=0U;
    DCMI->CR&=~(DCMI_CR_CAPTURE|DCMI_CR_ENABLE);
    (void)HAL_DMA_Abort(&adc_dma);
    DCMI->ICR=0x1fU;
}

HAL_StatusTypeDef RX_AdcStart(void)
{
    RX_AdcStop();
    SCB_InvalidateDCache_by_Addr(adc_ring,(int32_t)sizeof adc_ring);
    __HAL_RCC_DCMI_FORCE_RESET(); __HAL_RCC_DCMI_RELEASE_RESET();
    rx_adc_produced=0;last_taken=0;rx_adc_fault=0;
    camera.Instance=DCMI;
    camera.Init.SynchroMode=DCMI_SYNCHRO_HARDWARE;
    camera.Init.PCKPolarity=RX_DCMI_FALLING_EDGE?DCMI_PCKPOLARITY_FALLING:DCMI_PCKPOLARITY_RISING;
    camera.Init.VSPolarity=DCMI_VSPOLARITY_HIGH;
    camera.Init.HSPolarity=DCMI_HSPOLARITY_HIGH;
    camera.Init.CaptureRate=DCMI_CR_ALL_FRAME;
    camera.Init.ExtendedDataMode=DCMI_EXTEND_DATA_12B;
    camera.Init.JPEGMode=DCMI_JPEG_DISABLE;
    camera.Init.ByteSelectMode=DCMI_BSM_ALL;camera.Init.ByteSelectStart=DCMI_OEBS_ODD;
    camera.Init.LineSelectMode=DCMI_LSM_ALL;camera.Init.LineSelectStart=DCMI_OELS_ODD;
    if(HAL_DCMI_Init(&camera)!=HAL_OK) return HAL_ERROR;
    /* The original snapshot code waited for VSYNC high then low; keep that
       hardware protocol but do not stop the clock after a block. */
    HAL_Delay(1);
    DCMI->ICR=0x1fU;
    if(HAL_DMA_Start_IT(&adc_dma,(uint32_t)&DCMI->DR,(uint32_t)adc_ring,RING_WORDS)!=HAL_OK)
        return HAL_ERROR;
    DCMI->CR &= ~DCMI_CR_CM; /* continuous capture */
    DCMI->IER=DCMI_IT_OVR|DCMI_IT_ERR;
    DCMI->CR |= DCMI_CR_ENABLE | DCMI_CR_CAPTURE;
    HAL_Delay(1);
    uint32_t pri=__get_PRIMASK(); __disable_irq();
    uint32_t before=TIM2->CNT;
    GPIOF->BSRR=(uint32_t)ADC_VSYNC_OUT_PIN<<16U;
    __DSB();
    uint32_t after=TIM2->CNT;
    rx_adc_gate_bracket_ticks=after-before;
    rx_adc_epoch_tick=before+(after-before)/2U
                       +RX_DCMI_GATE_TICKS-RX_ADC_PIPELINE_SAMPLES*RX_SAMPLE_TICKS;
    __DMB(); __set_PRIMASK(pri);
    return HAL_OK;
}

/* For a completed half, NDTR must place DMA in the opposite half. This
 * also closes the race between a hardware wrap and its IRQ callback. */
static bool other_half_active(unsigned half)
{
    uint32_t remaining=__HAL_DMA_GET_COUNTER(&adc_dma);
    return remaining!=0U && (half==0U ? remaining<=HALF_WORDS : remaining>HALF_WORDS);
}

bool RX_AdcTake(RxAdcFrame *frame,uint32_t *sample_tick)
{
    uint32_t seq=rx_adc_produced;
    if(seq==last_taken||!seq||rx_adc_fault) return false;
    unsigned half=(seq-1U)&1U;
    __DMB();
    if(!other_half_active(half)||rx_adc_produced!=seq) return false;
    uint32_t start=DWT->CYCCNT;
    uint32_t *source=adc_ring+half*HALF_WORDS;
    /* This dedicated, cache-line-aligned ADC ring is written only by DMA.
       Invalidate the completed half before reading freshly captured data.
       A word copy also avoids newlib-nano's byte-at-a-time memcpy. */
    SCB_InvalidateDCache_by_Addr(source,(int32_t)(HALF_WORDS*sizeof(uint32_t)));
    /* DCMI 12-bit mode packs two samples into 32 bits, low halfword first. */
    for(unsigned i=0;i<HALF_WORDS;++i)
        frame->words[i]=((const volatile uint32_t *)source)[i];
    __DMB();
    rx_adc_copy_cycles=DWT->CYCCNT-start;
    rx_adc_dropped+=seq-last_taken-1U;
    last_taken=seq;
    if(!other_half_active(half)||rx_adc_produced!=seq||rx_adc_fault) {
        ++rx_adc_dropped;
        return false;
    }
    *sample_tick=rx_adc_epoch_tick+(seq-1U)*RX_FRAME_TICKS;
    return true;
}
