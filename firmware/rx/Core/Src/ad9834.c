#include "ad9834.h"
#include "ad9834_control.h"

/* Serial protocol from the existing AD9834 driver: FSYNC active low,
 * MSB-first SDATA sampled on SCLK falling edge, B28 low/high 14-bit words. */
#define AD9834_PHASE0_ADDRESS 0xC000U
#define AD9834_PHASE_MASK     0x0FFFU
static uint8_t active_register, initialized;
volatile uint32_t ad9834_frequency_word;
volatile uint16_t ad9834_phase_word;
volatile uint32_t ad9834_analog_enabled;

static void serial_delay(void)
{
    uint32_t start=DWT->CYCCNT;
    while((uint32_t)(DWT->CYCCNT-start)<40U) { __NOP(); }
}

static void write_word(uint16_t word)
{
    GPIOA->BSRR=DDS_SCLK_PIN;
    GPIOA->BSRR=(uint32_t)DDS_FSYNC_PIN<<16U;
    serial_delay();
    for(unsigned i=0;i<16U;++i) {
        GPIOA->BSRR=(word&0x8000U)?DDS_SDATA_PIN:(uint32_t)DDS_SDATA_PIN<<16U;
        serial_delay();
        GPIOA->BSRR=(uint32_t)DDS_SCLK_PIN<<16U;
        serial_delay();
        GPIOA->BSRR=DDS_SCLK_PIN;
        word<<=1U;
    }
    serial_delay();
    GPIOA->BSRR=DDS_FSYNC_PIN;
    serial_delay();
}

static void write_frequency(uint8_t reg,uint32_t word)
{
    uint16_t a=reg?0x8000U:0x4000U;
    write_word((uint16_t)(a|(word&0x3fffU)));
    write_word((uint16_t)(a|((word>>14U)&0x3fffU)));
}

HAL_StatusTypeDef AD9834_Init(void)
{
    if(!(DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk))return HAL_ERROR;
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIOA->BSRR=DDS_FSYNC_PIN|DDS_SCLK_PIN|((uint32_t)DDS_SDATA_PIN<<16U);
    GPIOB->BSRR=(uint32_t)(DDS_RESET_PIN|DDS_SLEEP_PIN|DDS_FSELECT_PIN|DDS_PSELECT_PIN)<<16U;
    GPIO_InitTypeDef g={0};
    g.Mode=GPIO_MODE_OUTPUT_PP;g.Speed=GPIO_SPEED_FREQ_HIGH;g.Pull=GPIO_NOPULL;
    g.Pin=DDS_FSYNC_PIN|DDS_SCLK_PIN|DDS_SDATA_PIN;HAL_GPIO_Init(GPIOA,&g);
    g.Pin=DDS_RESET_PIN|DDS_SLEEP_PIN|DDS_FSELECT_PIN|DDS_PSELECT_PIN;HAL_GPIO_Init(GPIOB,&g);
    /* No default carrier output, not even a free-running 4 MHz S1.
       Once the receiver acquires a real C' correlation, it will supply
       the first measured carrier frequency before starting feedback. */
    write_word(AD9834_ControlWord(0U,false)|AD9834_CTRL_RESET);
    write_frequency(1,0U);write_frequency(0,0U);
    write_word(AD9834_PHASE0_ADDRESS);write_word(0xe000U);
    write_word(AD9834_ControlWord(0U,false));
    active_register=0;ad9834_frequency_word=0;ad9834_phase_word=0;
    ad9834_analog_enabled=0;initialized=1;
    return HAL_OK;
}

HAL_StatusTypeDef AD9834_SetAnalogOutput(bool enabled)
{
    if(!initialized)return HAL_ERROR;
    if((ad9834_analog_enabled!=0U)==enabled)return HAL_OK;
    /* The FM scheduler may write the same serial interface from TIM2.
       Exclude only that IRQ during this one control word; ADC, PN and
       feedback DMA remain uninterrupted. Do not reset the NCO or switch
       the selected frequency bank when changing the DAC gate. */
    const uint32_t scheduler_irq=NVIC_GetEnableIRQ(TIM2_IRQn);
    NVIC_DisableIRQ(TIM2_IRQn);
    write_word(AD9834_ControlWord(active_register,enabled));
    ad9834_analog_enabled=enabled?1U:0U;
    if(scheduler_irq)NVIC_EnableIRQ(TIM2_IRQn);
    return HAL_OK;
}

void AD9834_AdjustPhase(int16_t steps)
{
    if (!initialized || steps == 0)
        return;

    /* PSEL stays zero in the control word. Change PHASE0 without RESET. */
    uint16_t word = (uint16_t)((uint32_t)((int32_t)ad9834_phase_word + steps) & AD9834_PHASE_MASK);
    write_word((uint16_t)(AD9834_PHASE0_ADDRESS | word));
    ad9834_phase_word = word;
}

HAL_StatusTypeDef AD9834_SetTuningWord(uint32_t word)
{
    if(!initialized||word>0x08000000UL) return HAL_ERROR;
    if(word==ad9834_frequency_word)return HAL_OK;
    uint8_t next=active_register^1U;
    write_frequency(next,word);
    /* Switch the inactive bank without RESET, preserving the phase accumulator. */
    write_word(AD9834_ControlWord(next,ad9834_analog_enabled!=0U));
    active_register=next;ad9834_frequency_word=word;
    return HAL_OK;
}
