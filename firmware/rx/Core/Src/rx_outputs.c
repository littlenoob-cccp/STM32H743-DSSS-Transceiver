#include "rx_outputs.h"
#include "pn1000.h"
#include "ad9834.h"
#include "rx_pn_clock.h"

/* TIM2 is the common 200 MHz timebase. Its CH1 compare pulses also clock
 * TIM3 through ITR1, triggering a separate DMA stream to PF10 BSRR.
 * TIM2 CH2 independently captures physical AD9834 sign-bit feedback. */
static DMA_HandleTypeDef code_dma, feedback_dma, pin_dma;
static uint32_t edge_queue[RX_EDGE_QUEUE] __attribute__((section(".dma_buffer"),aligned(32)));
static uint32_t pin_queue[RX_EDGE_QUEUE] __attribute__((section(".dma_buffer"),aligned(32)));
static uint32_t feedback[RX_FEEDBACK_EDGES] __attribute__((section(".dma_buffer"),aligned(32)));
_Static_assert(RX_EDGE_QUEUE >= 2U && (RX_EDGE_QUEUE & (RX_EDGE_QUEUE-1U)) == 0U,
               "Code output requires an even power-of-two DMA queue");
_Static_assert(RX_FEEDBACK_DIV == 2U, "TIM2 CH2 prescaler must match the feedback divider");
_Static_assert(RX_FEEDBACK_EDGES > 1U && RX_FEEDBACK_EDGES <= UINT16_MAX,
               "Feedback batch must fit the DMA transfer counter");
_Static_assert(RX_FEEDBACK_FAST_EDGES >= 2U &&
               RX_FEEDBACK_FAST_EDGES <= RX_FEEDBACK_SWEEP_EDGES &&
               !(RX_FEEDBACK_FAST_EDGES & 1U),
               "Fast feedback must use an even count within the buffer");
static RxCodeModel edge_model;
static RxPnClock pn_clock;
volatile uint32_t rx_pn_clock_ready,rx_pn_clock_updates,rx_pn_clock_fast,rx_pn_clock_cycles;
volatile float rx_pn_clock_error_ns,rx_pn_clock_filtered_ns,rx_pn_clock_trim_ns;
volatile double rx_pn_clock_base_period,rx_pn_clock_command_period;
static uint32_t last_edge_tick;
static uint16_t last_chip;
static uint32_t pin_mismatch_tick;
static bool pin_mismatch;
static volatile uint32_t feedback_active,feedback_ready,feedback_ftw,feedback_count;
static volatile uint32_t ramp_running,feedback_variable,trace_recording;
static RxDdsRampPlan ramp_plan;
static RxDdsWordHistory word_history;
volatile uint32_t rx_dds_scheduler_ticks,rx_dds_scheduler_writes,
                  rx_dds_scheduler_late,rx_dds_scheduler_stale,
                  rx_dds_scheduler_max_cycles,rx_dds_feedback_cycles;
volatile uint32_t rx_pn_active,rx_pn_started,rx_pn_fault,rx_feedback_fault;

/* CH1 and CH2 share DIER/CCER. Protect read-modify-write on these registers
 * from the other channel's DMA interrupt, even at nested IRQ priorities. */
static void timer_bits(volatile uint32_t *reg,uint32_t clear,uint32_t set)
{
    uint32_t irq=__get_PRIMASK();__disable_irq();
    *reg=(*reg&~clear)|set;
    __set_PRIMASK(irq);
}

static uint32_t pn_word(uint8_t level)
{
    return level ? RX_PN_OUT_PIN : ((uint32_t)RX_PN_OUT_PIN<<16U);
}

/* Both DMA requests stop together; do not disturb TIM2 CH2. */
static void code_disable_requests(void)
{
    uint32_t prior=__get_PRIMASK();__disable_irq();
    TIM2->DIER &= ~TIM_DIER_CC1DE;
    TIM3->DIER=0;
    TIM3->CR1=0;
    TIM3->SMCR=0;
    rx_pn_started=0;rx_pn_active=0;
    __set_PRIMASK(prior);
}

/* Called from DMA half/full interrupts: consumed half is safe to refill.
 * A short critical section publishes the model from the main loop so there
 * is no torn double/uint32 read in an interrupt. */
static void fill_edges(unsigned offset,unsigned count)
{
    RxCodeModel m=edge_model;
    for(unsigned i=0;i<count;++i) {
        uint16_t next=RX_CodeFollowingTransition(last_chip);
        uint32_t next_tick=RX_CodeNextEdge(&m,last_edge_tick,last_chip,next);
        edge_queue[offset+i]=next_tick;
        last_chip=next;last_edge_tick=next_tick;
    }
    __DMB();
}

static void code_half(DMA_HandleTypeDef *h)
{
    (void)h;
    if(rx_pn_active) fill_edges(0,RX_EDGE_QUEUE/2U);
}
static void code_full(DMA_HandleTypeDef *h) { (void)h;if(rx_pn_active)fill_edges(RX_EDGE_QUEUE/2U,RX_EDGE_QUEUE/2U); }
static void code_error(DMA_HandleTypeDef *h)
{
    rx_pn_fault=h->ErrorCode|((h==&pin_dma)?0x20000U:0x10000U);
    code_disable_requests();
    GPIOF->BSRR=pn_word(0);
}

void DMA1_Stream0_IRQHandler(void) { HAL_DMA_IRQHandler(&code_dma); }
void DMA1_Stream2_IRQHandler(void) { HAL_DMA_IRQHandler(&pin_dma); }

static void feedback_complete(DMA_HandleTypeDef *h)
{
    (void)h;
    timer_bits(&TIM2->DIER,TIM_DIER_CC2DE,0);timer_bits(&TIM2->CCER,TIM_CCER_CC2E,0);
    __DMB();
    feedback_active=0;
    /* The timer may capture more edges after DMA fills the buffer and
       before this IRQ runs. Validate the recorded timestamps in foreground. */
    feedback_ready=1;
}
static void feedback_error(DMA_HandleTypeDef *h)
{
    timer_bits(&TIM2->DIER,TIM_DIER_CC2DE,0);timer_bits(&TIM2->CCER,TIM_CCER_CC2E,0);
    feedback_active=0;rx_feedback_fault=h->ErrorCode|0x10000U;
}
void DMA1_Stream1_IRQHandler(void) { HAL_DMA_IRQHandler(&feedback_dma); }

/* CH3 is an internal compare only. Its interrupt priority is lower than
   ADC, feedback and PN DMA. It is the sole DDS writer while ramp_running. */
void TIM2_IRQHandler(void)
{
    if(!(TIM2->SR&TIM_SR_CC3IF)||!(TIM2->DIER&TIM_DIER_CC3IE))return;
    const uint32_t cycle_begin=DWT->CYCCNT;
    TIM2->SR=~TIM_SR_CC3IF;
    const uint32_t now=TIM2->CNT,deadline=TIM2->CCR3;
    uint32_t next=deadline+RX_DDS_RAMP_PERIOD_TICKS;
    if((int32_t)(now-deadline)>(int32_t)(RX_DDS_RAMP_PERIOD_TICKS/4U))
        ++rx_dds_scheduler_late;
    if((int32_t)(next-now)<=1000)
        next=now+RX_DDS_RAMP_PERIOD_TICKS;
    TIM2->CCR3=next;
    const uint32_t word=ramp_running?RX_DdsRampWordAt(&ramp_plan,now):0U;
    if(!word) {
        timer_bits(&TIM2->DIER,TIM_DIER_CC3IE,0);
        ramp_running=0;
        ++rx_dds_scheduler_stale;
        return;
    }
    ++rx_dds_scheduler_ticks;
    if(word!=ad9834_frequency_word && AD9834_SetTuningWord(word)==HAL_OK) {
        const uint32_t applied_tick=TIM2->CNT;
        ++rx_dds_scheduler_writes;
        if(trace_recording)
            (void)RX_DdsHistoryAppend(&word_history,applied_tick,ad9834_frequency_word);
    }
    const uint32_t cycles=DWT->CYCCNT-cycle_begin;
    if(cycles>rx_dds_scheduler_max_cycles)rx_dds_scheduler_max_cycles=cycles;
}

bool RX_DdsSchedulePublish(const RxDdsRampPlan *plan)
{
    if(!RX_DDS_RAMP_SCHEDULE||!RX_DdsRampWordAt(plan,TIM2->CNT))return false;
    const uint32_t prior=__get_PRIMASK();__disable_irq();
    ramp_plan=*plan;
    if(!ramp_running) {
        ramp_running=1;
        TIM2->CCR3=TIM2->CNT+RX_TIMER_HZ/100000U;
        TIM2->SR=~TIM_SR_CC3IF;
        TIM2->DIER|=TIM_DIER_CC3IE;
    }
    __DMB();__set_PRIMASK(prior);
    return true;
}

void RX_DdsScheduleStop(void)
{
    if(!ramp_running)return;
    const uint32_t prior=__get_PRIMASK();__disable_irq();
    ramp_running=0;
    TIM2->DIER&=~TIM_DIER_CC3IE;
    TIM2->SR=~TIM_SR_CC3IF;
    __DMB();__set_PRIMASK(prior);
}

static HAL_StatusTypeDef init_dma(DMA_HandleTypeDef *h,DMA_Stream_TypeDef *stream,
                                   uint32_t request,uint32_t direction,uint32_t mode,
                                   uint32_t priority)
{
    h->Instance=stream;h->Init.Request=request;h->Init.Direction=direction;
    h->Init.PeriphInc=DMA_PINC_DISABLE;h->Init.MemInc=DMA_MINC_ENABLE;
    h->Init.PeriphDataAlignment=DMA_PDATAALIGN_WORD;h->Init.MemDataAlignment=DMA_MDATAALIGN_WORD;
    h->Init.Mode=mode;h->Init.Priority=priority;h->Init.FIFOMode=DMA_FIFOMODE_DISABLE;
    h->Init.FIFOThreshold=DMA_FIFO_THRESHOLD_FULL;h->Init.MemBurst=DMA_MBURST_SINGLE;
    h->Init.PeriphBurst=DMA_PBURST_SINGLE;
    return HAL_DMA_Init(h);
}

HAL_StatusTypeDef RX_OutputsInit(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();__HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();__HAL_RCC_D2SRAM1_CLK_ENABLE();
    GPIOF->BSRR=pn_word(0);
    GPIO_InitTypeDef g={0};
    /* ADC-F14 is a passive SMA entry for S1. A physical jumper PF14 -> PA1
       carries the signal to TIM2_CH2; PF14 must never drive this net. */
    g.Pin=RX_DDS_FB_SMA_PIN;g.Mode=GPIO_MODE_ANALOG;g.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOF,&g);
    g.Pin=RX_PN_OUT_PIN;g.Mode=GPIO_MODE_OUTPUT_PP;g.Pull=GPIO_NOPULL;
    g.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOF,&g);
    g.Pin=RX_DDS_FB_PIN;g.Mode=GPIO_MODE_AF_PP;g.Pull=GPIO_PULLDOWN;
    g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;g.Alternate=GPIO_AF1_TIM2;HAL_GPIO_Init(GPIOA,&g);
    GPIOB->BSRR=(uint32_t)(RX_CODE_LED_PIN|RX_CARRIER_LED_PIN)<<16U;
    g.Pin=RX_CODE_LED_PIN|RX_CARRIER_LED_PIN;g.Mode=GPIO_MODE_OUTPUT_PP;
    g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_LOW;HAL_GPIO_Init(GPIOB,&g);

    /* TIM3 counts TIM2's internal compare pulses. TDE requests one GPIO
       DMA transfer per TRGI edge, independent of counter overflow. */
    TIM3->CR1=0;TIM3->CR2=0;TIM3->DIER=0;TIM3->SMCR=0;
    TIM3->PSC=0;TIM3->ARR=0xffffU;TIM3->CNT=0;
    TIM3->EGR=TIM_EGR_UG;TIM3->SR=0;
    TIM2->CR1=0;TIM2->CR2=TIM_TRGO_OC1;TIM2->SMCR=0;TIM2->DIER=0;TIM2->CCER=0;
    TIM2->PSC=0;TIM2->ARR=0xffffffffUL;TIM2->CNT=0;
    /* CH2 input directly on TI2, rising-edge capture every second period. */
    TIM2->CCMR1=TIM_CCMR1_CC2S_0|TIM_CCMR1_IC2PSC_0;
    TIM2->CCMR2=0; /* CH3 output compare, no pin and IRQ disabled until ramp */
    /* CH1 is output compare timing only; no alternate-function pin. */
    TIM2->EGR=TIM_EGR_UG;TIM2->SR=0;TIM2->CR1=TIM_CR1_CEN;

    if(init_dma(&code_dma,DMA1_Stream0,DMA_REQUEST_TIM2_CH1,DMA_MEMORY_TO_PERIPH,DMA_CIRCULAR,DMA_PRIORITY_HIGH)!=HAL_OK)
        return HAL_ERROR;
    if(init_dma(&feedback_dma,DMA1_Stream1,DMA_REQUEST_TIM2_CH2,DMA_PERIPH_TO_MEMORY,DMA_NORMAL,DMA_PRIORITY_HIGH)!=HAL_OK)
        return HAL_ERROR;
    if(init_dma(&pin_dma,DMA1_Stream2,DMA_REQUEST_TIM3_TRIG,DMA_MEMORY_TO_PERIPH,DMA_CIRCULAR,DMA_PRIORITY_VERY_HIGH)!=HAL_OK)
        return HAL_ERROR;
    code_dma.XferHalfCpltCallback=code_half;code_dma.XferCpltCallback=code_full;code_dma.XferErrorCallback=code_error;
    feedback_dma.XferCpltCallback=feedback_complete;feedback_dma.XferErrorCallback=feedback_error;
    pin_dma.XferErrorCallback=code_error;
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn,3,0); HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn,5,0); HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream2_IRQn,3,0); HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
    HAL_NVIC_SetPriority(TIM2_IRQn,6,0); HAL_NVIC_EnableIRQ(TIM2_IRQn);
    return HAL_OK;
}

void RX_CodeOutputUpdate(const RxCodeModel *model,float observed_delay_samples)
{
    if(RX_PN_CONTINUOUS_CLOCK) {
        const uint32_t begin=DWT->CYCCNT;
        const uint32_t now=TIM2->CNT;
        if(RX_PnClockObserve(&pn_clock,model,
                             (double)observed_delay_samples*RX_SAMPLE_TICKS,now))
            ++rx_pn_clock_updates;
        rx_pn_clock_cycles=DWT->CYCCNT-begin;
        if(pn_clock.valid)model=&pn_clock.model;
        rx_pn_clock_ready=pn_clock.ready;
        rx_pn_clock_fast=pn_clock.fast;
        rx_pn_clock_error_ns=(float)(pn_clock.error_ticks*(1e9/RX_TIMER_HZ));
        rx_pn_clock_filtered_ns=(float)(pn_clock.filtered_error_ticks*(1e9/RX_TIMER_HZ));
        rx_pn_clock_trim_ns=(float)(pn_clock.trim_ticks_per_period*(1e9/RX_TIMER_HZ));
        rx_pn_clock_base_period=pn_clock.rate_period_ticks;
        rx_pn_clock_command_period=model->period_ticks;
    }
    uint32_t prior=__get_PRIMASK();__disable_irq();
    edge_model=*model;__DMB();__set_PRIMASK(prior);
}

void RX_CodeOutputStop(void)
{
    code_disable_requests();
    (void)HAL_DMA_Abort(&code_dma);
    (void)HAL_DMA_Abort(&pin_dma);
    GPIOF->BSRR=pn_word(0);
    pin_mismatch=false;
    if(RX_PN_CONTINUOUS_CLOCK)RX_PnClockReset(&pn_clock);
    rx_pn_clock_ready=0;rx_pn_clock_updates=0;rx_pn_clock_fast=0;
    rx_pn_clock_cycles=0;rx_pn_clock_error_ns=0;rx_pn_clock_filtered_ns=0;
    rx_pn_clock_trim_ns=0;rx_pn_clock_base_period=0;rx_pn_clock_command_period=0;
}

HAL_StatusTypeDef RX_CodeOutputStart(const RxCodeModel *model,float observed_delay_samples)
{
    RX_CodeOutputStop();rx_pn_fault=0;RX_CodeOutputUpdate(model,observed_delay_samples);
    /* Give the foreground enough time to populate the first queue and enable
       the timer before the first absolute compare deadline. */
    uint32_t first=RX_CodeFirstEdge(&edge_model,TIM2->CNT+RX_TIMER_HZ/500U,&last_chip);
    uint8_t initial_level=F_PN1000[(last_chip+RX_CODE_CHIPS-1U)%RX_CODE_CHIPS];
    uint8_t first_level=F_PN1000[last_chip];
    /* Every scheduled edge changes level. Two alternating BSRR commands
       repeated in an even circular queue preserve the ROM's polarity. */
    for(unsigned i=0;i<RX_EDGE_QUEUE;++i)
        pin_queue[i]=pn_word(first_level^(i&1U));
    last_edge_tick=first;fill_edges(0,RX_EDGE_QUEUE);
    if((int32_t)(first-TIM2->CNT)<1000) {rx_pn_fault=0x40000U;return HAL_ERROR;}
    TIM2->CCR1=first;TIM2->SR=~TIM_SR_CC1IF;
    TIM3->CNT=0;TIM3->SR=0;
    TIM3->SMCR=TIM_TS_ITR1|TIM_SLAVEMODE_EXTERNAL1;
    TIM3->CR1=TIM_CR1_CEN;
    if(HAL_DMA_Start_IT(&code_dma,(uint32_t)edge_queue,(uint32_t)&TIM2->CCR1,RX_EDGE_QUEUE)!=HAL_OK) {
        RX_CodeOutputStop();rx_pn_fault=0x40001U;return HAL_ERROR;
    }
    if(HAL_DMA_Start_IT(&pin_dma,(uint32_t)pin_queue,(uint32_t)&GPIOF->BSRR,RX_EDGE_QUEUE)!=HAL_OK) {
        RX_CodeOutputStop();rx_pn_fault=0x40002U;return HAL_ERROR;
    }
    /* The GPIO pattern is immutable, so only its DMA error needs an IRQ. */
    __HAL_DMA_DISABLE_IT(&pin_dma,DMA_IT_TC|DMA_IT_HT);
    if((int32_t)(first-TIM2->CNT)<1000) {
        RX_CodeOutputStop();rx_pn_fault=0x40000U;return HAL_ERROR;
    }
    GPIOF->BSRR=pn_word(initial_level);
    __DMB();
    uint32_t prior=__get_PRIMASK();__disable_irq();
    rx_pn_active=1;TIM3->DIER=TIM_DIER_TDE;
    TIM2->DIER|=TIM_DIER_CC1DE;
    __set_PRIMASK(prior);
    return HAL_OK;
}

void RX_CodeOutputService(void)
{
    if(!rx_pn_active) {
        if(rx_pn_fault && ((DMA1_Stream0->CR|DMA1_Stream2->CR)&DMA_SxCR_EN))
            RX_CodeOutputStop();
        return;
    }

    /* TIM3 counts the actual compare pulses. Both DMA streams should
       consume exactly one word per pulse. Allow brief in-flight requests,
       but re-arm on a persistent mismatch to avoid incorrect polarity. */
    uint32_t before=TIM3->CNT;
    uint32_t compare_remaining=__HAL_DMA_GET_COUNTER(&code_dma);
    uint32_t pin_remaining=__HAL_DMA_GET_COUNTER(&pin_dma);
    uint32_t after=TIM3->CNT;
    if(before!=after) return;
    const uint32_t mask=RX_EDGE_QUEUE-1U;
    uint32_t expected=(0U-after)&mask;
    if((compare_remaining&mask)==expected&&(pin_remaining&mask)==expected) {
        pin_mismatch=false;
        if(after!=0U) rx_pn_started=1;
        return;
    }
    uint32_t now=TIM2->CNT;
    if(!pin_mismatch) {
        pin_mismatch=true;pin_mismatch_tick=now;
    } else if((uint32_t)(now-pin_mismatch_tick)>RX_TIMER_HZ/50000U) {
        RX_CodeOutputStop();rx_pn_fault=0x100000U;
    }
}

bool RX_FeedbackStart(uint32_t ftw,unsigned count)
{
    if(feedback_active||feedback_ready||
       (count!=RX_FEEDBACK_EDGES && count!=RX_FEEDBACK_SWEEP_EDGES && count!=RX_FEEDBACK_FAST_EDGES))
        return false;
    timer_bits(&TIM2->CCER,TIM_CCER_CC2E,0);timer_bits(&TIM2->DIER,TIM_DIER_CC2DE,0);
    TIM2->SR=~(TIM_SR_CC2IF|TIM_SR_CC2OF);
    const uint32_t prior=__get_PRIMASK();__disable_irq();
    feedback_variable=ramp_running;
    feedback_ftw=feedback_variable?ad9834_frequency_word:ftw;
    if(feedback_variable)RX_DdsHistoryStart(&word_history,TIM2->CNT,feedback_ftw);
    trace_recording=feedback_variable;
    __DMB();__set_PRIMASK(prior);
    feedback_count=count;
    rx_feedback_fault=0;
    if(HAL_DMA_Start_IT(&feedback_dma,(uint32_t)&TIM2->CCR2,(uint32_t)feedback,feedback_count)!=HAL_OK) {
        trace_recording=0;
        return false;
    }
    feedback_active=1;
    timer_bits(&TIM2->DIER,0,TIM_DIER_CC2DE);timer_bits(&TIM2->CCER,0,TIM_CCER_CC2E);
    return true;
}

bool RX_FeedbackTake(RxFeedbackObservation *observation)
{
    if(!feedback_ready)return false;
    __DMB();
    const uint32_t cycle_begin=DWT->CYCCNT;
    bool valid;
    if(feedback_variable) {
        RxDdsWordHistory snapshot;
        const uint32_t prior=__get_PRIMASK();__disable_irq();
        const uint32_t evaluated_tick=TIM2->CNT;
        trace_recording=0;
        snapshot=word_history;
        __DMB();__set_PRIMASK(prior);
        valid=RX_FeedbackAnalyzeVariable(feedback,feedback_count,&snapshot,evaluated_tick,observation);
    } else valid=RX_FeedbackAnalyze(feedback,feedback_count,feedback_ftw,observation);
    rx_dds_feedback_cycles=DWT->CYCCNT-cycle_begin;
    if(!valid) rx_feedback_fault=0x20000U;
    feedback_ready=0;return valid;
}
bool RX_FeedbackBusy(void) { return feedback_active!=0; }

void RX_FeedbackAbort(void)
{
    timer_bits(&TIM2->DIER,TIM_DIER_CC2DE,0);timer_bits(&TIM2->CCER,TIM_CCER_CC2E,0);
    trace_recording=0;
    (void)HAL_DMA_Abort(&feedback_dma);feedback_active=0;feedback_ready=0;
}
