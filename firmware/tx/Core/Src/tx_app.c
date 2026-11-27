#include "tx_app.h"
#include "tx_waveform.h"
#include "tx_switch.h"
#include "ad9959_vendor.h"
#ifdef TX_DIAG_TX_APP
#include "dds_diag.h"
#define DDS_DIAG_STAGE(n) DDS_Diagnostic_CaptureStage(n)
#else
#define DDS_DIAG_STAGE(n) ((void)0)
#endif

#define TX_DDS_A AD9959_VENDOR_CH0
#define TX_DDS_C AD9959_VENDOR_CH1
#define TX_DDS_ALL (AD9959_VENDOR_CH0 | AD9959_VENDOR_CH1 | AD9959_VENDOR_CH2 | AD9959_VENDOR_CH3)
#define TX_DDS_C_INDEX 1U

_Static_assert(TX_PN_PIN_MASK == (TX_B_PIN | AD9959_PS1_Pin), "PN GPIO mapping mismatch");
_Static_assert(TX_AMPLITUDE_A <= 1023U && TX_AMPLITUDE_C <= 1023U, "DDS amplitude is 10 bits");

/* DMA1/2 cannot read DTCM. Link explicitly into D2 SRAM, not default .bss.
   Fill the entire array at runtime; clean it if D-cache is enabled. */
static uint32_t pn_dma_words[TX_PN_COUNT] __attribute__((section(".tx_dma"), aligned(32)));
static DMA_HandleTypeDef hdma_tx;

volatile uint32_t tx_init_step = 0;
volatile uint32_t tx_error = 0;
volatile uint32_t tx_timer_hz = 0;
volatile uint32_t tx_timer_arr = 0;
volatile uint32_t tx_frequency_hz = TX_CARRIER_CENTER_HZ;
volatile uint32_t tx_dma_remaining = 0;
volatile uint32_t tx_control_update_count = 0;
volatile uint8_t tx_amp_pending = 0U;
volatile uint32_t tx_amp_attempt_count = 0U;
static uint32_t amp_last_attempt;
volatile uint8_t tx_a_enabled = 0;
volatile uint8_t tx_c_enabled = 0;
volatile uint8_t tx_fm_enabled = 0U;
volatile uint8_t tx_fm_held = 0U;

static TxFmState fm;
static uint32_t last_tick;

static TxSwitch switch_a, switch_c, switch_fm, switch_hold;

static uint8_t switch_closed(uint16_t pin)
{
    return HAL_GPIO_ReadPin(TX_KEY_PORT, pin) == GPIO_PIN_RESET ? 1U : 0U;
}

static void tx_gpio_init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIOA->BSRR = TX_PnFirstWord();
    io.Pin = TX_PN_PIN_MASK;
    io.Mode = GPIO_MODE_OUTPUT_PP;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &io);
    io.Pin = TX_KEY_A_PIN | TX_KEY_C_PIN | TX_KEY_FM_PIN | TX_KEY_HOLD_PIN;
    io.Mode = GPIO_MODE_INPUT;
    io.Pull = GPIO_PULLUP;
    io.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(TX_KEY_PORT, &io);
}

static uint32_t timer_kernel_clock(void)
{
    const uint32_t pclk = HAL_RCC_GetPCLK2Freq();
    const uint32_t hclk = HAL_RCC_GetHCLKFreq();
    /* RM0433: TIMPRE=0 -> PCLK or 2*PCLK; TIMPRE=1 -> HCLK or 4*PCLK. */
    if ((RCC->CFGR & RCC_CFGR_TIMPRE) == 0U)
        return (pclk == hclk) ? pclk : (pclk * 2U);
    return (hclk <= 4U * pclk) ? hclk : (4U * pclk);
}

static HAL_StatusTypeDef pn_start(void)
{
    __HAL_RCC_D2SRAM1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM1_FORCE_RESET();
    __HAL_RCC_TIM1_RELEASE_RESET();

    tx_timer_hz = timer_kernel_clock();
    if ((tx_timer_hz < TX_CHIP_RATE_HZ) ||
        (tx_timer_hz % TX_CHIP_RATE_HZ != 0U) ||
        ((tx_timer_hz / TX_CHIP_RATE_HZ) > 65536UL)) {
        tx_error = 2U;
        return HAL_ERROR;
    }
    tx_timer_arr = tx_timer_hz / TX_CHIP_RATE_HZ - 1U;
    TX_BuildPnDmaWords(pn_dma_words);
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
        SCB_CleanDCache_by_Addr((uint32_t *)pn_dma_words, (int32_t)sizeof(pn_dma_words));
    __DSB();

    /* No output-compare pin or per-chip interrupt: TIM1 update -> DMAMUX -> DMA1. */
    hdma_tx.Instance = DMA1_Stream0;
    hdma_tx.Init.Request = DMA_REQUEST_TIM1_UP;
    hdma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_tx.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_tx.Init.Mode = DMA_CIRCULAR;
    hdma_tx.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    hdma_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    hdma_tx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    hdma_tx.Init.MemBurst = DMA_MBURST_SINGLE;
    hdma_tx.Init.PeriphBurst = DMA_PBURST_SINGLE;
    if (HAL_DMA_Init(&hdma_tx) != HAL_OK) {
        tx_error = 3U;
        return HAL_ERROR;
    }
    TIM1->CR1 = TIM_CR1_URS | TIM_CR1_ARPE;
    TIM1->DIER = 0U;
    TIM1->PSC = 0U;
    TIM1->ARR = tx_timer_arr;
    TIM1->RCR = 0U;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0U;
    TIM1->CNT = 0U;
    GPIOA->BSRR = TX_PnFirstWord();
    if (HAL_DMA_Start(&hdma_tx, (uint32_t)pn_dma_words,
                      (uint32_t)&GPIOA->BSRR, TX_PN_COUNT) != HAL_OK) {
        tx_error = 4U;
        return HAL_ERROR;
    }
    TIM1->DIER = TIM_DIER_UDE;
    TIM1->CR1 |= TIM_CR1_CEN;
    return HAL_OK;
}

/* Only change an ACR after confirming that the DDS is in the expected
   serial mode and that the selected channel was accepted. The readback is
   a register check, not a claim that analog amplitude has been measured. */
static uint8_t dds_select_verified(uint8_t channel)
{
    AD9959_Vendor_WriteData(0U, 1U, &channel);
    return AD9959_Vendor_ReadRegister(0U, 1U) == channel;
}

static uint8_t dds_write_pending_amplitudes(void)
{
    uint8_t written = 0U;
    ++tx_amp_attempt_count;
    if (AD9959_Vendor_ReadRegister(1U, 3U) != 0xCC0000UL)
        return 0U;

    if ((tx_amp_pending & TX_DDS_A) && dds_select_verified(TX_DDS_A)) {
        AD9959_Vendor_SetAmplitude(TX_DDS_A, tx_a_enabled ? TX_AMPLITUDE_A : 0U);
        AD9959_Vendor_SetDacEnabled(0U, tx_a_enabled);
        written |= TX_DDS_A;
    }
    if ((tx_amp_pending & TX_DDS_C) && dds_select_verified(TX_DDS_C)) {
        AD9959_Vendor_SetAmplitude(TX_DDS_C, tx_c_enabled ? TX_AMPLITUDE_C : 0U);
        AD9959_Vendor_SetDacEnabled(TX_DDS_C_INDEX, tx_c_enabled);
        written |= TX_DDS_C;
    }
    return written;
}

static void dds_verify_amplitudes(uint8_t written)
{
    if (AD9959_Vendor_ReadRegister(1U, 3U) != 0xCC0000UL) return;
    if ((written & TX_DDS_A) && dds_select_verified(TX_DDS_A) &&
        AD9959_Vendor_ReadRegister(6U, 3U) ==
            (0x1000UL | (tx_a_enabled ? TX_AMPLITUDE_A : 0U)) &&
        AD9959_Vendor_ReadRegister(3U, 3U) ==
            (0x000300UL | (tx_a_enabled ? 0U : 0x40UL))) {
        tx_amp_pending &= (uint8_t)~TX_DDS_A;
    }
    if ((written & TX_DDS_C) && dds_select_verified(TX_DDS_C) &&
        AD9959_Vendor_ReadRegister(6U, 3U) ==
            (0x1000UL | (tx_c_enabled ? TX_AMPLITUDE_C : 0U)) &&
        AD9959_Vendor_ReadRegister(3U, 3U) ==
            (0xC00300UL | (tx_c_enabled ? 0U : 0x40UL))) {
        tx_amp_pending &= (uint8_t)~TX_DDS_C;
    }
}

static void dds_mute_c(void)
{
    /* An invalid PN stream must silence C; leave independent carrier A alone. */
    AD9959_Vendor_SetAmplitude(TX_DDS_C, 0U);
    AD9959_Vendor_SetDacEnabled(TX_DDS_C_INDEX, 0U);
    AD9959_Vendor_IOUpdate();
    tx_c_enabled = 0U;
}

HAL_StatusTypeDef TX_App_Init(void)
{
    tx_init_step = 1U;
    AD9959_Vendor_InitAfterPowerUp();
    DDS_DIAG_STAGE(1);
    tx_gpio_init();
    DDS_DIAG_STAGE(2);
    tx_init_step = 2U;

    /* Initial reset is done by Vendor_Init only. Program both channel FTWs
       before one IO_UPDATE, so their accumulators begin together. */
    AD9959_Vendor_SetAmplitude(TX_DDS_ALL, 0U);
    DDS_DIAG_STAGE(3);
    /* CFR reset value 0x000302 holds the CH0 phase accumulator at zero.
       The working original reference channel explicitly disabled modulation,
       writing CFR=0x000300 and releasing the accumulator. Do the same on A. */
    if (AD9959_Vendor_DisableModulation(0U) != HAL_OK) {
        tx_error = 1U;
        return HAL_ERROR;
    }
    DDS_DIAG_STAGE(4);
    if (AD9959_Vendor_ConfigPSK2Buffered(TX_DDS_C_INDEX, TX_CARRIER_CENTER_HZ,
                                       0U, 0U, 18000U) != HAL_OK) {
        tx_error = 1U;
        return HAL_ERROR;
    }
    AD9959_Vendor_SetFrequency(TX_DDS_A | TX_DDS_C, TX_CARRIER_CENTER_HZ);
    AD9959_Vendor_SetPhase(TX_DDS_A, 0U);
    /* A is enabled by default, while its phase accumulator runs continuously. */
    AD9959_Vendor_SetAmplitude(TX_DDS_A, TX_AMPLITUDE_A);
    AD9959_Vendor_IOUpdate();
    tx_a_enabled = 1U;
    DDS_DIAG_STAGE(5);
    tx_init_step = 3U;

    if (pn_start() != HAL_OK)
        return HAL_ERROR;
    DDS_DIAG_STAGE(6);
    tx_init_step = 4U;

    /* Enable C only after the continuous B stream has started. */
    AD9959_Vendor_SetAmplitude(TX_DDS_C, TX_AMPLITUDE_C);
    AD9959_Vendor_IOUpdate();
    tx_c_enabled = 1U;
    DDS_DIAG_STAGE(7);
    last_tick = HAL_GetTick();
    TX_SwitchInit(&switch_a, switch_closed(TX_KEY_A_PIN), last_tick);
    TX_SwitchInit(&switch_c, switch_closed(TX_KEY_C_PIN), last_tick);
    TX_SwitchInit(&switch_fm, switch_closed(TX_KEY_FM_PIN), last_tick);
    TX_SwitchInit(&switch_hold, switch_closed(TX_KEY_HOLD_PIN), last_tick);
    tx_init_step = 5U;
    return HAL_OK;
}

void TX_App_Process(void)
{
    if (tx_error != 0U) return;
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - last_tick;
    if (elapsed == 0U) return;
    last_tick = now;
    tx_dma_remaining = DMA1_Stream0->NDTR;
    if (((DMA1_Stream0->CR & DMA_SxCR_EN) == 0U) ||
        ((DMA1->LISR & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_FEIF0)) != 0U)) {
        tx_error = 5U;
        TIM1->DIER &= ~TIM_DIER_UDE;
        TIM1->CR1 &= ~TIM_CR1_CEN;
        dds_mute_c();
        return;
    }

    uint8_t control_update = 0U;
    uint8_t frequency_update = 0U;
    uint8_t amp_written = 0U;
    if (TX_SwitchUpdate(&switch_a, switch_closed(TX_KEY_A_PIN), now)) {
        tx_a_enabled ^= 1U;
        tx_amp_pending |= TX_DDS_A;
        control_update = 1U;
    }
    if (TX_SwitchUpdate(&switch_c, switch_closed(TX_KEY_C_PIN), now)) {
        tx_c_enabled ^= 1U;
        tx_amp_pending |= TX_DDS_C;
        control_update = 1U;
    }
    const uint8_t fm_button = TX_SwitchUpdate(&switch_fm, switch_closed(TX_KEY_FM_PIN), now);
    const uint8_t hold_button = TX_SwitchUpdate(&switch_hold, switch_closed(TX_KEY_HOLD_PIN), now);
    const uint8_t was_held = fm.held;
    const uint32_t freq = TX_FmUpdate(&fm, elapsed, fm_button, hold_button);
    if (fm_button || was_held != fm.held) {
        tx_fm_enabled = fm.enabled;
        tx_fm_held = fm.held;
        control_update = 1U;
    }
    if (freq != tx_frequency_hz) {
        /* One common CSR mask, one FTW, one update for both channels. */
        AD9959_Vendor_SetFrequency(TX_DDS_A | TX_DDS_C, freq);
        tx_frequency_hz = freq;
        frequency_update = 1U;
    }
    if (control_update) ++tx_control_update_count;

    /* Retry failed amplitude writes at 10 Hz, without resetting DDS or PN. */
    if (tx_amp_pending && (control_update || (uint32_t)(now - amp_last_attempt) >= 100U)) {
        amp_last_attempt = now;
        amp_written = dds_write_pending_amplitudes();
    }

    if (amp_written || fm_button) {
        AD9959_Vendor_IOUpdate();
        if (amp_written) dds_verify_amplitudes(amp_written);
    } else if (frequency_update) {
        AD9959_Vendor_IOUpdateFast();
    }
}
