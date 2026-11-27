#include "ad9959_vendor.h"
#include "main.h"

#define AD9959_VENDOR_CSR_ADDRESS       0x00U
#define AD9959_VENDOR_FR1_ADDRESS       0x01U
#define AD9959_VENDOR_FR2_ADDRESS       0x02U
#define AD9959_VENDOR_CFR_ADDRESS       0x03U
#define AD9959_VENDOR_CFTW0_ADDRESS     0x04U
#define AD9959_VENDOR_CPOW0_ADDRESS     0x05U
#define AD9959_VENDOR_ACR_ADDRESS       0x06U
/* Address 0x0A is Channel Word 1 (CW1), not a zero-based profile index. */
#define AD9959_VENDOR_CW1_ADDRESS        0x0AU
#define AD9959_VENDOR_HALF_PERIOD_US    1U
#define AD9959_VENDOR_SYSCLK_HZ         475000000ULL
#define AD9959_VENDOR_FTW_SCALE         4294967296ULL
#define AD9959_VENDOR_CHANNEL_COUNT      4U
#define AD9959_VENDOR_MIN_FREQUENCY_HZ  1UL
#define AD9959_VENDOR_MAX_FREQUENCY_HZ  190000000UL
#define AD9959_VENDOR_MAX_AMPLITUDE      1023U
#define AD9959_VENDOR_MAX_PHASE_CDEG     35999U
#define AD9959_VENDOR_PHASE_SCALE        16384UL
#define AD9959_VENDOR_FULL_TURN_CDEG     36000UL
#define AD9959_VENDOR_ACR_ENABLE         0x00001000UL
#define AD9959_VENDOR_AFP_DISABLED       0x00U
#define AD9959_VENDOR_AFP_ASK            0x40U
#define AD9959_VENDOR_AFP_FSK            0x80U
#define AD9959_VENDOR_AFP_PSK            0xC0U
#define AD9959_VENDOR_AFP_MASK           0xC0U
#define AD9959_VENDOR_SWEEP_ENABLE_MASK  0x40U
#define AD9959_VENDOR_DEMO_TOGGLE_MS     5000UL

volatile uint32_t ad9959_vendor_step = 0U;
volatile uint32_t ad9959_vendor_write_count = 0U;
volatile uint8_t ad9959_vendor_last_address = 0U;
volatile uint8_t ad9959_vendor_last_data[4] = {0U, 0U, 0U, 0U};
volatile uint8_t ad9959_vendor_last_length = 0U;
/* Software flow completion flag only; it does not prove hardware PLL lock. */
volatile uint8_t ad9959_vendor_pll_configured = 0U;
volatile uint8_t ad9959_vendor_cycle_counter_ok = 0U;
volatile uint8_t ad9959_vendor_init_verified = 0U;
volatile uint8_t ad9959_vendor_init_attempts = 0U;
volatile uint32_t ad9959_vendor_init_csr = 0U;
volatile uint32_t ad9959_vendor_init_fr1 = 0U;
volatile uint32_t ad9959_vendor_last_frequency_word = 0U;
volatile uint32_t ad9959_vendor_last_frequency_hz = 0U;
volatile uint8_t ad9959_vendor_modulation_test_running = 0U;
volatile uint8_t ad9959_vendor_modulation_profile_level = 0U;
volatile uint32_t ad9959_vendor_modulation_toggle_count = 0U;
volatile uint8_t ad9959_vendor_last_fr1[3] = {0xCCU, 0x00U, 0x00U};
volatile uint8_t ad9959_vendor_last_cfr[4][3] =
{
    {0x00U, 0x03U, 0x02U},
    {0x00U, 0x03U, 0x02U},
    {0x00U, 0x03U, 0x02U},
    {0x00U, 0x03U, 0x02U}
};
volatile uint32_t ad9959_vendor_last_cw1[4] = {0U, 0U, 0U, 0U};
volatile uint32_t ad9959_vendor_last_ftw0[4] = {0U, 0U, 0U, 0U};

static uint8_t ad9959_vendor_powerup_wait_complete = 0U;
static uint32_t ad9959_vendor_modulation_last_tick = 0U;
static uint8_t ad9959_vendor_fr1_shadow[3] = {0xCCU, 0x00U, 0x00U};
/* CFR reset value is 0x000302; only AFP and linear-sweep bits are changed. */
static uint8_t ad9959_vendor_cfr_shadow[4][3] =
{
    {0x00U, 0x03U, 0x02U},
    {0x00U, 0x03U, 0x02U},
    {0x00U, 0x03U, 0x02U},
    {0x00U, 0x03U, 0x02U}
};
static GPIO_TypeDef *const ad9959_vendor_profile_ports[4] =
{
    AD9959_PS0_GPIO_Port,
    AD9959_PS1_GPIO_Port,
    AD9959_PS2_GPIO_Port,
    AD9959_PS3_GPIO_Port
};
static const uint16_t ad9959_vendor_profile_pins[4] =
{
    AD9959_PS0_Pin,
    AD9959_PS1_Pin,
    AD9959_PS2_Pin,
    AD9959_PS3_Pin
};

static void AD9959_Vendor_EnableCycleCounter(void);
static void AD9959_Vendor_DelayUs(uint32_t microseconds);
static void AD9959_Vendor_RecordWrite(uint8_t register_address,
                                      uint8_t number_of_registers,
                                      const uint8_t *register_data);
static uint8_t AD9959_Vendor_ChannelMask(uint8_t channel);
static uint8_t AD9959_Vendor_FrequencyIsValid(uint32_t frequency_hz);
static uint32_t AD9959_Vendor_FrequencyToWord(uint32_t frequency_hz);
static uint16_t AD9959_Vendor_PhaseToWord(uint16_t phase_cdeg);
static void AD9959_Vendor_SelectChannelNumber(uint8_t channel);
static void AD9959_Vendor_WriteFR1DirectMode(void);
static void AD9959_Vendor_WriteFR2DirectMode(void);
static void AD9959_Vendor_WriteCFR(uint8_t channel, uint8_t afp_bits);
static void AD9959_Vendor_WriteFTW0(uint8_t channel, uint32_t frequency_hz);
static void AD9959_Vendor_WriteCW1(uint8_t channel, uint32_t word);
static void AD9959_Vendor_WriteACR(uint16_t amplitude);
static void AD9959_Vendor_WritePhaseCdeg(uint16_t phase_cdeg);
static HAL_StatusTypeDef AD9959_Vendor_BeginModulationConfig(
    uint8_t channel,
    uint8_t afp_bits);
static HAL_StatusTypeDef AD9959_Vendor_ConfigASK2NoUpdate(
    uint8_t channel,
    uint32_t carrier_hz,
    uint16_t amplitude_0,
    uint16_t amplitude_1,
    uint16_t phase_cdeg);
static HAL_StatusTypeDef AD9959_Vendor_ConfigFSK2NoUpdate(
    uint8_t channel,
    uint32_t frequency_0_hz,
    uint32_t frequency_1_hz,
    uint16_t amplitude,
    uint16_t phase_cdeg);
static HAL_StatusTypeDef AD9959_Vendor_ConfigPSK2NoUpdate(
    uint8_t channel,
    uint32_t carrier_hz,
    uint16_t amplitude,
    uint16_t phase_0_cdeg,
    uint16_t phase_1_cdeg);
static HAL_StatusTypeDef AD9959_Vendor_DisableModulationNoUpdate(
    uint8_t channel);

static void AD9959_Vendor_EnableCycleCounter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    __DSB();
    __ISB();
    /* Cortex-M7 can leave DWT locked without an attached debugger. */
    if ((DWT->LSR & 0x3U) == 0x3U) {
        DWT->LAR = 0xC5ACCE55UL;
        __DSB();
    }
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
    const uint32_t first = DWT->CYCCNT;
    for (uint32_t i = 0U; i < 16U; ++i) { __NOP(); }
    ad9959_vendor_cycle_counter_ok = (DWT->CYCCNT != first) ? 1U : 0U;
}

static void AD9959_Vendor_DelayUs(uint32_t microseconds)
{
    uint32_t start;
    uint32_t cycles;
    uint32_t cycles_per_us = SystemCoreClock / 1000000U;

    if ((microseconds == 0U) || (cycles_per_us == 0U))
    {
        return;
    }

    cycles = cycles_per_us * microseconds;
    if (ad9959_vendor_cycle_counter_ok == 0U) {
        /* Conservative slower GPIO timing if the counter cannot run. */
        while (cycles-- != 0U) { __NOP(); }
        return;
    }
    start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
    }
}

static void AD9959_Vendor_RecordWrite(uint8_t register_address,
                                      uint8_t number_of_registers,
                                      const uint8_t *register_data)
{
    uint8_t index;

    ad9959_vendor_last_address = register_address;
    ad9959_vendor_last_length = number_of_registers;
    for (index = 0U; index < 4U; ++index)
    {
        if ((register_data != NULL) && (index < number_of_registers))
        {
            ad9959_vendor_last_data[index] = register_data[index];
        }
        else
        {
            ad9959_vendor_last_data[index] = 0U;
        }
    }
    ++ad9959_vendor_write_count;
}

static uint8_t AD9959_Vendor_ChannelMask(uint8_t channel)
{
    return (uint8_t)(AD9959_VENDOR_CH0 << channel);
}

static uint8_t AD9959_Vendor_FrequencyIsValid(uint32_t frequency_hz)
{
    return (uint8_t)((frequency_hz >= AD9959_VENDOR_MIN_FREQUENCY_HZ) &&
                     (frequency_hz <= AD9959_VENDOR_MAX_FREQUENCY_HZ));
}

static uint32_t AD9959_Vendor_FrequencyToWord(uint32_t frequency_hz)
{
    return (uint32_t)(((uint64_t)frequency_hz *
                       AD9959_VENDOR_FTW_SCALE) /
                      AD9959_VENDOR_SYSCLK_HZ);
}

static uint16_t AD9959_Vendor_PhaseToWord(uint16_t phase_cdeg)
{
    return (uint16_t)(((uint32_t)phase_cdeg *
                       AD9959_VENDOR_PHASE_SCALE) /
                      AD9959_VENDOR_FULL_TURN_CDEG);
}

static void AD9959_Vendor_SelectChannelNumber(uint8_t channel)
{
    uint8_t channel_data[1] = {AD9959_Vendor_ChannelMask(channel)};

    AD9959_Vendor_WriteData(AD9959_VENDOR_CSR_ADDRESS, 1U, channel_data);
}

static void AD9959_Vendor_WriteFR1DirectMode(void)
{
    uint8_t index;

    /*
     * Match the reference LEVEL_MOD_2 setup: replace the complete FR1[15:8]
     * byte with zero. The verified x19 PLL fields remain CC in FR1[23:16].
     */
    ad9959_vendor_fr1_shadow[1] = 0x00U;
    for (index = 0U; index < 3U; ++index)
    {
        ad9959_vendor_last_fr1[index] = ad9959_vendor_fr1_shadow[index];
    }
    AD9959_Vendor_WriteData(AD9959_VENDOR_FR1_ADDRESS,
                            3U,
                            ad9959_vendor_fr1_shadow);
}

static void AD9959_Vendor_WriteFR2DirectMode(void)
{
    static const uint8_t fr2_data[2] = {0x00U, 0x00U};

    AD9959_Vendor_WriteData(AD9959_VENDOR_FR2_ADDRESS, 2U, fr2_data);
}

static void AD9959_Vendor_WriteCFR(uint8_t channel, uint8_t afp_bits)
{
    uint8_t index;

    /* Match CFR_data[0] = Modulation in the reference initializer. */
    ad9959_vendor_cfr_shadow[channel][0] =
        (uint8_t)(afp_bits & AD9959_VENDOR_AFP_MASK);
    ad9959_vendor_cfr_shadow[channel][1] &=
        (uint8_t)(~AD9959_VENDOR_SWEEP_ENABLE_MASK);
    /*
     * The reference modulation initializer explicitly writes CFR[7:0]=0
     * instead of retaining the 0x02 reset value.
     */
    ad9959_vendor_cfr_shadow[channel][2] = 0x00U;

    for (index = 0U; index < 3U; ++index)
    {
        ad9959_vendor_last_cfr[channel][index] =
            ad9959_vendor_cfr_shadow[channel][index];
    }
    AD9959_Vendor_WriteData(AD9959_VENDOR_CFR_ADDRESS,
                            3U,
                            ad9959_vendor_cfr_shadow[channel]);
}

static void AD9959_Vendor_WriteFTW0(uint8_t channel, uint32_t frequency_hz)
{
    uint8_t data[4];
    uint32_t word = AD9959_Vendor_FrequencyToWord(frequency_hz);

    data[0] = (uint8_t)(word >> 24);
    data[1] = (uint8_t)(word >> 16);
    data[2] = (uint8_t)(word >> 8);
    data[3] = (uint8_t)word;
    ad9959_vendor_last_ftw0[channel] = word;
    ad9959_vendor_last_frequency_hz = frequency_hz;
    ad9959_vendor_last_frequency_word = word;
    AD9959_Vendor_WriteData(AD9959_VENDOR_CFTW0_ADDRESS, 4U, data);
}

static void AD9959_Vendor_WriteCW1(uint8_t channel, uint32_t word)
{
    uint8_t data[4];

    data[0] = (uint8_t)(word >> 24);
    data[1] = (uint8_t)(word >> 16);
    data[2] = (uint8_t)(word >> 8);
    data[3] = (uint8_t)word;
    ad9959_vendor_last_cw1[channel] = word;
    AD9959_Vendor_WriteData(AD9959_VENDOR_CW1_ADDRESS, 4U, data);
}

static void AD9959_Vendor_WriteACR(uint16_t amplitude)
{
    uint8_t data[3];
    uint32_t word = AD9959_VENDOR_ACR_ENABLE |
                    ((uint32_t)amplitude & 0x03FFUL);

    data[0] = (uint8_t)(word >> 16);
    data[1] = (uint8_t)(word >> 8);
    data[2] = (uint8_t)word;
    AD9959_Vendor_WriteData(AD9959_VENDOR_ACR_ADDRESS, 3U, data);
}

static void AD9959_Vendor_WritePhaseCdeg(uint16_t phase_cdeg)
{
    uint8_t data[2];
    uint16_t word = AD9959_Vendor_PhaseToWord(phase_cdeg);

    data[0] = (uint8_t)(word >> 8);
    data[1] = (uint8_t)word;
    AD9959_Vendor_WriteData(AD9959_VENDOR_CPOW0_ADDRESS, 2U, data);
}

static HAL_StatusTypeDef AD9959_Vendor_BeginModulationConfig(
    uint8_t channel,
    uint8_t afp_bits)
{
    HAL_StatusTypeDef status;

    status = AD9959_Vendor_SetProfileLevel(channel, 0U);
    if (status != HAL_OK)
    {
        return status;
    }

    AD9959_Vendor_SelectChannelNumber(channel);
    AD9959_Vendor_WriteFR1DirectMode();
    AD9959_Vendor_WriteFR2DirectMode();
    AD9959_Vendor_WriteCFR(channel, afp_bits);
    return HAL_OK;
}

static HAL_StatusTypeDef AD9959_Vendor_ConfigASK2NoUpdate(
    uint8_t channel,
    uint32_t carrier_hz,
    uint16_t amplitude_0,
    uint16_t amplitude_1,
    uint16_t phase_cdeg)
{
    HAL_StatusTypeDef status;
    uint32_t cw1_word;

    if ((channel >= AD9959_VENDOR_CHANNEL_COUNT) ||
        (AD9959_Vendor_FrequencyIsValid(carrier_hz) == 0U) ||
        (amplitude_0 > AD9959_VENDOR_MAX_AMPLITUDE) ||
        (amplitude_1 > AD9959_VENDOR_MAX_AMPLITUDE) ||
        (phase_cdeg > AD9959_VENDOR_MAX_PHASE_CDEG))
    {
        return HAL_ERROR;
    }

    status = AD9959_Vendor_BeginModulationConfig(channel,
                                                  AD9959_VENDOR_AFP_ASK);
    if (status != HAL_OK)
    {
        return status;
    }
    AD9959_Vendor_WriteFTW0(channel, carrier_hz);
    AD9959_Vendor_WritePhaseCdeg(phase_cdeg);
    AD9959_Vendor_WriteACR(amplitude_0);
    cw1_word = ((uint32_t)amplitude_1 & 0x03FFUL) << 22;
    AD9959_Vendor_WriteCW1(channel, cw1_word);
    return HAL_OK;
}

static HAL_StatusTypeDef AD9959_Vendor_ConfigFSK2NoUpdate(
    uint8_t channel,
    uint32_t frequency_0_hz,
    uint32_t frequency_1_hz,
    uint16_t amplitude,
    uint16_t phase_cdeg)
{
    HAL_StatusTypeDef status;
    uint32_t frequency_1_word;

    if ((channel >= AD9959_VENDOR_CHANNEL_COUNT) ||
        (AD9959_Vendor_FrequencyIsValid(frequency_0_hz) == 0U) ||
        (AD9959_Vendor_FrequencyIsValid(frequency_1_hz) == 0U) ||
        (amplitude > AD9959_VENDOR_MAX_AMPLITUDE) ||
        (phase_cdeg > AD9959_VENDOR_MAX_PHASE_CDEG))
    {
        return HAL_ERROR;
    }

    status = AD9959_Vendor_BeginModulationConfig(channel,
                                                  AD9959_VENDOR_AFP_FSK);
    if (status != HAL_OK)
    {
        return status;
    }
    AD9959_Vendor_WriteFTW0(channel, frequency_0_hz);
    frequency_1_word = AD9959_Vendor_FrequencyToWord(frequency_1_hz);
    AD9959_Vendor_WriteCW1(channel, frequency_1_word);
    AD9959_Vendor_WriteACR(amplitude);
    AD9959_Vendor_WritePhaseCdeg(phase_cdeg);
    return HAL_OK;
}

static HAL_StatusTypeDef AD9959_Vendor_ConfigPSK2NoUpdate(
    uint8_t channel,
    uint32_t carrier_hz,
    uint16_t amplitude,
    uint16_t phase_0_cdeg,
    uint16_t phase_1_cdeg)
{
    HAL_StatusTypeDef status;
    uint16_t phase_1_word;
    uint32_t cw1_word;

    if ((channel >= AD9959_VENDOR_CHANNEL_COUNT) ||
        (AD9959_Vendor_FrequencyIsValid(carrier_hz) == 0U) ||
        (amplitude > AD9959_VENDOR_MAX_AMPLITUDE) ||
        (phase_0_cdeg > AD9959_VENDOR_MAX_PHASE_CDEG) ||
        (phase_1_cdeg > AD9959_VENDOR_MAX_PHASE_CDEG))
    {
        return HAL_ERROR;
    }

    status = AD9959_Vendor_BeginModulationConfig(channel,
                                                  AD9959_VENDOR_AFP_PSK);
    if (status != HAL_OK)
    {
        return status;
    }
    AD9959_Vendor_WriteFTW0(channel, carrier_hz);
    AD9959_Vendor_WriteACR(amplitude);
    AD9959_Vendor_WritePhaseCdeg(phase_0_cdeg);
    phase_1_word = AD9959_Vendor_PhaseToWord(phase_1_cdeg);
    cw1_word = ((uint32_t)phase_1_word & 0x3FFFUL) << 18;
    AD9959_Vendor_WriteCW1(channel, cw1_word);
    return HAL_OK;
}

static HAL_StatusTypeDef AD9959_Vendor_DisableModulationNoUpdate(
    uint8_t channel)
{
    HAL_StatusTypeDef status;

    if (channel >= AD9959_VENDOR_CHANNEL_COUNT)
    {
        return HAL_ERROR;
    }

    status = AD9959_Vendor_SetProfileLevel(channel, 0U);
    if (status != HAL_OK)
    {
        return status;
    }
    AD9959_Vendor_SelectChannelNumber(channel);
    AD9959_Vendor_WriteCFR(channel, AD9959_VENDOR_AFP_DISABLED);
    return HAL_OK;
}

void AD9959_Vendor_InitPins(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    /*
     * Establish safe levels before configuring the pins as outputs.
     * CS is inactive high; all other driven AD9959 signals start low.
     */
    HAL_GPIO_WritePin(GPIOA,
                      AD9959_PS1_Pin | AD9959_PS0_Pin |
                      AD9959_SDIO3_Pin | AD9959_PWRDN_Pin |
                      AD9959_RESET_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB,
                      AD9959_UPDATE_Pin | AD9959_SCLK_Pin |
                      AD9959_PS2_Pin,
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

    gpio_init.Pin = AD9959_PS1_Pin | AD9959_PS0_Pin |
                    AD9959_SDIO3_Pin | AD9959_PWRDN_Pin |
                    AD9959_RESET_Pin;
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    gpio_init.Pin = AD9959_UPDATE_Pin | AD9959_SCLK_Pin |
                    AD9959_PS2_Pin;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    gpio_init.Pin = AD9959_PS3_Pin;
    HAL_GPIO_Init(AD9959_PS3_GPIO_Port, &gpio_init);

    gpio_init.Pin = AD9959_CS_Pin | AD9959_SDIO0_Pin;
    HAL_GPIO_Init(GPIOG, &gpio_init);

    /* SDIO1/SDIO2 are not driven in single-bit serial mode. */
    gpio_init.Pin = AD9959_SDIO2_Pin;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(AD9959_SDIO2_GPIO_Port, &gpio_init);

    gpio_init.Pin = AD9959_SDIO1_Pin;
    HAL_GPIO_Init(AD9959_SDIO1_GPIO_Port, &gpio_init);

    AD9959_Vendor_EnableCycleCounter();
    AD9959_Vendor_Intserve();
    ad9959_vendor_step = 1U;
}

void AD9959_Vendor_Intserve(void)
{
    HAL_GPIO_WritePin(AD9959_PWRDN_GPIO_Port,
                      AD9959_PWRDN_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port,
                      AD9959_SCLK_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port,
                      AD9959_UPDATE_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS0_GPIO_Port, AD9959_PS0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS1_GPIO_Port, AD9959_PS1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS2_GPIO_Port, AD9959_PS2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS3_GPIO_Port, AD9959_PS3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port,
                      AD9959_SDIO0_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SDIO3_GPIO_Port,
                      AD9959_SDIO3_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_RESET_GPIO_Port,
                      AD9959_RESET_Pin,
                      GPIO_PIN_RESET);
}

void AD9959_Vendor_Reset(void)
{
    HAL_GPIO_WritePin(AD9959_RESET_GPIO_Port,
                      AD9959_RESET_Pin,
                      GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(AD9959_RESET_GPIO_Port,
                      AD9959_RESET_Pin,
                      GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(AD9959_RESET_GPIO_Port,
                      AD9959_RESET_Pin,
                      GPIO_PIN_RESET);
    HAL_Delay(1U);
    ad9959_vendor_step = 3U;
}

/* In two-wire mode SDIO3 is SYNC_I/O. It aborts a partial serial
   transaction without changing DDS register contents or accumulators. */
static void AD9959_Vendor_SyncSerial(void)
{
    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SDIO3_GPIO_Port, AD9959_SDIO3_Pin, GPIO_PIN_SET);
    AD9959_Vendor_DelayUs(2U);
    HAL_GPIO_WritePin(AD9959_SDIO3_GPIO_Port, AD9959_SDIO3_Pin, GPIO_PIN_RESET);
    AD9959_Vendor_DelayUs(2U);
}

void AD9959_Vendor_WriteData(uint8_t register_address,
                              uint8_t number_of_registers,
                              const uint8_t *register_data)
{
    uint8_t control_value = register_address;
    uint8_t value_to_write = 0U;
    uint8_t register_index = 0U;
    uint8_t index = 0U;

    if ((register_data == NULL) || (number_of_registers == 0U))
    {
        return;
    }

    AD9959_Vendor_RecordWrite(register_address,
                              number_of_registers,
                              register_data);

    AD9959_Vendor_SyncSerial();
    /* Vendor sequence: SCLK low, CS low, then address MSB first. */
    HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port,
                      AD9959_SCLK_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_RESET);
    for (index = 0U; index < 8U; ++index)
    {
        HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port,
                          AD9959_SCLK_Pin,
                          GPIO_PIN_RESET);
        if ((control_value & 0x80U) == 0x80U)
        {
            HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port,
                              AD9959_SDIO0_Pin,
                              GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port,
                              AD9959_SDIO0_Pin,
                              GPIO_PIN_RESET);
        }
        AD9959_Vendor_DelayUs(AD9959_VENDOR_HALF_PERIOD_US);
        HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port,
                          AD9959_SCLK_Pin,
                          GPIO_PIN_SET);
        AD9959_Vendor_DelayUs(AD9959_VENDOR_HALF_PERIOD_US);
        control_value <<= 1;
    }
    HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port,
                      AD9959_SCLK_Pin,
                      GPIO_PIN_RESET);

    /* Vendor sequence: all data bytes MSB first without changing CS. */
    for (register_index = 0U;
         register_index < number_of_registers;
         ++register_index)
    {
        value_to_write = register_data[register_index];
        for (index = 0U; index < 8U; ++index)
        {
            HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port,
                              AD9959_SCLK_Pin,
                              GPIO_PIN_RESET);
            if ((value_to_write & 0x80U) == 0x80U)
            {
                HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port,
                                  AD9959_SDIO0_Pin,
                                  GPIO_PIN_SET);
            }
            else
            {
                HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port,
                                  AD9959_SDIO0_Pin,
                                  GPIO_PIN_RESET);
            }
            AD9959_Vendor_DelayUs(AD9959_VENDOR_HALF_PERIOD_US);
            HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port,
                              AD9959_SCLK_Pin,
                              GPIO_PIN_SET);
            AD9959_Vendor_DelayUs(AD9959_VENDOR_HALF_PERIOD_US);
            value_to_write <<= 1;
        }
        HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port,
                          AD9959_SCLK_Pin,
                          GPIO_PIN_RESET);
    }
    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_SET);
}

static void AD9959_Vendor_SetSDIO0Mode(uint32_t mode)
{
    GPIO_InitTypeDef io = {0};
    io.Pin = AD9959_SDIO0_Pin;
    io.Mode = mode;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(AD9959_SDIO0_GPIO_Port, &io);
}

uint32_t AD9959_Vendor_ReadRegister(uint8_t address, uint8_t bytes)
{
    if (bytes == 0U || bytes > 4U) return 0U;
    uint8_t ins = 0x80U | (address & 0x1FU);
    uint32_t value = 0U;
    AD9959_Vendor_SyncSerial();
    HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_RESET);
    for (unsigned bit = 0; bit < 8; ++bit) {
        HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port, AD9959_SDIO0_Pin,
                          (ins & 0x80U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        AD9959_Vendor_DelayUs(5U);
        HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_SET);
        AD9959_Vendor_DelayUs(5U);
        ins <<= 1;
    }
    AD9959_Vendor_SetSDIO0Mode(GPIO_MODE_INPUT);
    for (unsigned bit = 0; bit < (unsigned)bytes * 8U; ++bit) {
        HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_RESET);
        AD9959_Vendor_DelayUs(5U);
        value = (value << 1) | (HAL_GPIO_ReadPin(AD9959_SDIO0_GPIO_Port, AD9959_SDIO0_Pin) == GPIO_PIN_SET);
        HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_SET);
        AD9959_Vendor_DelayUs(5U);
    }
    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_SET);
    AD9959_Vendor_DelayUs(5U);
    HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port, AD9959_SDIO0_Pin, GPIO_PIN_RESET);
    AD9959_Vendor_SetSDIO0Mode(GPIO_MODE_OUTPUT_PP);
    return value;
}

void AD9959_Vendor_InitAfterPowerUp(void)
{
    /* Same order as RunModulationDemo: wait, then configure, reset and write. */
    ad9959_vendor_powerup_wait_complete = 0U;
    ad9959_vendor_init_verified = 0U;
    ad9959_vendor_init_attempts = 0U;
    HAL_Delay(500U);
    ad9959_vendor_powerup_wait_complete = 1U;

    /* Allow a slow module supply/clock to recover. Do not equate sending SPI
       bytes with successfully programming the DDS. */
    for (uint8_t attempt = 1U; attempt <= 4U; ++attempt) {
        ad9959_vendor_init_attempts = attempt;
        AD9959_Vendor_Init();
        ad9959_vendor_init_csr = AD9959_Vendor_ReadRegister(0U, 1U);
        ad9959_vendor_init_fr1 = AD9959_Vendor_ReadRegister(1U, 3U);
        if (ad9959_vendor_init_csr == 0xF0U &&
            ad9959_vendor_init_fr1 == 0xCC0000UL) {
            ad9959_vendor_init_verified = 1U;
            return;
        }
        if (attempt < 4U) HAL_Delay(250U);
    }
}

void AD9959_Vendor_Init(void)
{
    static const uint8_t fr1_data[3] =
    {
        0xCCU,
        0x00U,
        0x00U
    };
    static const uint8_t fr2_data[2] = {0x00U, 0x00U};
    static const uint8_t cfr_reset_data[3] = {0x00U, 0x03U, 0x02U};
    uint8_t channel;
    uint8_t index;

    ad9959_vendor_pll_configured = 0U;
    for (index = 0U; index < 3U; ++index)
    {
        ad9959_vendor_fr1_shadow[index] = fr1_data[index];
        ad9959_vendor_last_fr1[index] = fr1_data[index];
    }
    for (channel = 0U; channel < AD9959_VENDOR_CHANNEL_COUNT; ++channel)
    {
        for (index = 0U; index < 3U; ++index)
        {
            ad9959_vendor_cfr_shadow[channel][index] =
                cfr_reset_data[index];
            ad9959_vendor_last_cfr[channel][index] =
                cfr_reset_data[index];
        }
        ad9959_vendor_last_cw1[channel] = 0U;
        ad9959_vendor_last_ftw0[channel] = 0U;
    }
    AD9959_Vendor_InitPins();
    if (ad9959_vendor_powerup_wait_complete != 0U)
    {
        ad9959_vendor_step = 2U;
    }
    AD9959_Vendor_Intserve();

    HAL_GPIO_WritePin(AD9959_PWRDN_GPIO_Port,
                      AD9959_PWRDN_Pin,
                      GPIO_PIN_SET);
    HAL_Delay(5U);
    HAL_GPIO_WritePin(AD9959_PWRDN_GPIO_Port,
                      AD9959_PWRDN_Pin,
                      GPIO_PIN_RESET);
    HAL_Delay(5U);

    AD9959_Vendor_Reset();

    AD9959_Vendor_WriteData(AD9959_VENDOR_FR1_ADDRESS, 3U, fr1_data);
    ad9959_vendor_step = 4U;
    AD9959_Vendor_WriteData(AD9959_VENDOR_FR2_ADDRESS, 2U, fr2_data);
    ad9959_vendor_step = 5U;

    /* Transfer FR1/FR2 to the active registers and start the x19 PLL. */
    AD9959_Vendor_IOUpdate();

    /* Diagnostic lock wait; the flag below confirms software flow only. */
    HAL_Delay(20U);
    ad9959_vendor_pll_configured = 1U;
}

void AD9959_Vendor_SetFrequency(uint8_t channel, uint32_t frequency_hz)
{
    uint8_t channel_data[1] = {channel};
    uint8_t cftw0_data[4] = {0U, 0U, 0U, 0U};
    uint32_t frequency_word;

    frequency_word = (uint32_t)(((uint64_t)frequency_hz *
                                 AD9959_VENDOR_FTW_SCALE) /
                                AD9959_VENDOR_SYSCLK_HZ);
    ad9959_vendor_last_frequency_hz = frequency_hz;
    ad9959_vendor_last_frequency_word = frequency_word;
    cftw0_data[3] = (uint8_t)frequency_word;
    cftw0_data[2] = (uint8_t)(frequency_word >> 8);
    cftw0_data[1] = (uint8_t)(frequency_word >> 16);
    cftw0_data[0] = (uint8_t)(frequency_word >> 24);

    AD9959_Vendor_WriteData(AD9959_VENDOR_CSR_ADDRESS, 1U, channel_data);
    AD9959_Vendor_WriteData(AD9959_VENDOR_CFTW0_ADDRESS, 4U, cftw0_data);
}

void AD9959_Vendor_SetAmplitude(uint8_t channel, uint16_t amplitude)
{
    uint8_t channel_data[1] = {channel};
    uint8_t acr_data[3] = {0U, 0U, 0U};
    uint32_t amplitude_word = (uint32_t)amplitude | 0x1000UL;

    acr_data[1] = (uint8_t)(amplitude_word >> 8);
    acr_data[2] = (uint8_t)amplitude_word;

    AD9959_Vendor_WriteData(AD9959_VENDOR_CSR_ADDRESS, 1U, channel_data);
    AD9959_Vendor_WriteData(AD9959_VENDOR_ACR_ADDRESS, 3U, acr_data);
}

void AD9959_Vendor_SetDacEnabled(uint8_t channel, uint8_t enabled)
{
    if (channel >= AD9959_VENDOR_CHANNEL_COUNT) return;

    /* CFR[6] independently powers down the analog DAC. Do not change
       digital power-down, clear phase accumulator, AFP, or clock bits. */
    if (enabled) ad9959_vendor_cfr_shadow[channel][2] &= (uint8_t)~0x40U;
    else ad9959_vendor_cfr_shadow[channel][2] |= 0x40U;
    for (uint8_t i = 0U; i < 3U; ++i)
        ad9959_vendor_last_cfr[channel][i] = ad9959_vendor_cfr_shadow[channel][i];
    AD9959_Vendor_SelectChannelNumber(channel);
    AD9959_Vendor_WriteData(AD9959_VENDOR_CFR_ADDRESS, 3U,
                           ad9959_vendor_cfr_shadow[channel]);
}

void AD9959_Vendor_SetPhase(uint8_t channel, uint16_t phase_word)
{
    uint8_t channel_data[1] = {channel};
    uint8_t cpow0_data[2] = {0U, 0U};

    cpow0_data[1] = (uint8_t)phase_word;
    cpow0_data[0] = (uint8_t)(phase_word >> 8);

    AD9959_Vendor_WriteData(AD9959_VENDOR_CSR_ADDRESS, 1U, channel_data);
    AD9959_Vendor_WriteData(AD9959_VENDOR_CPOW0_ADDRESS, 2U, cpow0_data);
}

void AD9959_Vendor_IOUpdate(void)
{
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(1U);
    ad9959_vendor_step = 9U;
}

void AD9959_Vendor_IOUpdateFast(void)
{
    /* During FM only: 2 us comfortably exceeds one SYNC_CLK period. */
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_RESET);
    AD9959_Vendor_DelayUs(2U);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_SET);
    AD9959_Vendor_DelayUs(2U);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_RESET);
    AD9959_Vendor_DelayUs(2U);
    ad9959_vendor_step = 9U;
}

void AD9959_Vendor_RunFixedTest(void)
{
    ad9959_vendor_step = 0U;
    ad9959_vendor_write_count = 0U;
    ad9959_vendor_last_address = 0U;
    ad9959_vendor_last_length = 0U;
    ad9959_vendor_last_data[0] = 0U;
    ad9959_vendor_last_data[1] = 0U;
    ad9959_vendor_last_data[2] = 0U;
    ad9959_vendor_last_data[3] = 0U;
    ad9959_vendor_powerup_wait_complete = 0U;

    /* Exact vendor main order: wait for power, then initialize the AD9959. */
    HAL_Delay(500U);
    ad9959_vendor_powerup_wait_complete = 1U;
    AD9959_Vendor_Init();

    AD9959_Vendor_SetFrequency(AD9959_VENDOR_CH0, 10000UL);
    ad9959_vendor_step = 6U;

    AD9959_Vendor_SetAmplitude(AD9959_VENDOR_CH0, 1023U);
    ad9959_vendor_step = 7U;

    AD9959_Vendor_SetPhase(AD9959_VENDOR_CH0, 0U);
    ad9959_vendor_step = 8U;

    AD9959_Vendor_IOUpdate();
    ad9959_vendor_step = 10U;
}

HAL_StatusTypeDef AD9959_Vendor_ConfigASK2(uint8_t channel,
                                           uint32_t carrier_hz,
                                           uint16_t amplitude_0,
                                           uint16_t amplitude_1,
                                           uint16_t phase_cdeg)
{
    HAL_StatusTypeDef status;

    status = AD9959_Vendor_ConfigASK2NoUpdate(channel,
                                              carrier_hz,
                                              amplitude_0,
                                              amplitude_1,
                                              phase_cdeg);
    if (status == HAL_OK)
    {
        AD9959_Vendor_IOUpdate();
    }
    return status;
}

HAL_StatusTypeDef AD9959_Vendor_ConfigFSK2(uint8_t channel,
                                           uint32_t frequency_0_hz,
                                           uint32_t frequency_1_hz,
                                           uint16_t amplitude,
                                           uint16_t phase_cdeg)
{
    HAL_StatusTypeDef status;

    status = AD9959_Vendor_ConfigFSK2NoUpdate(channel,
                                              frequency_0_hz,
                                              frequency_1_hz,
                                              amplitude,
                                              phase_cdeg);
    if (status == HAL_OK)
    {
        AD9959_Vendor_IOUpdate();
    }
    return status;
}

HAL_StatusTypeDef AD9959_Vendor_ConfigPSK2Buffered(uint8_t channel,
                                                  uint32_t carrier_hz,
                                                  uint16_t amplitude,
                                                  uint16_t phase_0_cdeg,
                                                  uint16_t phase_1_cdeg)
{
    return AD9959_Vendor_ConfigPSK2NoUpdate(channel, carrier_hz, amplitude,
                                            phase_0_cdeg, phase_1_cdeg);
}

HAL_StatusTypeDef AD9959_Vendor_ConfigPSK2(uint8_t channel,
                                           uint32_t carrier_hz,
                                           uint16_t amplitude,
                                           uint16_t phase_0_cdeg,
                                           uint16_t phase_1_cdeg)
{
    HAL_StatusTypeDef status;

    status = AD9959_Vendor_ConfigPSK2NoUpdate(channel,
                                              carrier_hz,
                                              amplitude,
                                              phase_0_cdeg,
                                              phase_1_cdeg);
    if (status == HAL_OK)
    {
        AD9959_Vendor_IOUpdate();
    }
    return status;
}

HAL_StatusTypeDef AD9959_Vendor_SetProfileLevel(uint8_t channel,
                                                 uint8_t level)
{
    if ((channel >= AD9959_VENDOR_CHANNEL_COUNT) || (level > 1U))
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(ad9959_vendor_profile_ports[channel],
                      ad9959_vendor_profile_pins[channel],
                      (level == 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    ad9959_vendor_modulation_profile_level = level;
    return HAL_OK;
}

HAL_StatusTypeDef AD9959_Vendor_DisableModulation(uint8_t channel)
{
    HAL_StatusTypeDef status =
        AD9959_Vendor_DisableModulationNoUpdate(channel);

    if (status == HAL_OK)
    {
        AD9959_Vendor_IOUpdate();
    }
    return status;
}

void AD9959_Vendor_RunModulationDemo(void)
{
    HAL_StatusTypeDef status;
    uint8_t channel;

    ad9959_vendor_modulation_test_running = 0U;
    ad9959_vendor_modulation_profile_level = 0U;
    ad9959_vendor_modulation_toggle_count = 0U;
    ad9959_vendor_step = 0U;
    ad9959_vendor_write_count = 0U;
    ad9959_vendor_last_address = 0U;
    ad9959_vendor_last_length = 0U;
    ad9959_vendor_last_data[0] = 0U;
    ad9959_vendor_last_data[1] = 0U;
    ad9959_vendor_last_data[2] = 0U;
    ad9959_vendor_last_data[3] = 0U;
    ad9959_vendor_powerup_wait_complete = 0U;

    /* Preserve the verified power-up wait and one-time initialization flow. */
    HAL_Delay(500U);
    ad9959_vendor_powerup_wait_complete = 1U;
    AD9959_Vendor_Init();

    for (channel = 0U; channel < AD9959_VENDOR_CHANNEL_COUNT; ++channel)
    {
        status = AD9959_Vendor_SetProfileLevel(channel, 0U);
        if (status != HAL_OK)
        {
            return;
        }
    }

    status = AD9959_Vendor_ConfigASK2NoUpdate(0U,
                                              10000000UL,
                                              0U,
                                              1023U,
                                              0U);
    if (status != HAL_OK)
    {
        return;
    }

    status = AD9959_Vendor_ConfigFSK2NoUpdate(1U,
                                              10000000UL,
                                              15000000UL,
                                              1023U,
                                              0U);
    if (status != HAL_OK)
    {
        return;
    }

    status = AD9959_Vendor_ConfigPSK2NoUpdate(2U,
                                              10000000UL,
                                              1023U,
                                              0U,
                                              18000U);
    if (status != HAL_OK)
    {
        return;
    }

    status = AD9959_Vendor_DisableModulationNoUpdate(3U);
    if (status != HAL_OK)
    {
        return;
    }
    /*
     * CH3 is an unmodulated 10 MHz, 0 degree reference for observing
     * the CH2 0/180 degree PSK transition on a second scope channel.
     */
    AD9959_Vendor_SetFrequency(AD9959_VENDOR_CH3, 10000000UL);
    AD9959_Vendor_SetAmplitude(AD9959_VENDOR_CH3, 1023U);
    AD9959_Vendor_SetPhase(AD9959_VENDOR_CH3, 0U);

    /* Activate all four completed channel configurations at the same time. */
    AD9959_Vendor_IOUpdate();
    ad9959_vendor_step = 10U;
    ad9959_vendor_modulation_last_tick = HAL_GetTick();
    ad9959_vendor_modulation_test_running = 1U;
}

void AD9959_Vendor_ModulationDemoTask(void)
{
    uint32_t current_tick;
    uint8_t next_level;

    if (ad9959_vendor_modulation_test_running == 0U)
    {
        return;
    }

    current_tick = HAL_GetTick();
    if ((uint32_t)(current_tick - ad9959_vendor_modulation_last_tick) <
        AD9959_VENDOR_DEMO_TOGGLE_MS)
    {
        return;
    }

    ad9959_vendor_modulation_last_tick = current_tick;
    next_level =
        (uint8_t)(ad9959_vendor_modulation_profile_level ^ 1U);
    (void)AD9959_Vendor_SetProfileLevel(0U, next_level);
    (void)AD9959_Vendor_SetProfileLevel(1U, next_level);
    (void)AD9959_Vendor_SetProfileLevel(2U, next_level);
    ++ad9959_vendor_modulation_toggle_count;
}
