#include "ad9959.h"
#include "main.h"

#define AD9959_SPI_TIMEOUT_MS          100U
#define AD9959_MAX_REGISTER_DATA_LEN   4U
#define AD9959_CHANNEL_COUNT           4U
#define AD9959_ACR_MULTIPLIER_ENABLE   0x00001000UL
#define AD9959_PHASE_WORD_MAX          0x3FFFU
#define AD9959_PHASE_CDEG_MAX          35999U
#define AD9959_DEBUG_RESET_START       1U
#define AD9959_DEBUG_RESET_DONE        2U
#define AD9959_DEBUG_WRITE_FR1         3U
#define AD9959_DEBUG_FR1_UPDATE        4U
#define AD9959_DEBUG_SELECT_CHANNEL    5U
#define AD9959_DEBUG_WRITE_FREQUENCY   6U
#define AD9959_DEBUG_WRITE_PHASE       7U
#define AD9959_DEBUG_WRITE_AMPLITUDE   8U
#define AD9959_DEBUG_FINAL_UPDATE      9U
#define AD9959_DEBUG_ALL_DONE          10U

static SPI_HandleTypeDef *ad9959_spi = NULL;
static uint8_t ad9959_debug_error_latched = 0U;

volatile HAL_StatusTypeDef ad9959_debug_status = HAL_ERROR;
volatile uint32_t ad9959_debug_step = 0U;
volatile uint32_t ad9959_spi_error = HAL_SPI_ERROR_NONE;

static HAL_StatusTypeDef AD9959_WriteRegister(uint8_t register_address,
                                               const uint8_t *data,
                                               uint16_t data_length);
static HAL_StatusTypeDef AD9959_WriteChannelSelect(uint8_t csr_value);
static HAL_StatusTypeDef AD9959_WriteFrequencyNoUpdate(uint32_t frequency_hz);
static HAL_StatusTypeDef AD9959_WriteAmplitudeNoUpdate(uint16_t amplitude);
static HAL_StatusTypeDef AD9959_WritePhaseNoUpdate(uint16_t phase_word);
static HAL_StatusTypeDef AD9959_PhaseCentiDegreesToWord(uint16_t phase_cdeg,
                                                        uint16_t *phase_word);
static void AD9959_BeginDebugSequence(void);
static void AD9959_SetDebugStep(uint32_t step);
static HAL_StatusTypeDef AD9959_RecordStatus(HAL_StatusTypeDef status);

static void AD9959_BeginDebugSequence(void)
{
    ad9959_debug_error_latched = 0U;
    ad9959_debug_status = HAL_BUSY;
    ad9959_debug_step = 0U;
    ad9959_spi_error = HAL_SPI_ERROR_NONE;
}

static void AD9959_SetDebugStep(uint32_t step)
{
    if (ad9959_debug_error_latched == 0U)
    {
        ad9959_debug_step = step;
    }
}

static HAL_StatusTypeDef AD9959_RecordStatus(HAL_StatusTypeDef status)
{
    if (ad9959_debug_error_latched == 0U)
    {
        ad9959_debug_status = status;
        if (status != HAL_OK)
        {
            if (ad9959_spi != NULL)
            {
                ad9959_spi_error = HAL_SPI_GetError(ad9959_spi);
            }
            ad9959_debug_error_latched = 1U;
        }
    }
    return status;
}

void AD9959_SetSafeState(void)
{
    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_RESET_GPIO_Port, AD9959_RESET_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PWRDN_GPIO_Port, AD9959_PWRDN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port, AD9959_SDIO0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SDIO3_GPIO_Port, AD9959_SDIO3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS0_GPIO_Port, AD9959_PS0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS1_GPIO_Port, AD9959_PS1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS2_GPIO_Port, AD9959_PS2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS3_GPIO_Port, AD9959_PS3_Pin, GPIO_PIN_RESET);
}

static HAL_StatusTypeDef AD9959_WriteRegister(uint8_t register_address,
                                               const uint8_t *data,
                                               uint16_t data_length)
{
    uint8_t tx_buffer[AD9959_MAX_REGISTER_DATA_LEN + 1U];
    uint16_t index;
    HAL_StatusTypeDef status;

    if ((ad9959_spi == NULL) || (data == NULL) ||
        (register_address > 0x1FU) || (data_length == 0U) ||
        (data_length > AD9959_MAX_REGISTER_DATA_LEN))
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }

    /* bit7=0 selects a write; the low five bits contain the register address. */
    tx_buffer[0] = register_address & 0x1FU;
    for (index = 0U; index < data_length; ++index)
    {
        tx_buffer[index + 1U] = data[index];
    }

    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(ad9959_spi,
                              tx_buffer,
                              (uint16_t)(data_length + 1U),
                              AD9959_SPI_TIMEOUT_MS);
    /* CS is restored even when HAL_SPI_Transmit reports an error or timeout. */
    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_SET);

    return AD9959_RecordStatus(status);
}

static HAL_StatusTypeDef AD9959_WriteChannelSelect(uint8_t csr_value)
{
    return AD9959_WriteRegister(AD9959_REG_CSR, &csr_value, 1U);
}

static HAL_StatusTypeDef AD9959_WriteFrequencyNoUpdate(uint32_t frequency_hz)
{
    uint64_t numerator;
    uint32_t ftw;
    uint8_t data[4];

    if (frequency_hz > AD9959_MAX_OUTPUT_HZ)
    {
        return HAL_ERROR;
    }

    /* FTW = round(fout * 2^32 / SYSCLK); 64-bit multiplication avoids overflow. */
    numerator = ((uint64_t)frequency_hz << 32) +
                (AD9959_SYSCLK_HZ / 2ULL);
    ftw = (uint32_t)(numerator / AD9959_SYSCLK_HZ);

    data[0] = (uint8_t)(ftw >> 24);
    data[1] = (uint8_t)(ftw >> 16);
    data[2] = (uint8_t)(ftw >> 8);
    data[3] = (uint8_t)ftw;
    return AD9959_WriteRegister(AD9959_REG_CFTW0, data, 4U);
}

static HAL_StatusTypeDef AD9959_WriteAmplitudeNoUpdate(uint16_t amplitude)
{
    uint32_t acr;
    uint8_t data[3];

    if (amplitude > 1023U)
    {
        return HAL_ERROR;
    }

    /* ACR[12] enables the multiplier; ACR[9:0] is the 10-bit scale factor. */
    acr = AD9959_ACR_MULTIPLIER_ENABLE | (uint32_t)amplitude;
    data[0] = (uint8_t)(acr >> 16);
    data[1] = (uint8_t)(acr >> 8);
    data[2] = (uint8_t)acr;
    return AD9959_WriteRegister(AD9959_REG_ACR, data, 3U);
}

static HAL_StatusTypeDef AD9959_WritePhaseNoUpdate(uint16_t phase_word)
{
    uint16_t pow;
    uint8_t data[2];

    if (phase_word > AD9959_PHASE_WORD_MAX)
    {
        return HAL_ERROR;
    }

    /* CPOW0 uses only 14 bits and is transferred MSB first. */
    pow = phase_word & AD9959_PHASE_WORD_MAX;
    data[0] = (uint8_t)(pow >> 8);
    data[1] = (uint8_t)pow;
    return AD9959_WriteRegister(AD9959_REG_CPOW0, data, 2U);
}

static HAL_StatusTypeDef AD9959_PhaseCentiDegreesToWord(uint16_t phase_cdeg,
                                                        uint16_t *phase_word)
{
    uint64_t scaled_phase;

    if ((phase_word == NULL) || (phase_cdeg > AD9959_PHASE_CDEG_MAX))
    {
        return HAL_ERROR;
    }

    /* phase_cdeg is 0.01 degree. Integer scaling avoids float and libm. */
    scaled_phase = ((uint64_t)phase_cdeg * 16384ULL) / 36000ULL;
    *phase_word = (uint16_t)(scaled_phase & AD9959_PHASE_WORD_MAX);
    return HAL_OK;
}

HAL_StatusTypeDef AD9959_Init(SPI_HandleTypeDef *hspi)
{
    static const uint8_t fr1_data[3] = {0xD0U, 0x00U, 0x00U};
    HAL_StatusTypeDef status;

    AD9959_BeginDebugSequence();
    ad9959_spi = NULL;
    AD9959_SetDebugStep(AD9959_DEBUG_RESET_START);
    if (hspi == NULL)
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }
    ad9959_spi = hspi;

    AD9959_SetSafeState();
    status = AD9959_Reset();
    if (status != HAL_OK)
    {
        return status;
    }
    AD9959_SetDebugStep(AD9959_DEBUG_RESET_DONE);

    /* FR1: VCO gain=1, PLL divider=20, charge pump remains at default 75 uA. */
    AD9959_SetDebugStep(AD9959_DEBUG_WRITE_FR1);
    status = AD9959_WriteRegister(AD9959_REG_FR1, fr1_data, 3U);
    if (status != HAL_OK)
    {
        return status;
    }

    AD9959_SetDebugStep(AD9959_DEBUG_FR1_UPDATE);
    status = AD9959_IOUpdate();
    if (status != HAL_OK)
    {
        return status;
    }
    HAL_Delay(10U);

    return AD9959_RecordStatus(HAL_OK);
}

HAL_StatusTypeDef AD9959_Reset(void)
{
    if (ad9959_spi == NULL)
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }

    HAL_GPIO_WritePin(AD9959_CS_GPIO_Port, AD9959_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PWRDN_GPIO_Port, AD9959_PWRDN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SCLK_GPIO_Port, AD9959_SCLK_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SDIO0_GPIO_Port, AD9959_SDIO0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_SDIO3_GPIO_Port, AD9959_SDIO3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS0_GPIO_Port, AD9959_PS0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS1_GPIO_Port, AD9959_PS1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS2_GPIO_Port, AD9959_PS2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AD9959_PS3_GPIO_Port, AD9959_PS3_Pin, GPIO_PIN_RESET);

    /* MASTER_RESET is active high and must return low after the pulse. */
    HAL_GPIO_WritePin(AD9959_RESET_GPIO_Port, AD9959_RESET_Pin, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(AD9959_RESET_GPIO_Port, AD9959_RESET_Pin, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(AD9959_RESET_GPIO_Port, AD9959_RESET_Pin, GPIO_PIN_RESET);
    HAL_Delay(1U);
    return AD9959_RecordStatus(HAL_OK);
}

HAL_StatusTypeDef AD9959_SelectChannel(uint8_t channel)
{
    uint8_t csr_value;

    if ((ad9959_spi == NULL) || (channel >= AD9959_CHANNEL_COUNT))
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }

    /* Low CSR bits stay zero: single-bit 2-wire serial mode, MSB first. */
    csr_value = (uint8_t)(0x10U << channel);
    return AD9959_WriteChannelSelect(csr_value);
}

HAL_StatusTypeDef AD9959_SetFrequency(uint8_t channel, uint32_t frequency_hz)
{
    HAL_StatusTypeDef status;

    if ((channel >= AD9959_CHANNEL_COUNT) ||
        (frequency_hz > AD9959_MAX_OUTPUT_HZ))
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }
    status = AD9959_SelectChannel(channel);
    if (status != HAL_OK)
    {
        return status;
    }
    status = AD9959_WriteFrequencyNoUpdate(frequency_hz);
    if (status == HAL_OK)
    {
        status = AD9959_IOUpdate();
    }
    return status;
}

HAL_StatusTypeDef AD9959_SetAmplitude(uint8_t channel, uint16_t amplitude)
{
    HAL_StatusTypeDef status;

    if ((channel >= AD9959_CHANNEL_COUNT) || (amplitude > 1023U))
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }
    status = AD9959_SelectChannel(channel);
    if (status != HAL_OK)
    {
        return status;
    }
    status = AD9959_WriteAmplitudeNoUpdate(amplitude);
    if (status == HAL_OK)
    {
        status = AD9959_IOUpdate();
    }
    return status;
}

HAL_StatusTypeDef AD9959_SetPhaseRaw(uint8_t channel, uint16_t phase_word)
{
    HAL_StatusTypeDef status;

    if ((channel >= AD9959_CHANNEL_COUNT) ||
        (phase_word > AD9959_PHASE_WORD_MAX))
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }
    status = AD9959_SelectChannel(channel);
    if (status != HAL_OK)
    {
        return status;
    }
    status = AD9959_WritePhaseNoUpdate(phase_word);
    if (status == HAL_OK)
    {
        status = AD9959_IOUpdate();
    }
    return status;
}

HAL_StatusTypeDef AD9959_SetPhaseCentiDegrees(uint8_t channel,
                                              uint16_t phase_cdeg)
{
    uint16_t phase_word;
    HAL_StatusTypeDef status;

    if (channel >= AD9959_CHANNEL_COUNT)
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }
    status = AD9959_PhaseCentiDegreesToWord(phase_cdeg, &phase_word);
    if (status != HAL_OK)
    {
        return AD9959_RecordStatus(status);
    }
    status = AD9959_SelectChannel(channel);
    if (status != HAL_OK)
    {
        return status;
    }
    status = AD9959_WritePhaseNoUpdate(phase_word);
    if (status == HAL_OK)
    {
        status = AD9959_IOUpdate();
    }
    return status;
}

HAL_StatusTypeDef AD9959_SetChannel(uint8_t channel,
                                    uint32_t frequency_hz,
                                    uint16_t amplitude,
                                    uint16_t phase_cdeg)
{
    uint16_t phase_word;
    HAL_StatusTypeDef status;

    if ((channel >= AD9959_CHANNEL_COUNT) ||
        (frequency_hz > AD9959_MAX_OUTPUT_HZ) || (amplitude > 1023U))
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }
    status = AD9959_PhaseCentiDegreesToWord(phase_cdeg, &phase_word);
    if (status != HAL_OK)
    {
        return AD9959_RecordStatus(status);
    }

    AD9959_SetDebugStep(AD9959_DEBUG_SELECT_CHANNEL);
    status = AD9959_SelectChannel(channel);
    if (status != HAL_OK)
    {
        return status;
    }

    AD9959_SetDebugStep(AD9959_DEBUG_WRITE_FREQUENCY);
    status = AD9959_WriteFrequencyNoUpdate(frequency_hz);
    if (status != HAL_OK)
    {
        return status;
    }

    AD9959_SetDebugStep(AD9959_DEBUG_WRITE_PHASE);
    status = AD9959_WritePhaseNoUpdate(phase_word);
    if (status != HAL_OK)
    {
        return status;
    }

    AD9959_SetDebugStep(AD9959_DEBUG_WRITE_AMPLITUDE);
    status = AD9959_WriteAmplitudeNoUpdate(amplitude);
    if (status != HAL_OK)
    {
        return status;
    }

    /* Latch frequency, phase and amplitude together with exactly one update. */
    AD9959_SetDebugStep(AD9959_DEBUG_FINAL_UPDATE);
    status = AD9959_IOUpdate();
    if (status != HAL_OK)
    {
        return status;
    }

    AD9959_SetDebugStep(AD9959_DEBUG_ALL_DONE);
    return AD9959_RecordStatus(HAL_OK);
}

HAL_StatusTypeDef AD9959_IOUpdate(void)
{
    if (ad9959_spi == NULL)
    {
        return AD9959_RecordStatus(HAL_ERROR);
    }

    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(AD9959_UPDATE_GPIO_Port, AD9959_UPDATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(1U);
    return AD9959_RecordStatus(HAL_OK);
}
