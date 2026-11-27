#include "app_ad9959.h"
#include "ad9959_vendor.h"
#include "tjc.h"

#define APP_AD9959_DEFAULT_FREQ_HZ     10000UL
#define APP_AD9959_DEFAULT_AMPLITUDE   1023U
#define APP_AD9959_DEFAULT_PHASE_CDEG  0U
#define APP_AD9959_MAX_FREQ_HZ         190000000UL
#define APP_AD9959_MAX_AMPLITUDE       1023U
#define APP_AD9959_MAX_PHASE_CDEG      35999U

typedef struct
{
    uint32_t frequency_hz;
    uint16_t amplitude_setpoint;
    uint16_t phase_cdeg;
    uint8_t channel;
    uint8_t running;
} APP_AD9959_State_t;

typedef enum
{
    APP_AD9959_STATUS_SET = 0U,
    APP_AD9959_STATUS_RUNNING,
    APP_AD9959_STATUS_STOPPED,
    APP_AD9959_STATUS_COUNT
} APP_AD9959_Status_t;

static APP_AD9959_State_t app_state;

static const char *const app_ad9959_channel_status[4][APP_AD9959_STATUS_COUNT] =
{
    {"CH0 SET", "CH0 RUNNING", "CH0 STOPPED"},
    {"CH1 SET", "CH1 RUNNING", "CH1 STOPPED"},
    {"CH2 SET", "CH2 RUNNING", "CH2 STOPPED"},
    {"CH3 SET", "CH3 RUNNING", "CH3 STOPPED"}
};

volatile uint32_t app_ad9959_apply_count = 0U;
volatile uint32_t app_ad9959_run_count = 0U;
volatile uint32_t app_ad9959_stop_count = 0U;
volatile uint32_t app_ad9959_last_frequency = APP_AD9959_DEFAULT_FREQ_HZ;
volatile uint16_t app_ad9959_last_amplitude = APP_AD9959_DEFAULT_AMPLITUDE;
volatile uint16_t app_ad9959_last_phase_cdeg = APP_AD9959_DEFAULT_PHASE_CDEG;
volatile uint16_t app_ad9959_last_phase_word = 0U;
volatile uint8_t app_ad9959_last_channel = 0U;
volatile uint8_t app_ad9959_running = 0U;

static void APP_TJC_InitializeScreen(const char *initial_status);
static void APP_TJC_ShowStatus(const char *status);
static const char *APP_AD9959_GetChannelStatus(uint8_t channel,
                                               APP_AD9959_Status_t status);
static uint8_t APP_AD9959_GetChannelMask(uint8_t channel);
static uint8_t APP_AD9959_ParamsAreValid(const TJC_AD9959_Params_t *params);
static HAL_StatusTypeDef APP_AD9959_WriteSelectedChannel(
    uint16_t actual_amplitude);
static void APP_AD9959_HandleParams(const TJC_AD9959_Params_t *params);
static void APP_AD9959_HandleRun(void);
static void APP_AD9959_HandleStop(void);

static void APP_TJC_InitializeScreen(const char *initial_status)
{
    TJC_SetText("t5", initial_status);

    /* Initialize numeric controls once. Later events update only t5 so MCU
       traffic cannot overwrite values while the user is editing them. */
    TJC_SetValue("n0", 0);
    TJC_SetValue("n1", (int32_t)APP_AD9959_DEFAULT_FREQ_HZ);
    TJC_SetValue("n2", (int32_t)APP_AD9959_DEFAULT_AMPLITUDE);
    TJC_SetValue("n3", (int32_t)APP_AD9959_DEFAULT_PHASE_CDEG);
}

static void APP_TJC_ShowStatus(const char *status)
{
    if (status != NULL)
    {
        TJC_SetText("t5", status);
    }
}

static const char *APP_AD9959_GetChannelStatus(uint8_t channel,
                                               APP_AD9959_Status_t status)
{
    if ((channel > 3U) || (status >= APP_AD9959_STATUS_COUNT))
    {
        return "CHANNEL ERROR";
    }
    return app_ad9959_channel_status[channel][status];
}

static uint8_t APP_AD9959_GetChannelMask(uint8_t channel)
{
    switch (channel)
    {
        case 0U:
            return AD9959_VENDOR_CH0;

        case 1U:
            return AD9959_VENDOR_CH1;

        case 2U:
            return AD9959_VENDOR_CH2;

        case 3U:
            return AD9959_VENDOR_CH3;

        default:
            return 0U;
    }
}

static uint8_t APP_AD9959_ParamsAreValid(const TJC_AD9959_Params_t *params)
{
    if (params == NULL)
    {
        return 0U;
    }

    if ((params->channel > 3U) ||
        (params->frequency_hz < 1U) ||
        (params->frequency_hz > APP_AD9959_MAX_FREQ_HZ) ||
        (params->amplitude > APP_AD9959_MAX_AMPLITUDE) ||
        (params->phase_cdeg > APP_AD9959_MAX_PHASE_CDEG))
    {
        return 0U;
    }
    return 1U;
}

static HAL_StatusTypeDef APP_AD9959_WriteSelectedChannel(
    uint16_t actual_amplitude)
{
    uint8_t channel_mask = APP_AD9959_GetChannelMask(app_state.channel);
    uint16_t phase_word;

    if ((channel_mask == 0U) ||
        (app_state.frequency_hz < 1U) ||
        (app_state.frequency_hz > APP_AD9959_MAX_FREQ_HZ) ||
        (actual_amplitude > APP_AD9959_MAX_AMPLITUDE) ||
        (app_state.phase_cdeg > APP_AD9959_MAX_PHASE_CDEG))
    {
        return HAL_ERROR;
    }

    phase_word = (uint16_t)(((uint64_t)app_state.phase_cdeg * 16384ULL) /
                            36000ULL);
    app_ad9959_last_phase_word = phase_word;

    AD9959_Vendor_SetFrequency(channel_mask,
                               app_state.frequency_hz);
    AD9959_Vendor_SetAmplitude(channel_mask,
                               actual_amplitude);
    AD9959_Vendor_SetPhase(channel_mask,
                           phase_word);
    AD9959_Vendor_IOUpdate();
    return HAL_OK;
}

static void APP_AD9959_HandleParams(const TJC_AD9959_Params_t *params)
{
    uint8_t old_channel;
    uint8_t old_channel_mask;
    uint16_t output_amplitude;
    HAL_StatusTypeDef status;

    ++app_ad9959_apply_count;

    if (params == NULL)
    {
        APP_TJC_ShowStatus("PARAM ERROR");
        return;
    }

    if (params->channel > 3U)
    {
        APP_TJC_ShowStatus("CHANNEL ERROR");
        return;
    }

    if (APP_AD9959_ParamsAreValid(params) == 0U)
    {
        APP_TJC_ShowStatus("PARAM ERROR");
        return;
    }

    old_channel = app_state.channel;
    if (params->channel != (uint32_t)old_channel)
    {
        old_channel_mask = APP_AD9959_GetChannelMask(old_channel);
        if (old_channel_mask != 0U)
        {
            AD9959_Vendor_SetAmplitude(old_channel_mask, 0U);
            AD9959_Vendor_IOUpdate();
        }
        app_state.channel = (uint8_t)params->channel;
    }

    app_state.frequency_hz = params->frequency_hz;
    app_state.amplitude_setpoint = (uint16_t)params->amplitude;
    app_state.phase_cdeg = (uint16_t)params->phase_cdeg;
    app_ad9959_last_channel = app_state.channel;
    app_ad9959_last_frequency = app_state.frequency_hz;
    app_ad9959_last_amplitude = app_state.amplitude_setpoint;
    app_ad9959_last_phase_cdeg = app_state.phase_cdeg;

    output_amplitude = (app_state.running != 0U) ?
                       app_state.amplitude_setpoint : 0U;
    status = APP_AD9959_WriteSelectedChannel(output_amplitude);
    if (status != HAL_OK)
    {
        APP_TJC_ShowStatus("DDS ERROR");
        return;
    }

    app_ad9959_running = app_state.running;
    if (app_state.running != 0U)
    {
        APP_TJC_ShowStatus(
            APP_AD9959_GetChannelStatus(app_state.channel,
                                        APP_AD9959_STATUS_RUNNING));
    }
    else
    {
        APP_TJC_ShowStatus(
            APP_AD9959_GetChannelStatus(app_state.channel,
                                        APP_AD9959_STATUS_SET));
    }
}

static void APP_AD9959_HandleRun(void)
{
    HAL_StatusTypeDef status;

    ++app_ad9959_run_count;
    app_ad9959_last_frequency = app_state.frequency_hz;
    app_ad9959_last_amplitude = app_state.amplitude_setpoint;
    app_ad9959_last_phase_cdeg = app_state.phase_cdeg;
    app_ad9959_last_channel = app_state.channel;
    status = APP_AD9959_WriteSelectedChannel(
        app_state.amplitude_setpoint);
    if (status == HAL_OK)
    {
        app_state.running = 1U;
        app_ad9959_running = 1U;
        APP_TJC_ShowStatus(
            APP_AD9959_GetChannelStatus(app_state.channel,
                                        APP_AD9959_STATUS_RUNNING));
    }
    else
    {
        app_state.running = 0U;
        app_ad9959_running = 0U;
        APP_TJC_ShowStatus("DDS ERROR");
    }
}

static void APP_AD9959_HandleStop(void)
{
    uint8_t channel_mask;

    ++app_ad9959_stop_count;
    channel_mask = APP_AD9959_GetChannelMask(app_state.channel);
    if (channel_mask == 0U)
    {
        APP_TJC_ShowStatus("CHANNEL ERROR");
        return;
    }

    AD9959_Vendor_SetAmplitude(channel_mask, 0U);
    AD9959_Vendor_IOUpdate();
    app_state.running = 0U;
    app_ad9959_last_channel = app_state.channel;
    app_ad9959_running = 0U;
    /* Preserve amplitude_setpoint so a later RUN restores it. */
    APP_TJC_ShowStatus(
        APP_AD9959_GetChannelStatus(app_state.channel,
                                    APP_AD9959_STATUS_STOPPED));
}

HAL_StatusTypeDef APP_AD9959_Init(void)
{
    HAL_StatusTypeDef status;

    app_state.frequency_hz = APP_AD9959_DEFAULT_FREQ_HZ;
    app_state.amplitude_setpoint = APP_AD9959_DEFAULT_AMPLITUDE;
    app_state.phase_cdeg = APP_AD9959_DEFAULT_PHASE_CDEG;
    app_state.channel = 0U;
    app_state.running = 0U;

    app_ad9959_apply_count = 0U;
    app_ad9959_run_count = 0U;
    app_ad9959_stop_count = 0U;
    app_ad9959_last_frequency = app_state.frequency_hz;
    app_ad9959_last_amplitude = app_state.amplitude_setpoint;
    app_ad9959_last_phase_cdeg = app_state.phase_cdeg;
    app_ad9959_last_phase_word = 0U;
    app_ad9959_last_channel = app_state.channel;
    app_ad9959_running = 0U;

    HAL_Delay(500U);
    AD9959_Vendor_Init();
    status = APP_AD9959_WriteSelectedChannel(0U);
    if (status == HAL_OK)
    {
        APP_TJC_InitializeScreen("READY");
    }
    else
    {
        APP_TJC_InitializeScreen("DDS ERROR");
    }
    return status;
}

void APP_AD9959_Process(void)
{
    TJC_AD9959_Params_t params;
    TJC_Command_t command;

    /* APPLY parameters are always consumed before a pending button event. */
    if (TJC_GetAD9959Params(&params) != 0U)
    {
        APP_AD9959_HandleParams(&params);
    }

    command = TJC_GetCommand();
    switch (command)
    {
        case TJC_CMD_RUN:
            APP_AD9959_HandleRun();
            break;

        case TJC_CMD_STOP:
            APP_AD9959_HandleStop();
            break;

        default:
            break;
    }
}
