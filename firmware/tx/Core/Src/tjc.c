#include "tjc.h"
#include <stdio.h>
#include <string.h>

#define TJC_TX_TIMEOUT_MS       100U
#define TJC_BUTTON_FRAME_LEN    7U
#define TJC_PARAM_FRAME_LEN     21U
#define TJC_RX_BUFFER_LEN       TJC_PARAM_FRAME_LEN
#define TJC_BATCH_REPLY_LEN     4U
#define TJC_RX_HEAD             0x55U
#define TJC_RX_TAIL             0xFFU
#define TJC_BATCH_READY_HEAD    0xFEU
#define TJC_BATCH_DONE_HEAD     0xFDU
#define TJC_TEXT_COMMAND_SIZE   256U
#define TJC_FILL_COMMAND_SIZE   64U

/* Official custom command frame:
 *   55 01 <button_id> 01 FF FF FF
 * byte0: frame head 0x55
 * byte1: command type, here 0x01 means button command
 * byte2: button id: 01 RUN, 02 STOP, 03 DC, 04 AC,
 *                  05 UNUSED, 06 DIAG, 07 AC_HIGH
 * byte3: event/state, here 0x01 means valid/released
 * byte4~6: 0xFF 0xFF 0xFF
 */
#define TJC_RX_TYPE_BUTTON      0x01U
#define TJC_RX_TYPE_PARAM       0x02U
#define TJC_RX_EVENT_VALID      0x01U

static UART_HandleTypeDef *tjc_uart = NULL;
static uint8_t tjc_rx_byte;
static uint8_t tjc_rx_frame[TJC_RX_BUFFER_LEN];
static uint8_t tjc_rx_index = 0U;
static uint8_t tjc_rx_target_length = 0U;

static volatile uint8_t tjc_run_flag = 0U;
static volatile TJC_Command_t tjc_last_cmd = TJC_CMD_NONE;
static volatile TJC_AD9959_Params_t tjc_ad9959_params;
static volatile uint8_t tjc_ad9959_params_pending = 0U;
static volatile uint8_t tjc_batch_active = 0U;
static volatile uint8_t tjc_batch_ready_received = 0U;
static volatile uint8_t tjc_batch_done_received = 0U;
static volatile uint32_t tjc_batch_error_count = 0U;

static void TJC_StartRxFrame(uint8_t byte);
static void TJC_ResetRxParser(void);
static void TJC_ConsumeRxByte(uint8_t byte);
static uint32_t TJC_ReadU32LE(const uint8_t *data);
static HAL_StatusTypeDef TJC_WaitForFlag(volatile uint8_t *flag,
                                        uint32_t start_ms,
                                        uint32_t timeout_ms);
static uint32_t TJC_GetRemainingTime(uint32_t start_ms, uint32_t timeout_ms);
static void TJC_SetBatchActive(void);
static void TJC_ClearBatchState(uint8_t reset_rx_parser);

static TJC_Command_t TJC_ParseButtonFrame(const uint8_t *frame)
{
    uint8_t type;
    uint8_t button_id;
    uint8_t event;

    if (frame == NULL)
    {
        return TJC_CMD_NONE;
    }

    if ((frame[0] != TJC_RX_HEAD) ||
        (frame[4] != TJC_RX_TAIL) ||
        (frame[5] != TJC_RX_TAIL) ||
        (frame[6] != TJC_RX_TAIL))
    {
        return TJC_CMD_NONE;
    }

    type = frame[1];
    button_id = frame[2];
    event = frame[3];

    if ((type != TJC_RX_TYPE_BUTTON) ||
        (event != TJC_RX_EVENT_VALID))
    {
        return TJC_CMD_NONE;
    }

    switch (button_id)
    {
        case 0x01U:
            return TJC_CMD_RUN;

        case 0x02U:
            return TJC_CMD_STOP;

        case 0x03U:
            return TJC_CMD_MODE_DC;

        case 0x04U:
            return TJC_CMD_MODE_AC;

        case 0x06U:
            return TJC_CMD_DIAG;

        case 0x07U:
            return TJC_CMD_MODE_AC_HIGH;

        default:
            return TJC_CMD_NONE;
    }
}

static uint32_t TJC_ReadU32LE(const uint8_t *data)
{
    if (data == NULL)
    {
        return 0U;
    }

    return ((uint32_t)data[0]) |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static void TJC_ParseParamFrame(const uint8_t *frame)
{
    if ((frame == NULL) ||
        (frame[0] != TJC_RX_HEAD) ||
        (frame[1] != TJC_RX_TYPE_PARAM) ||
        (frame[18] != TJC_RX_TAIL) ||
        (frame[19] != TJC_RX_TAIL) ||
        (frame[20] != TJC_RX_TAIL))
    {
        return;
    }

    /* Byte-wise little-endian reads are safe for the unaligned frame offsets. */
    tjc_ad9959_params.channel = TJC_ReadU32LE(&frame[2]);
    tjc_ad9959_params.frequency_hz = TJC_ReadU32LE(&frame[6]);
    tjc_ad9959_params.amplitude = TJC_ReadU32LE(&frame[10]);
    tjc_ad9959_params.phase_cdeg = TJC_ReadU32LE(&frame[14]);
    tjc_ad9959_params_pending = 1U;
}

static void TJC_ResetRxParser(void)
{
    tjc_rx_index = 0U;
    tjc_rx_target_length = 0U;
}

static void TJC_StartRxFrame(uint8_t byte)
{
    if (byte == TJC_RX_HEAD)
    {
        tjc_rx_frame[0] = byte;
        tjc_rx_index = 1U;
        tjc_rx_target_length = 0U;
    }
    else if ((byte == TJC_BATCH_READY_HEAD) ||
             (byte == TJC_BATCH_DONE_HEAD))
    {
        tjc_rx_frame[0] = byte;
        tjc_rx_index = 1U;
        tjc_rx_target_length = TJC_BATCH_REPLY_LEN;
    }
}

static void TJC_ConsumeRxByte(uint8_t byte)
{
    uint8_t frame_head;

    if (tjc_rx_index == 0U)
    {
        TJC_StartRxFrame(byte);
        return;
    }

    frame_head = tjc_rx_frame[0];
    if ((frame_head == TJC_BATCH_READY_HEAD) ||
        (frame_head == TJC_BATCH_DONE_HEAD))
    {
        if (byte != TJC_RX_TAIL)
        {
            TJC_ResetRxParser();
            TJC_StartRxFrame(byte);
            return;
        }

        tjc_rx_frame[tjc_rx_index++] = byte;
        if (tjc_rx_index >= TJC_BATCH_REPLY_LEN)
        {
            TJC_ResetRxParser();
            if (tjc_batch_active != 0U)
            {
                if (frame_head == TJC_BATCH_READY_HEAD)
                {
                    tjc_batch_ready_received = 1U;
                }
                else
                {
                    tjc_batch_done_received = 1U;
                }
            }
        }
        return;
    }

    /* The byte after 0x55 selects the exact frame length. */
    if (tjc_rx_index == 1U)
    {
        if (byte == TJC_RX_TYPE_BUTTON)
        {
            tjc_rx_target_length = TJC_BUTTON_FRAME_LEN;
        }
        else if (byte == TJC_RX_TYPE_PARAM)
        {
            tjc_rx_target_length = TJC_PARAM_FRAME_LEN;
        }
        else
        {
            TJC_ResetRxParser();
            TJC_StartRxFrame(byte);
            return;
        }

        tjc_rx_frame[tjc_rx_index++] = byte;
        return;
    }

    if (tjc_rx_target_length == TJC_BUTTON_FRAME_LEN)
    {
        /* 0x55 cannot be button payload, so it safely restarts a truncated
           button frame. Parameter payload deliberately does not use this rule. */
        if (byte == TJC_RX_HEAD)
        {
            TJC_ResetRxParser();
            TJC_StartRxFrame(byte);
            return;
        }

        if (((tjc_rx_index == 3U) && (byte != TJC_RX_EVENT_VALID)) ||
            ((tjc_rx_index >= 4U) && (byte != TJC_RX_TAIL)))
        {
            TJC_ResetRxParser();
            TJC_StartRxFrame(byte);
            return;
        }
    }
    else if ((tjc_rx_target_length == TJC_PARAM_FRAME_LEN) &&
             (tjc_rx_index >= 18U) && (byte != TJC_RX_TAIL))
    {
        /* Only bytes 18..20 are fixed. Bytes 2..17 may contain any value. */
        TJC_ResetRxParser();
        TJC_StartRxFrame(byte);
        return;
    }

    if ((tjc_rx_target_length == 0U) ||
        (tjc_rx_index >= TJC_RX_BUFFER_LEN))
    {
        TJC_ResetRxParser();
        TJC_StartRxFrame(byte);
        return;
    }

    tjc_rx_frame[tjc_rx_index++] = byte;
    if (tjc_rx_index >= tjc_rx_target_length)
    {
        if (tjc_rx_target_length == TJC_BUTTON_FRAME_LEN)
        {
            TJC_Command_t cmd = TJC_ParseButtonFrame(tjc_rx_frame);

            if (cmd != TJC_CMD_NONE)
            {
                tjc_last_cmd = cmd;
                if (cmd == TJC_CMD_RUN)
                {
                    tjc_run_flag = 1U;
                }
                else if (cmd == TJC_CMD_STOP)
                {
                    tjc_run_flag = 0U;
                }
            }
        }
        else
        {
            TJC_ParseParamFrame(tjc_rx_frame);
        }

        TJC_ResetRxParser();
    }
}

static uint32_t TJC_GetRemainingTime(uint32_t start_ms, uint32_t timeout_ms)
{
    uint32_t elapsed_ms = (uint32_t)(HAL_GetTick() - start_ms);

    if (elapsed_ms >= timeout_ms)
    {
        return 0U;
    }
    return timeout_ms - elapsed_ms;
}

static HAL_StatusTypeDef TJC_WaitForFlag(volatile uint8_t *flag,
                                        uint32_t start_ms,
                                        uint32_t timeout_ms)
{
    if (flag == NULL)
    {
        return HAL_ERROR;
    }

    while (*flag == 0U)
    {
        if ((uint32_t)(HAL_GetTick() - start_ms) >= timeout_ms)
        {
            return HAL_TIMEOUT;
        }
    }
    return HAL_OK;
}

static void TJC_SetBatchActive(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    tjc_batch_ready_received = 0U;
    tjc_batch_done_received = 0U;
    tjc_batch_active = 1U;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

static void TJC_ClearBatchState(uint8_t reset_rx_parser)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    tjc_batch_active = 0U;
    tjc_batch_ready_received = 0U;
    tjc_batch_done_received = 0U;
    if (reset_rx_parser != 0U)
    {
        TJC_ResetRxParser();
    }
    if (primask == 0U)
    {
        __enable_irq();
    }
}

void TJC_Init(UART_HandleTypeDef *huart)
{
    tjc_uart = huart;
    TJC_ResetRxParser();
    tjc_run_flag = 0U;
    tjc_last_cmd = TJC_CMD_NONE;
    tjc_ad9959_params.channel = 0U;
    tjc_ad9959_params.frequency_hz = 0U;
    tjc_ad9959_params.amplitude = 0U;
    tjc_ad9959_params.phase_cdeg = 0U;
    tjc_ad9959_params_pending = 0U;
    tjc_batch_active = 0U;
    tjc_batch_ready_received = 0U;
    tjc_batch_done_received = 0U;
    tjc_batch_error_count = 0U;
}

void TJC_StartReceiveIT(void)
{
    if (tjc_uart != NULL)
    {
        HAL_UART_Receive_IT(tjc_uart, &tjc_rx_byte, 1U);
    }
}

uint8_t TJC_GetRunFlag(void)
{
    return tjc_run_flag;
}

void TJC_SetRunFlag(uint8_t state)
{
    tjc_run_flag = state ? 1U : 0U;
}

TJC_Command_t TJC_GetCommand(void)
{
    uint32_t primask = __get_PRIMASK();
    TJC_Command_t cmd;

    __disable_irq();
    cmd = tjc_last_cmd;
    tjc_last_cmd = TJC_CMD_NONE;
    if (primask == 0U)
    {
        __enable_irq();
    }
    return cmd;
}

uint8_t TJC_GetAD9959Params(TJC_AD9959_Params_t *params)
{
    uint32_t primask;
    uint8_t has_params = 0U;

    if (params == NULL)
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (tjc_ad9959_params_pending != 0U)
    {
        params->channel = tjc_ad9959_params.channel;
        params->frequency_hz = tjc_ad9959_params.frequency_hz;
        params->amplitude = tjc_ad9959_params.amplitude;
        params->phase_cdeg = tjc_ad9959_params.phase_cdeg;
        tjc_ad9959_params_pending = 0U;
        has_params = 1U;
    }
    if (primask == 0U)
    {
        __enable_irq();
    }

    return has_params;
}

void TJC_SendCmd(const char *cmd)
{
    static const uint8_t end[3] = {0xFF, 0xFF, 0xFF};

    if ((tjc_uart == NULL) || (cmd == NULL))
    {
        return;
    }

    HAL_UART_Transmit(tjc_uart, (uint8_t *)cmd, (uint16_t)strlen(cmd), TJC_TX_TIMEOUT_MS);
    HAL_UART_Transmit(tjc_uart, (uint8_t *)end, 3U, TJC_TX_TIMEOUT_MS);
}

void TJC_SendTxt(const char *objname, const char *attribute, const char *text)
{
    char cmd[180];

    if ((objname == NULL) || (attribute == NULL) || (text == NULL))
    {
        return;
    }

    snprintf(cmd, sizeof(cmd), "%s.%s=\"%s\"", objname, attribute, text);
    TJC_SendCmd(cmd);
}

void TJC_SendVal(const char *objname, const char *attribute, int32_t value)
{
    char cmd[96];

    if ((objname == NULL) || (attribute == NULL))
    {
        return;
    }

    snprintf(cmd, sizeof(cmd), "%s.%s=%ld", objname, attribute, (long)value);
    TJC_SendCmd(cmd);
}

void TJC_SetText(const char *objname, const char *text)
{
    TJC_SendTxt(objname, "txt", text);
}

void TJC_SetValue(const char *objname, int32_t value)
{
    TJC_SendVal(objname, "val", value);
}

void TJC_SetFloatText(const char *objname, float value, uint8_t decimals, const char *unit)
{
    char text[80];
    uint32_t scale = 1U;
    uint32_t magnitude;
    uint32_t whole_part;
    uint32_t fraction_part;
    int32_t scaled_value;
    uint8_t index;
    const char *sign = "";

    if (objname == NULL)
    {
        return;
    }

    if (unit == NULL)
    {
        unit = "";
    }

    if (decimals > 6U)
    {
        decimals = 6U;
    }

    for (index = 0U; index < decimals; ++index)
    {
        scale *= 10U;
    }

    /* Preserve this compatibility helper without using printf floating-point
       conversion or libm. The AD9959 application itself uses integer values. */
    if ((value != value) ||
        (value > (2147483647.0F / (float)scale)) ||
        (value < (-2147483647.0F / (float)scale)))
    {
        return;
    }
    if (value >= 0.0F)
    {
        scaled_value = (int32_t)((value * (float)scale) + 0.5F);
    }
    else
    {
        scaled_value = (int32_t)((value * (float)scale) - 0.5F);
    }

    if (scaled_value < 0)
    {
        sign = "-";
        magnitude = (uint32_t)(-(scaled_value + 1)) + 1U;
    }
    else
    {
        magnitude = (uint32_t)scaled_value;
    }

    whole_part = magnitude / scale;
    fraction_part = magnitude % scale;
    if (decimals == 0U)
    {
        (void)snprintf(text, sizeof(text), "%s%lu%s",
                       sign, (unsigned long)whole_part, unit);
    }
    else
    {
        (void)snprintf(text, sizeof(text), "%s%lu.%0*lu%s",
                       sign,
                       (unsigned long)whole_part,
                       (int)decimals,
                       (unsigned long)fraction_part,
                       unit);
    }
    TJC_SetText(objname, text);
}

void TJC_DrawTextAt(uint16_t x,
                    uint16_t y,
                    uint16_t w,
                    uint16_t h,
                    uint8_t font_id,
                    uint16_t text_color,
                    uint16_t background_color,
                    uint8_t xcenter,
                    uint8_t ycenter,
                    uint8_t sta,
                    const char *text)
{
    char command[TJC_TEXT_COMMAND_SIZE];
    int command_length;

    if ((text == NULL) || (text[0] == '\0'))
    {
        return;
    }

    command_length = snprintf(command,
                              sizeof(command),
                              "xstr %u,%u,%u,%u,%u,%u,%u,%u,%u,%u,\"%s\"",
                              (unsigned)x,
                              (unsigned)y,
                              (unsigned)w,
                              (unsigned)h,
                              (unsigned)font_id,
                              (unsigned)text_color,
                              (unsigned)background_color,
                              (unsigned)xcenter,
                              (unsigned)ycenter,
                              (unsigned)sta,
                              text);
    if ((command_length <= 0) || ((size_t)command_length >= sizeof(command)))
    {
        return;
    }

    TJC_SendCmd(command);
}

void TJC_FillRect(uint16_t x,
                  uint16_t y,
                  uint16_t w,
                  uint16_t h,
                  uint16_t color)
{
    char command[TJC_FILL_COMMAND_SIZE];
    int command_length;

    if ((w == 0U) || (h == 0U))
    {
        return;
    }

    command_length = snprintf(command,
                              sizeof(command),
                              "fill %u,%u,%u,%u,%u",
                              (unsigned)x,
                              (unsigned)y,
                              (unsigned)w,
                              (unsigned)h,
                              (unsigned)color);
    if ((command_length <= 0) || ((size_t)command_length >= sizeof(command)))
    {
        return;
    }

    TJC_SendCmd(command);
}

void TJC_AddWave(uint8_t obj_id, uint8_t channel, uint8_t value)
{
    char cmd[48];

    snprintf(cmd, sizeof(cmd), "add %u,%u,%u", (unsigned)obj_id, (unsigned)channel, (unsigned)value);
    TJC_SendCmd(cmd);
}

HAL_StatusTypeDef TJC_AddWaveBatch(uint8_t obj_id,
                                   uint8_t channel,
                                   const uint8_t *data,
                                   uint16_t count,
                                   uint32_t timeout_ms)
{
    static const uint8_t end[3] = {0xFFU, 0xFFU, 0xFFU};
    char command[48];
    int command_length;
    uint32_t start_ms;
    uint32_t remaining_ms;
    HAL_StatusTypeDef status;

    if ((tjc_uart == NULL) || (data == NULL) ||
        (count == 0U) || (timeout_ms == 0U))
    {
        return HAL_ERROR;
    }

    command_length = snprintf(command,
                              sizeof(command),
                              "addt %u,%u,%u",
                              (unsigned)obj_id,
                              (unsigned)channel,
                              (unsigned)count);
    if ((command_length <= 0) || ((size_t)command_length >= sizeof(command)))
    {
        return HAL_ERROR;
    }

    start_ms = HAL_GetTick();
    TJC_SetBatchActive();

    remaining_ms = TJC_GetRemainingTime(start_ms, timeout_ms);
    if (remaining_ms == 0U)
    {
        status = HAL_TIMEOUT;
        goto batch_failed;
    }
    status = HAL_UART_Transmit(tjc_uart,
                               (uint8_t *)command,
                               (uint16_t)command_length,
                               remaining_ms);
    if (status != HAL_OK)
    {
        goto batch_failed;
    }

    remaining_ms = TJC_GetRemainingTime(start_ms, timeout_ms);
    if (remaining_ms == 0U)
    {
        status = HAL_TIMEOUT;
        goto batch_failed;
    }
    status = HAL_UART_Transmit(tjc_uart, (uint8_t *)end, 3U, remaining_ms);
    if (status != HAL_OK)
    {
        goto batch_failed;
    }

    status = TJC_WaitForFlag(&tjc_batch_ready_received, start_ms, timeout_ms);
    if (status != HAL_OK)
    {
        goto batch_failed;
    }

    remaining_ms = TJC_GetRemainingTime(start_ms, timeout_ms);
    if (remaining_ms == 0U)
    {
        status = HAL_TIMEOUT;
        goto batch_failed;
    }
    status = HAL_UART_Transmit(tjc_uart, (uint8_t *)data, count, remaining_ms);
    if (status != HAL_OK)
    {
        goto batch_failed;
    }

    status = TJC_WaitForFlag(&tjc_batch_done_received, start_ms, timeout_ms);
    if (status != HAL_OK)
    {
        goto batch_failed;
    }

    TJC_ClearBatchState(0U);
    return HAL_OK;

batch_failed:
    ++tjc_batch_error_count;
    TJC_ClearBatchState(1U);
    return status;
}

uint32_t TJC_GetWaveBatchErrorCount(void)
{
    return tjc_batch_error_count;
}

void TJC_RxCallback(UART_HandleTypeDef *huart)
{
    if ((tjc_uart == NULL) || (huart != tjc_uart))
    {
        return;
    }

    TJC_ConsumeRxByte(tjc_rx_byte);

    HAL_UART_Receive_IT(tjc_uart, &tjc_rx_byte, 1U);
}
