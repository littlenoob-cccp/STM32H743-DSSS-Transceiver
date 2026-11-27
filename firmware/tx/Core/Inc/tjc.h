#ifndef __TJC_H
#define __TJC_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TJC official-style receive frame used in USART HMI:
 *   55 01 <button_id> 01 FF FF FF
 * button_id:
 *   01 RUN, 02 STOP, 03 DC, 04 AC, 05 UNUSED, 06 DIAG, 07 AC_HIGH
 */
typedef enum
{
    TJC_CMD_NONE         = 0x00,
    TJC_CMD_RUN          = 0x01,
    TJC_CMD_STOP         = 0x02,
    TJC_CMD_MODE_DC      = 0x03,
    TJC_CMD_MODE_AC      = 0x04,
    TJC_CMD_DIAG         = 0x06,
    TJC_CMD_MODE_AC_HIGH = 0x07
} TJC_Command_t;

/* Raw APPLY values are kept at protocol width so out-of-range 32-bit values
   cannot wrap into apparently valid channel, amplitude or phase settings. */
typedef struct
{
    uint32_t channel;
    uint32_t frequency_hz;
    uint32_t amplitude;
    uint32_t phase_cdeg;
} TJC_AD9959_Params_t;

void TJC_Init(UART_HandleTypeDef *huart);
void TJC_StartReceiveIT(void);
void TJC_RxCallback(UART_HandleTypeDef *huart);

/* Raw command, for example: "page page0" or "click b0,1". The driver appends FF FF FF. */
void TJC_SendCmd(const char *cmd);

/* Official split form: obj.attribute=value, for example t0.txt="ABC", n0.val=123. */
void TJC_SendTxt(const char *objname, const char *attribute, const char *text);
void TJC_SendVal(const char *objname, const char *attribute, int32_t value);

/* Convenient wrappers. Pass objname only, e.g. TJC_SetText("t0", "ABC") sends t0.txt="ABC". */
void TJC_SetText(const char *objname, const char *text);
void TJC_SetValue(const char *objname, int32_t value);
void TJC_SetFloatText(const char *objname, float value, uint8_t decimals, const char *unit);

/* Draw text at an arbitrary screen position with the TJC xstr command. */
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
                    const char *text);

/* Fill a rectangular screen region with a solid RGB565 color. */
void TJC_FillRect(uint16_t x,
                  uint16_t y,
                  uint16_t w,
                  uint16_t h,
                  uint16_t color);

/* TJC waveform control: add obj_id,channel,value */
void TJC_AddWave(uint8_t obj_id, uint8_t channel, uint8_t value);

/*
 * TJC/Nextion addt transfer. Call from the main loop only. The function sends
 * one raw byte block after the FE FF FF FF ready response, then waits for the
 * FD FF FF FF completion response. The whole operation is timeout-bounded.
 */
HAL_StatusTypeDef TJC_AddWaveBatch(uint8_t obj_id,
                                   uint8_t channel,
                                   const uint8_t *data,
                                   uint16_t count,
                                   uint32_t timeout_ms);
uint32_t TJC_GetWaveBatchErrorCount(void);

uint8_t TJC_GetRunFlag(void);
void TJC_SetRunFlag(uint8_t state);
TJC_Command_t TJC_GetCommand(void);
uint8_t TJC_GetAD9959Params(TJC_AD9959_Params_t *params);

#ifdef __cplusplus
}
#endif
#endif
