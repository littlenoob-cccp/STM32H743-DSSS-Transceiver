#include "main.h"
#include "tjc_lock.h"
#include "tjc_lock_protocol.h"
#include <string.h>

#define TJC_REFRESH_INTERVAL_MS 1000U
#define TJC_COMMAND_INTERVAL_MS 15U
#define TJC_CARRIER_COMMANDS    0x03U
#define TJC_CODE_COMMANDS       0x0CU
#define TJC_ALL_COMMANDS        (TJC_CARRIER_COMMANDS | TJC_CODE_COMMANDS)

#define TJC_GRAY                "50712"
#define TJC_GREEN               "2016"
#define TJC_COMMAND_END         "\xFF\xFF\xFF"

/* Constant buffers remain valid until the interrupt-driven TX completes. */
static const char *const color_commands[][2] = {
    {"b0.bco="  TJC_GRAY TJC_COMMAND_END, "b0.bco="  TJC_GREEN TJC_COMMAND_END},
    {"b0.bco2=" TJC_GRAY TJC_COMMAND_END, "b0.bco2=" TJC_GREEN TJC_COMMAND_END},
    {"b1.bco="  TJC_GRAY TJC_COMMAND_END, "b1.bco="  TJC_GREEN TJC_COMMAND_END},
    {"b1.bco2=" TJC_GRAY TJC_COMMAND_END, "b1.bco2=" TJC_GREEN TJC_COMMAND_END}
};

static UART_HandleTypeDef tjc_uart;
static TjcLockParser rx_parser;
static uint8_t rx_byte;
static volatile uint8_t requested_refresh;
static uint8_t last_lock_state;
static uint8_t pending_commands;
static uint8_t next_command;
static uint32_t last_refresh_ms;
static uint32_t last_command_ms;
static bool ready;

void TJC_LockInit(void)
{
    /* Same UART7 and connector as the original ad9226 TJC project. */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_UART7_CONFIG(RCC_UART7CLKSOURCE_D2PCLK1);
    __HAL_RCC_UART7_CLK_ENABLE();

    GPIO_InitTypeDef pins = {0};
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Alternate = GPIO_AF11_UART7;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    pins.Pin = GPIO_PIN_4;
    pins.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &pins);
    pins.Pin = GPIO_PIN_3;
    pins.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &pins);

    tjc_uart.Instance = UART7;
    tjc_uart.Init.BaudRate = RX_TJC_BAUD_RATE;
    tjc_uart.Init.WordLength = UART_WORDLENGTH_8B;
    tjc_uart.Init.StopBits = UART_STOPBITS_1;
    tjc_uart.Init.Parity = UART_PARITY_NONE;
    tjc_uart.Init.Mode = UART_MODE_TX_RX;
    tjc_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    tjc_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    tjc_uart.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    tjc_uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&tjc_uart) != HAL_OK || HAL_UARTEx_DisableFifoMode(&tjc_uart) != HAL_OK)
        return;

    last_refresh_ms = HAL_GetTick();
    last_command_ms = last_refresh_ms - TJC_COMMAND_INTERVAL_MS;
    pending_commands = TJC_ALL_COMMANDS;
    ready = true;
    (void)HAL_UART_Receive_IT(&tjc_uart, &rx_byte, 1U);
    /* The ADC and code/DDS DMA interrupts take precedence over the screen. */
    HAL_NVIC_SetPriority(UART7_IRQn, 10U, 0U);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
}

void UART7_IRQHandler(void)
{
    HAL_UART_IRQHandler(&tjc_uart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &tjc_uart)
        return;

    requested_refresh |= (uint8_t)TJC_LockConsumeByte(&rx_parser, rx_byte);
    (void)HAL_UART_Receive_IT(uart, &rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &tjc_uart)
        return;

    rx_parser.step = 0U;
    if (uart->RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(uart, &rx_byte, 1U);
}

void TJC_LockService(bool carrier_locked, bool code_locked)
{
    if (!ready)
        return;

    const uint32_t now = HAL_GetTick();
    const uint8_t lock_state = (carrier_locked ? TJC_QUERY_CARRIER : 0U) |
                               (code_locked ? TJC_QUERY_CODE : 0U);
    uint8_t changed = lock_state ^ last_lock_state;
    last_lock_state = lock_state;

    if (requested_refresh) {
        const uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        changed |= requested_refresh;
        requested_refresh = 0U;
        __set_PRIMASK(irq_state);
    }
    if (changed & TJC_QUERY_CARRIER)
        pending_commands |= TJC_CARRIER_COMMANDS;
    if (changed & TJC_QUERY_CODE)
        pending_commands |= TJC_CODE_COMMANDS;

    /* Refresh periodically as well, so a screen reboot does not leave stale colors. */
    if ((uint32_t)(now - last_refresh_ms) >= TJC_REFRESH_INTERVAL_MS) {
        pending_commands |= TJC_ALL_COMMANDS;
        last_refresh_ms = now;
    }
    if (!pending_commands || (uint32_t)(now - last_command_ms) < TJC_COMMAND_INTERVAL_MS)
        return;

    const unsigned command_count = sizeof color_commands / sizeof color_commands[0];
    for (unsigned i = 0; i < command_count; ++i) {
        const unsigned index = (next_command + i) % command_count;
        const uint8_t mask = (uint8_t)(1U << index);
        if (!(pending_commands & mask))
            continue;

        const bool locked = index < 2U ? carrier_locked : code_locked;
        const char *command = color_commands[index][locked];
        if (HAL_UART_Transmit_IT(&tjc_uart, (const uint8_t *)command,
                                 (uint16_t)strlen(command)) == HAL_OK) {
            pending_commands &= (uint8_t)~mask;
            next_command = (uint8_t)((index + 1U) % command_count);
            last_command_ms = now;
        }
        return;
    }
}
