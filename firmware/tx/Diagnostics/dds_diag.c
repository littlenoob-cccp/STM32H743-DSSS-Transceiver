#include "dds_diag.h"
#include "ad9959_vendor.h"
#include "tx_app.h"
#include "tx_waveform.h"
#include "main.h"
#include "usbd_cdc.h"
#include "usbd_desc.h"
#include <stdio.h>
#include <string.h>

extern PCD_HandleTypeDef hpcd;
static USBD_HandleTypeDef usb;
static uint8_t usb_rx[64];
static uint8_t report[1536];
#ifdef TX_DIAG_TX_APP
static HAL_StatusTypeDef tx_diag_init_status;
static uint32_t tx_stage_csr[8], tx_stage_fr1[8];
static uint32_t tx_stage_mask;

/* Observe the live output latches and the physical-pad input readback.
   Never write GPIO/DMA here; normal PN modulation must keep running. */
static int pn_gpio_report(char *buf, size_t capacity)
{
    uint32_t odr_hi = 0U, odr_lo = 0U, idr_hi = 0U, idr_lo = 0U;
    uint32_t mode = GPIOA->MODER;
    uint32_t ndtr_start = DMA1_Stream0->NDTR;
    for (uint32_t i = 0U; i < 4096U; ++i) {
        uint32_t odr = GPIOA->ODR;
        uint32_t idr = GPIOA->IDR;
        odr_hi |= odr; odr_lo |= ~odr;
        idr_hi |= idr; idr_lo |= ~idr;
    }
    return snprintf(buf, capacity,
        "PN_GPIO PA2_MODE=%lu PA4_MODE=%lu ODR_HI=%02lX ODR_LO=%02lX IDR_HI=%02lX IDR_LO=%02lX NDTR=%lu>%lu\r\n",
        (unsigned long)((mode >> 4U) & 3U), (unsigned long)((mode >> 8U) & 3U),
        (unsigned long)(odr_hi & TX_PN_PIN_MASK), (unsigned long)(odr_lo & TX_PN_PIN_MASK),
        (unsigned long)(idr_hi & TX_PN_PIN_MASK), (unsigned long)(idr_lo & TX_PN_PIN_MASK),
        (unsigned long)ndtr_start, (unsigned long)DMA1_Stream0->NDTR);
}
#endif
static uint8_t line_coding[7] = {0x00,0xc2,0x01,0x00,0,0,8};
static volatile uint8_t tx_busy;

void OTG_FS_IRQHandler(void) { HAL_PCD_IRQHandler(&hpcd); }

static int8_t cdc_init(void)
{
    tx_busy = 0;
    USBD_CDC_SetTxBuffer(&usb, report, 0);
    USBD_CDC_SetRxBuffer(&usb, usb_rx);
    return USBD_OK;
}
static int8_t cdc_deinit(void) { tx_busy = 0; return USBD_OK; }
static int8_t cdc_control(uint8_t cmd, uint8_t *buf, uint16_t len)
{
    if (cmd == CDC_SET_LINE_CODING && len >= 7) memcpy(line_coding, buf, 7);
    if (cmd == CDC_GET_LINE_CODING && len >= 7) memcpy(buf, line_coding, 7);
    return USBD_OK;
}
static int8_t cdc_rx(uint8_t *buf, uint32_t *len)
{
    (void)buf; (void)len;
    USBD_CDC_SetRxBuffer(&usb, usb_rx);
    USBD_CDC_ReceivePacket(&usb);
    return USBD_OK;
}
static int8_t cdc_tx_done(uint8_t *buf, uint32_t *len, uint8_t ep)
{
    (void)buf; (void)len; (void)ep;
    tx_busy = 0;
    return USBD_OK;
}
static USBD_CDC_ItfTypeDef callbacks = {
    cdc_init, cdc_deinit, cdc_control, cdc_rx, cdc_tx_done
};

static HAL_StatusTypeDef usb_init(void)
{
    RCC_PeriphCLKInitTypeDef clk = {0};
    clk.PeriphClockSelection = RCC_PERIPHCLK_USB;
    clk.PLL3.PLL3M = 5;
    clk.PLL3.PLL3N = 48;
    clk.PLL3.PLL3P = 2;
    clk.PLL3.PLL3Q = 5;
    clk.PLL3.PLL3R = 2;
    clk.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_2;
    clk.PLL3.PLL3VCOSEL = RCC_PLL3VCOMEDIUM;
    clk.UsbClockSelection = RCC_USBCLKSOURCE_PLL3;
    if (HAL_RCCEx_PeriphCLKConfig(&clk) != HAL_OK) return HAL_ERROR;
    HAL_PWREx_EnableUSBVoltageDetector();
    if (USBD_Init(&usb, &VCP_Desc, 0) != USBD_OK) return HAL_ERROR;
    if (USBD_RegisterClass(&usb, USBD_CDC_CLASS) != USBD_OK) return HAL_ERROR;
    if (USBD_CDC_RegisterInterface(&usb, &callbacks) != USBD_OK) return HAL_ERROR;
    return USBD_Start(&usb) == USBD_OK ? HAL_OK : HAL_ERROR;
}

#define read_reg AD9959_Vendor_ReadRegister
#ifdef TX_DIAG_TX_APP
void DDS_Diagnostic_CaptureStage(uint32_t stage)
{
    if(stage >= 1U && stage <= 7U) {
        tx_stage_csr[stage]=read_reg(0,1);
        tx_stage_fr1[stage]=read_reg(1,3);
        tx_stage_mask|=1U<<stage;
    }
}
#endif
static size_t make_report(void)
{
    uint32_t csr = read_reg(0,1), fr1 = read_reg(1,3), fr2 = read_reg(2,2);
    int n = snprintf((char*)report, sizeof report,
        "\r\nAD9959_DIAG BEGIN step=%lu writes=%lu dwt=%u\r\nCSR=0x%02lX FR1=0x%06lX FR2=0x%04lX expected_FR1=0xCC0000\r\n",
        (unsigned long)ad9959_vendor_step,(unsigned long)ad9959_vendor_write_count,
        (unsigned)ad9959_vendor_cycle_counter_ok,(unsigned long)csr,
        (unsigned long)fr1,(unsigned long)fr2);
    if (n<0 || (size_t)n>=sizeof(report)) return 0;
    size_t used=(size_t)n;
#ifdef TX_DIAG_TX_APP
    n=snprintf((char*)report+used,sizeof(report)-used,
        "TX init=%u step=%lu err=%lu timer=%lu arr=%lu DMA=%lu freq=%lu A=%u C=%u FM=%u HOLD=%u RESET=%u PDC=%u SD3=%u\r\n",
        (unsigned)tx_diag_init_status,(unsigned long)tx_init_step,(unsigned long)tx_error,
        (unsigned long)tx_timer_hz,(unsigned long)tx_timer_arr,(unsigned long)tx_dma_remaining,
        (unsigned long)tx_frequency_hz,(unsigned)tx_a_enabled,(unsigned)tx_c_enabled,(unsigned)tx_fm_enabled,
        (unsigned)tx_fm_held,
        (unsigned)HAL_GPIO_ReadPin(AD9959_RESET_GPIO_Port,AD9959_RESET_Pin),
        (unsigned)HAL_GPIO_ReadPin(AD9959_PWRDN_GPIO_Port,AD9959_PWRDN_Pin),
        (unsigned)HAL_GPIO_ReadPin(AD9959_SDIO3_GPIO_Port,AD9959_SDIO3_Pin));
    if(n<0 || (size_t)n>=sizeof(report)-used) return 0;
    used+=(size_t)n;
    n=pn_gpio_report((char*)report+used,sizeof(report)-used);
    if(n<0 || (size_t)n>=sizeof(report)-used) return 0;
    used+=(size_t)n;
    n=snprintf((char*)report+used,sizeof(report)-used,
        "DDS_INIT attempts=%u verified=%u CSR=%02lX FR1=%06lX\r\n",
        (unsigned)ad9959_vendor_init_attempts,(unsigned)ad9959_vendor_init_verified,
        (unsigned long)ad9959_vendor_init_csr,(unsigned long)ad9959_vendor_init_fr1);
    if(n<0||(size_t)n>=sizeof(report)-used)return 0;
    used+=(size_t)n;
    n=snprintf((char*)report+used,sizeof(report)-used,"KEY_UPDATE_COUNT=%lu AMP_PENDING=0x%02X AMP_ATTEMPTS=%lu\r\n",(unsigned long)tx_control_update_count,(unsigned)tx_amp_pending,(unsigned long)tx_amp_attempt_count);
    if(n<0||(size_t)n>=sizeof(report)-used)return 0;
    used+=(size_t)n;
    for (unsigned st=1;st<=7;st++) {
        if (!(tx_stage_mask & (1U<<st))) continue;
        n=snprintf((char*)report+used,sizeof(report)-used,"ST%u CSR=%02lX FR1=%06lX\r\n",st,
            (unsigned long)tx_stage_csr[st],(unsigned long)tx_stage_fr1[st]);
        if(n<0 || (size_t)n>=sizeof(report)-used) return 0;
        used+=(size_t)n;
    }
#endif
    /* Do not send more channel-select writes when serial readback is invalid. */
    if (fr1 != 0xCC0000UL || (csr & 0x0FU) || !(csr & 0xF0U)) {
        n=snprintf((char*)report+used,sizeof(report)-used,"DDS_BUS_INVALID; channel readback skipped\r\nAD9959_DIAG END\r\n");
        return n>0 && (size_t)n<sizeof(report)-used ? used+(size_t)n : 0;
    }
    for (unsigned ch=0; ch<4 && used<sizeof(report); ++ch) {
        uint8_t sel = (uint8_t)(0x10U<<ch);
        AD9959_Vendor_WriteData(0,1,&sel);
        if (read_reg(0,1)!=sel) {
            n=snprintf((char*)report+used,sizeof(report)-used,"CH%u SELECT_INVALID\r\n",ch);
            if(n<0 || (size_t)n>=sizeof(report)-used) return 0;
            used+=(size_t)n;
            break;
        }
        uint32_t cfr=read_reg(3,3), ftw=read_reg(4,4), pow=read_reg(5,2),
                 acr=read_reg(6,3), cw1=read_reg(0x0A,4);
        n=snprintf((char*)report+used,sizeof(report)-used,
            "CH%u CFR=%06lX FTW=%08lX POW=%04lX ACR=%06lX CW1=%08lX\r\n",
            ch,(unsigned long)cfr,(unsigned long)ftw,(unsigned long)pow,
            (unsigned long)acr,(unsigned long)cw1);
        if(n<0 || (size_t)n >= sizeof(report)-used) return 0;
        used+=(size_t)n;
    }
    uint8_t restore=(uint8_t)(csr & 0xF0U);
    if (!restore) restore=0x80U;
    AD9959_Vendor_WriteData(0,1,&restore);
    n=snprintf((char*)report+used,sizeof(report)-used,"AD9959_DIAG END\r\n");
    return n>0 && (size_t)n<sizeof(report)-used ? used+(size_t)n : 0;
}
void DDS_Diagnostic_Run(void)
{
#ifdef TX_DIAG_TX_APP
    /* Identical application initialization to the normal transmitter. */
    tx_diag_init_status = TX_App_Init();
#else
    /* Same four-channel demo and 5 s toggles as the original project. */
    AD9959_Vendor_RunModulationDemo();
#endif
    if(usb_init()!=HAL_OK) Error_Handler();
    uint32_t last=HAL_GetTick()-1000U;
    while (1) {
#ifdef TX_DIAG_TX_APP
        if (tx_diag_init_status == HAL_OK) TX_App_Process();
#else
        AD9959_Vendor_ModulationDemoTask();
#endif
        const uint32_t now=HAL_GetTick();
        if(usb.dev_state == USBD_STATE_CONFIGURED && !tx_busy && (uint32_t)(now-last)>=1000U) {
            last=now;
            size_t len=make_report();
            if(len && usb.dev_state==USBD_STATE_CONFIGURED) {
                tx_busy=1;
                if(USBD_CDC_SetTxBuffer(&usb, report, len)!=USBD_OK ||
                   USBD_CDC_TransmitPacket(&usb)!=USBD_OK) tx_busy=0;
            }
        }
    }
}
