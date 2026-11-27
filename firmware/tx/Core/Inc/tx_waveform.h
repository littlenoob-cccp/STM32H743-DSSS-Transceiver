#ifndef TX_WAVEFORM_H
#define TX_WAVEFORM_H
#include <stdint.h>

#define TX_PN_COUNT             1000U
#define TX_CHIP_RATE_HZ          1000000UL
#define TX_CARRIER_CENTER_HZ     4000000UL
#define TX_FM_DEVIATION_HZ       5000U
#define TX_FM_OMEGA              0.2
/* PA4 is the B output on the DAC-A4 SMA. PA2 is AD9959 P1; set/reset both atomically. */
#define TX_PN_PIN_MASK           ((1UL << 4) | (1UL << 2))
#define TX_FM_TWO_PI             6.28318530717958647692

/* phase is the sweep position, not the RF phase accumulator. */
typedef struct {
    double phase;
    uint8_t enabled;
    uint8_t held;
} TxFmState;

uint32_t TX_PnFirstWord(void);
void TX_BuildPnDmaWords(uint32_t words[TX_PN_COUNT]);
uint32_t TX_FrequencyAtPhase(double phase);
uint32_t TX_FmUpdate(TxFmState *fm, uint32_t elapsed_ms,
                     uint8_t mode_pressed, uint8_t hold_pressed);
#endif
