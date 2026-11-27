#include "tx_waveform.h"
#include "pn1000.h"
#include <math.h>

_Static_assert(sizeof(F_PN1000) == TX_PN_COUNT, "PN length must be 1000");

static uint32_t pn_word(uint8_t bit)
{
    return bit ? TX_PN_PIN_MASK : (TX_PN_PIN_MASK << 16U);
}

uint32_t TX_PnFirstWord(void)
{
    return pn_word(F_PN1000[0]);
}

void TX_BuildPnDmaWords(uint32_t words[TX_PN_COUNT])
{
    /* Chip zero is driven before the timer starts. The first update is chip 1.
       The last DMA word is chip 0 of the following period. */
    for (uint32_t i = 0; i < TX_PN_COUNT; ++i)
        words[i] = pn_word(F_PN1000[(i + 1U) % TX_PN_COUNT]);
}

uint32_t TX_FrequencyAtPhase(double phase)
{
    return (uint32_t)((long)TX_CARRIER_CENTER_HZ +
                     lround((double)TX_FM_DEVIATION_HZ * sin(phase)));
}

uint32_t TX_FmUpdate(TxFmState *fm, uint32_t elapsed_ms,
                     uint8_t mode_pressed, uint8_t hold_pressed)
{
    if (mode_pressed) {
        /* The original fixed/FM button remains independent of hold.
           Mode changes take priority if both presses are accepted together. */
        fm->enabled ^= 1U;
        fm->held = 0U;
        fm->phase = 0.0;
    } else if (fm->enabled) {
        if (hold_pressed) {
            /* Keep the last applied frequency on both hold and resume.
               On resume only subsequent elapsed time advances the sweep. */
            fm->held ^= 1U;
        } else if (!fm->held) {
            fm->phase += (double)elapsed_ms * (TX_FM_OMEGA / 1000.0);
            if (fm->phase >= TX_FM_TWO_PI)
                fm->phase = fmod(fm->phase, TX_FM_TWO_PI);
        }
    }
    return fm->enabled ? TX_FrequencyAtPhase(fm->phase) : TX_CARRIER_CENTER_HZ;
}
