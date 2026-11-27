#include "tx_waveform.h"
#include "tx_switch.h"
#include "pn1000.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

static void test_fm_hold(void)
{
    TxFmState fm = {0};
    assert(TX_FmUpdate(&fm, 4000U, 0U, 1U) == TX_CARRIER_CENTER_HZ);
    assert(!fm.enabled && !fm.held);
    assert(TX_FmUpdate(&fm, 4000U, 1U, 1U) == TX_CARRIER_CENTER_HZ);
    assert(fm.enabled && !fm.held); /* Mode takes priority. */
    assert(TX_FmUpdate(&fm, 4000U, 0U, 0U) == TX_FrequencyAtPhase(0.8));
    const uint32_t held_freq = TX_FrequencyAtPhase(0.8);
    assert(held_freq > TX_CARRIER_CENTER_HZ && held_freq < 4005000U);
    assert(TX_FmUpdate(&fm, 1U, 0U, 1U) == held_freq);
    assert(fm.enabled && fm.held);
    assert(TX_FmUpdate(&fm, 60000U, 0U, 0U) == held_freq);
    assert(TX_FmUpdate(&fm, 1U, 0U, 1U) == held_freq);
    assert(fm.enabled && !fm.held);
    assert(TX_FmUpdate(&fm, 1000U, 0U, 0U) == TX_FrequencyAtPhase(1.0));

    const uint32_t low_freq = TX_FmUpdate(&fm, 15000U, 0U, 0U);
    assert(low_freq < TX_CARRIER_CENTER_HZ);
    assert(TX_FmUpdate(&fm, 1U, 0U, 1U) == low_freq);
    assert(TX_FmUpdate(&fm, 1U, 1U, 0U) == TX_CARRIER_CENTER_HZ);
    assert(!fm.enabled && !fm.held);
    assert(TX_FmUpdate(&fm, 1U, 1U, 0U) == TX_CARRIER_CENTER_HZ);
    assert(TX_FmUpdate(&fm, 1000U, 0U, 0U) == TX_FrequencyAtPhase(0.2));
}

static void test_hold_button(void)
{
    TxFmState fm = {0};
    TxSwitch hold;
    TX_SwitchInit(&hold, 0U, 0U);
    (void)TX_FmUpdate(&fm, 0U, 1U, 0U);
    const uint32_t d = TX_SWITCH_DEBOUNCE_MS;
    uint32_t newest = 0U, held_freq = 0U;
    for (uint32_t t = 1U; t <= 300U; ++t) {
        /* Initial bounce, then press, release, and press to resume. */
        uint8_t closed = t == 40U || (t >= 42U && t < 140U) || t >= 200U;
        uint8_t pressed = TX_SwitchUpdate(&hold, closed, t);
        const uint32_t output = TX_FmUpdate(&fm, 1U, 0U, pressed);
        assert(pressed == (t == 42U + d || t == 200U + d));
        if (t == 42U + d) held_freq = newest;
        if (t >= 42U + d && t < 200U + d) {
            assert(fm.held && output == held_freq);
        }
        if (t == 200U + d) assert(!fm.held && output == held_freq);
        newest = output;
    }
    assert(newest > held_freq);
}

int main(void)
{
    uint32_t words[TX_PN_COUNT];
    TX_BuildPnDmaWords(words);
    const uint32_t hi = TX_PN_PIN_MASK;
    const uint32_t lo = hi << 16;
    /* Verify the physical pin assignment as well as the sequence. */
    assert(hi == 0x00000014UL); /* PA4 and PA2 set, PA1 untouched */
    assert(lo == 0x00140000UL); /* PA4 and PA2 reset */
    assert(TX_PnFirstWord() == (F_PN1000[0] ? hi : lo));
    unsigned ones = 0;
    for (unsigned i = 0; i < TX_PN_COUNT; ++i) {
        assert(F_PN1000[i] <= 1);
        ones += F_PN1000[i];
        assert(words[i] == (F_PN1000[(i + 1) % TX_PN_COUNT] ? hi : lo));
    }
    assert(ones == 504);
    assert(words[999] == TX_PnFirstWord());
    assert(TX_FrequencyAtPhase(0) == 4000000);
    assert(TX_FrequencyAtPhase(TX_FM_TWO_PI/4) == 4005000);
    assert(TX_FrequencyAtPhase(3*TX_FM_TWO_PI/4) == 3995000);
    assert(TX_FrequencyAtPhase(TX_FM_TWO_PI) == 4000000);
    for (unsigned ms = 0; ms < 32000; ++ms) {
        uint32_t f = TX_FrequencyAtPhase(ms * TX_FM_OMEGA / 1000.0);
        assert(f >= 3995000 && f <= 4005000);
    }
    test_fm_hold();
    test_hold_button();
    puts("PASS: PN DMA, FM extrema, hold above/below center, debounce, resume and mode reset.");
    return 0;
}
