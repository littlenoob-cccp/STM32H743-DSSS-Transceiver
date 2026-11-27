#include "tx_switch.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    const uint32_t d = TX_SWITCH_DEBOUNCE_MS;
    TxSwitch a, c, fm;
    TX_SwitchInit(&a, 0U, 100U);
    TX_SwitchInit(&c, 1U, 100U); /* Held at boot: no accidental toggle. */
    TX_SwitchInit(&fm, 0U, 100U);
    assert(!TX_SwitchUpdate(&c, 1U, 100U + d));
    assert(!TX_SwitchUpdate(&c, 0U, 200U));
    assert(!TX_SwitchUpdate(&c, 0U, 200U + d));
    assert(!TX_SwitchUpdate(&c, 1U, 300U));
    assert(!TX_SwitchUpdate(&c, 1U, 300U + d - 1U));
    assert(TX_SwitchUpdate(&c, 1U, 300U + d));
    assert(!TX_SwitchUpdate(&c, 1U, 500U)); /* Long hold. */
    assert(!TX_SwitchUpdate(&a, 1U, 501U));
    assert(!TX_SwitchUpdate(&a, 0U, 521U)); /* 20 ms bounce. */
    assert(!TX_SwitchUpdate(&a, 1U, 540U));
    assert(!TX_SwitchUpdate(&a, 1U, 540U + d - 1U));
    assert(TX_SwitchUpdate(&a, 1U, 540U + d));
    assert(!TX_SwitchUpdate(&a, 1U, 1500U)); /* Long hold. */
    assert(!TX_SwitchUpdate(&a, 0U, 1600U));
    assert(!TX_SwitchUpdate(&a, 0U, 1600U + d)); /* Release never toggles. */
    assert(!TX_SwitchUpdate(&a, 1U, 1700U));
    assert(TX_SwitchUpdate(&a, 1U, 1700U + d)); /* Second press. */
    assert(!TX_SwitchUpdate(&fm, 1U, 1800U));
    assert(TX_SwitchUpdate(&fm, 1U, 1800U + d));
    assert(c.stable_enabled == 1U && a.stable_enabled == 1U);
    assert(!TX_SwitchUpdate(&fm, 0U, 1900U));
    assert(!TX_SwitchUpdate(&fm, 0U, 1900U + d));
    TX_SwitchInit(&a, 0U, UINT32_MAX - 10U);
    const uint32_t t0 = UINT32_MAX - 9U;
    assert(!TX_SwitchUpdate(&a, 1U, t0));
    assert(!TX_SwitchUpdate(&a, 1U, t0 + d - 1U));
    assert(TX_SwitchUpdate(&a, 1U, t0 + d));
    puts("PASS: 50 ms debounce, bounce, release, long hold, held at boot, independent inputs, tick wrap.");
    return 0;
}
