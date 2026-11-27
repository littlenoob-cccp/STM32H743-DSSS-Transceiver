#ifndef TX_SWITCH_H
#define TX_SWITCH_H
#include <stdint.h>

#define TX_SWITCH_DEBOUNCE_MS 50U

/* The caller maps a low GPIO input to a pressed button. */
typedef struct {
    uint8_t raw_enabled;
    uint8_t stable_enabled;
    uint32_t changed_at;
} TxSwitch;

static inline void TX_SwitchInit(TxSwitch *sw, uint8_t closed, uint32_t now)
{
    sw->raw_enabled = closed;
    /* Ignore a button already held when the firmware starts. */
    sw->stable_enabled = closed;
    sw->changed_at = now;
}

/* Return true for a stable press, never for release or a long hold. */
static inline uint8_t TX_SwitchUpdate(TxSwitch *sw, uint8_t closed, uint32_t now)
{
    if (closed != sw->raw_enabled) {
        sw->raw_enabled = closed;
        sw->changed_at = now;
    }
    if (sw->raw_enabled != sw->stable_enabled &&
        (uint32_t)(now - sw->changed_at) >= TX_SWITCH_DEBOUNCE_MS) {
        sw->stable_enabled = sw->raw_enabled;
        return sw->stable_enabled;
    }
    return 0U;
}

#endif
