#ifndef RX_AD9834_CONTROL_H
#define RX_AD9834_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#define AD9834_CTRL_RESET   0x0100U

/* B28=1, PIN/SW=0, OPBITEN=1, SIGN/PIB=0, DIV2=1. Only SLEEP12
 * mutes the analog DAC; the NCO and S1 remain available for feedback. */
static inline uint16_t AD9834_ControlWord(uint8_t bank,bool analog_enabled)
{
    return (uint16_t)(0x2028U|(bank?0x0800U:0U)|
                      (analog_enabled?0U:0x0040U));
}

#endif
