#include "ad9834_control.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    /* Boot, then acquire on either frequency bank while analog is muted. */
    assert((AD9834_ControlWord(0U,false)|AD9834_CTRL_RESET)==0x2168U);
    assert(AD9834_ControlWord(0U,false)==0x2068U);
    assert(AD9834_ControlWord(1U,false)==0x2868U);
    /* Lock: enable DAC on the current bank. Subsequent bank changes and
       loss of lock preserve the required DAC state and S1 configuration. */
    assert(AD9834_ControlWord(1U,true)==0x2828U);
    assert(AD9834_ControlWord(0U,true)==0x2028U);
    assert(AD9834_ControlWord(0U,false)==0x2068U);
    for(unsigned bank=0;bank<2;++bank){
        uint16_t off=AD9834_ControlWord(bank,false);
        uint16_t on=AD9834_ControlWord(bank,true);
        assert((off^on)==0x0040U);
        assert((off&0x0180U)==0U); /* neither RESET nor SLEEP1 */
        assert((off&0x0038U)==0x0028U); /* S1 NCO MSB at full rate */
    }
    puts("PASS: AD9834 DAC gate, bank retention, S1 feedback and phase continuity control bits");
    return 0;
}
