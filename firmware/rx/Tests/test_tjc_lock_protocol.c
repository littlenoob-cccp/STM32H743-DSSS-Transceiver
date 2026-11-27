#include "tjc_lock_protocol.h"
#include <assert.h>
#include <stddef.h>
#include <stdio.h>

static void expect_frame(TjcLockParser *parser, const uint8_t frame[7], TjcLockQuery expected)
{
    for (size_t i = 0; i < 6; ++i)
        assert(TJC_LockConsumeByte(parser, frame[i]) == TJC_QUERY_NONE);
    assert(TJC_LockConsumeByte(parser, frame[6]) == expected);
}

int main(void)
{
    static const uint8_t carrier[] = {0x55, 0x01, 0x01, 0x01, 0xFF, 0xFF, 0xFF};
    static const uint8_t code[] = {0x55, 0x01, 0x02, 0x01, 0xFF, 0xFF, 0xFF};
    static const uint8_t invalid[] = {0x55, 0x01, 0x02, 0x01, 0xFF, 0xFF, 0xFE};
    static const uint8_t short_frame[] = {0x55, 0x01, 0xFF};
    TjcLockParser parser = {0};

    expect_frame(&parser, carrier, TJC_QUERY_CARRIER);
    expect_frame(&parser, code, TJC_QUERY_CODE);
    expect_frame(&parser, invalid, TJC_QUERY_NONE);
    for (size_t i = 0; i < sizeof short_frame; ++i)
        assert(TJC_LockConsumeByte(&parser, short_frame[i]) == TJC_QUERY_NONE);
    for (size_t i = 0; i < 6; ++i)
        assert(TJC_LockConsumeByte(&parser, carrier[i]) == TJC_QUERY_NONE);
    expect_frame(&parser, code, TJC_QUERY_CODE);  /* New header after a dropped byte. */

    puts("PASS: TJC b0/b1 seven-byte frames, terminator validation and resynchronization");
    return 0;
}
