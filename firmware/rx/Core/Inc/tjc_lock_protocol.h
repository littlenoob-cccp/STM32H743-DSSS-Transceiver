#ifndef TJC_LOCK_PROTOCOL_H
#define TJC_LOCK_PROTOCOL_H

#include <stdint.h>

typedef enum {
    TJC_QUERY_NONE = 0,
    TJC_QUERY_CARRIER = 0x01,
    TJC_QUERY_CODE = 0x02
} TjcLockQuery;

typedef struct {
    uint8_t step;
    TjcLockQuery query;
} TjcLockParser;

/* Same framing as the original ad9226 driver:
 * 55 01 <command> 01 FF FF FF. Here commands 01/02 only query status. */
static inline TjcLockQuery TJC_LockConsumeByte(TjcLockParser *parser, uint8_t byte)
{
    if (byte == 0x55U) {
        parser->step = 1U;
        return TJC_QUERY_NONE;
    }
    switch (parser->step) {
    case 1U:
    case 3U:
        if (byte == 0x01U) {
            ++parser->step;
            return TJC_QUERY_NONE;
        }
        break;
    case 2U:
        if (byte == TJC_QUERY_CARRIER || byte == TJC_QUERY_CODE) {
            parser->query = (TjcLockQuery)byte;
            ++parser->step;
            return TJC_QUERY_NONE;
        }
        break;
    case 4U:
    case 5U:
        if (byte == 0xFFU) {
            ++parser->step;
            return TJC_QUERY_NONE;
        }
        break;
    case 6U:
        if (byte == 0xFFU) {
            parser->step = 0U;
            return parser->query;
        }
        break;
    default:
        break;
    }
    parser->step = 0U;
    return TJC_QUERY_NONE;
}

#endif
