/* dfu_link.c - see dfu_link.h. IDENTICAL COPY in both repos. */
#if __has_include("dfu_link.h")
#include "dfu_link.h"
#include "dfu_shared.h"
#else /* DER26-ECU application */
#include "dfu/dfu_link.h"
#include "dfu/dfu_shared.h"
#endif
#include <string.h>

static void drop_to_next_start(dfu_link_rx_t *rx)
{
    uint16_t i = 1u;
    while((i < rx->have) && (rx->buffer[i] != DFU_LINK_SOF))
    {
        i++;
    }
    rx->have = (uint16_t)(rx->have - i);
    memmove(rx->buffer, &rx->buffer[i], rx->have);
}

bool dfu_link_feed(dfu_link_rx_t *rx, uint8_t byte)
{
    if((rx->have >= 3u) && (rx->have >= (uint32_t)rx->buffer[2] + DFU_LINK_OVERHEAD))
    {
        rx->have = 0u; /* the previous frame has been used */
    }
    if((rx->have == 0u) && (byte != DFU_LINK_SOF))
    {
        return false; /* CLI text or noise */
    }
    rx->buffer[rx->have++] = byte;
    /* After a corrupt frame, look for a good one inside what was received. */
    while(rx->have >= 3u)
    {
        const uint32_t length = rx->buffer[2];
        if(length <= DFU_LINK_MAX_PAYLOAD)
        {
            if(rx->have < (length + DFU_LINK_OVERHEAD))
            {
                return false;
            }
            if(dfu_crc32(0u, &rx->buffer[1], length + 2u) == dfu_get32(&rx->buffer[3u + length]))
            {
                return true;
            }
        }
        drop_to_next_start(rx);
    }
    return false;
}

size_t dfu_link_pack(uint8_t *out, uint8_t type, const void *payload, uint8_t length)
{
    out[0] = DFU_LINK_SOF;
    out[1] = type;
    out[2] = length;
    memcpy(&out[3], payload, length);
    dfu_put32(&out[3u + length], dfu_crc32(0u, &out[1], (size_t)length + 2u));
    return (size_t)length + DFU_LINK_OVERHEAD;
}
