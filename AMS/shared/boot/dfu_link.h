/* dfu_link.h - framing on the USB serial port. IDENTICAL COPY in both repos.
 *
 *   A5 type length payload[length] crc32(type..payload), little endian
 * Author: Mahad Faisal* (2026)
 */
#ifndef DFU_LINK_H
#define DFU_LINK_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DFU_LINK_SOF         0xA5u
#define DFU_LINK_CMD         0x01u /* PC -> board: 8-byte command (dfu_shared.h) */
#define DFU_LINK_WRITE       0x02u /* PC -> board: WRITE command + 224-byte block */
#define DFU_LINK_REPLY       0x81u /* board -> PC: 8-byte reply */
#define DFU_LINK_TEXT        0x82u /* ECU relay -> PC: message for the user */
#define DFU_LINK_RESULT      0x83u /* ECU relay -> PC: 0 confirmed, 1 running, 2 silent */
#define DFU_LINK_MAX_PAYLOAD 232u
#define DFU_LINK_OVERHEAD    7u

typedef struct
{
    uint16_t have;
    uint8_t buffer[DFU_LINK_MAX_PAYLOAD + DFU_LINK_OVERHEAD];
} dfu_link_rx_t;

/* Add one byte. True when a complete, intact frame is in the buffer:
 * buffer[1] = type, buffer[2] = length, buffer[3..] = payload. The frame must be
 * used before the next call. */
bool dfu_link_feed(dfu_link_rx_t *rx, uint8_t byte);
/* `out` needs length + DFU_LINK_OVERHEAD bytes; returns the frame size. */
size_t dfu_link_pack(uint8_t *out, uint8_t type, const void *payload, uint8_t length);
#endif
