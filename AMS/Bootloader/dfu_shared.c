/* IDENTICAL COPY in DER26-AMS and DER26-ECU. See dfu_shared.h. */
#if __has_include("dfu_shared.h")
#include "dfu_shared.h"
#else /* DER26-ECU application */
#include "dfu/dfu_shared.h"
#endif

/* CRC-32 (zlib). Nibble table: small, and fast enough. */
uint32_t dfu_crc32(uint32_t crc, const void *data, size_t length)
{
    static const uint32_t table[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
        0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
        0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu};
    const uint8_t *p = (const uint8_t *)data;
    crc = ~crc;
    while(length-- != 0u)
    {
        crc ^= *p++;
        crc = (crc >> 4) ^ table[crc & 15u];
        crc = (crc >> 4) ^ table[crc & 15u];
    }
    return ~crc;
}

uint32_t dfu_get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void dfu_put32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

dfu_result_t dfu_header_check(const dfu_header_t *h, uint16_t board)
{
    if((h->magic != DFU_IMAGE_MAGIC) || (h->header_version != DFU_HEADER_VERSION) ||
       (dfu_crc32(0u, h, offsetof(dfu_header_t, header_crc)) != h->header_crc))
    {
        return DFU_ERR_HEADER;
    }
    if((h->board != board) || (h->load_address != DFU_APP_VECTORS))
    {
        return DFU_ERR_BOARD;
    }
    if((h->payload_size < 1024u) || ((h->payload_size & 3u) != 0u) ||
       (h->payload_size > (DFU_SLOT_SIZE - DFU_HEADER_SIZE)))
    {
        return DFU_ERR_SIZE;
    }
    return DFU_OK;
}

dfu_result_t dfu_image_check(const uint8_t *slot, uint16_t board)
{
    const dfu_header_t *h = (const dfu_header_t *)(const void *)slot;
    const dfu_result_t result = dfu_header_check(h, board);
    if(result != DFU_OK)
    {
        return result;
    }
    if(dfu_crc32(0u, slot + DFU_HEADER_SIZE, h->payload_size) != h->payload_crc)
    {
        return DFU_ERR_IMAGE_CRC;
    }
    /* Vector table sanity: stack in RAM, reset handler inside the image. */
    const uint32_t sp = dfu_get32(slot + DFU_HEADER_SIZE);
    const uint32_t reset = dfu_get32(slot + DFU_HEADER_SIZE + 4u);
    if((sp < 0x20000000u) || (sp > 0x20080000u) || ((reset & 1u) == 0u) ||
       (reset < DFU_APP_VECTORS) || (reset >= (DFU_APP_VECTORS + h->payload_size)))
    {
        return DFU_ERR_HEADER;
    }
    return DFU_OK;
}

const dfu_log_entry_t *dfu_log_last(const uint8_t *log, uint32_t *blank)
{
    const dfu_log_entry_t *const entries = (const dfu_log_entry_t *)(const void *)log;
    const dfu_log_entry_t *last = NULL;
    const uint32_t count = DFU_LOG_SIZE / sizeof(*entries);
    uint32_t i;
    for(i = 0u; i < count; i++)
    {
        const uint32_t *const words = (const uint32_t *)(const void *)&entries[i];
        uint32_t all = UINT32_MAX;
        for(uint32_t w = 0u; w < (sizeof(*entries) / 4u); w++)
        {
            all &= words[w];
        }
        if(all == UINT32_MAX)
        {
            break;
        }
        /* A torn entry (power loss while writing) is skipped. */
        if(dfu_crc32(0u, &entries[i], offsetof(dfu_log_entry_t, crc)) == entries[i].crc)
        {
            last = &entries[i];
        }
    }
    if(blank != NULL)
    {
        *blank = i;
    }
    return last;
}

const char *dfu_event_str(uint32_t event)
{
    static const char *const names[] = {
        "none", "updated", "ROLLED BACK (new firmware kept crashing)",
        "rolled back on request", "update finished after a power loss",
        "damaged firmware replaced by the backup"};
    return (event < (sizeof(names) / sizeof(names[0]))) ? names[event] : "?";
}

const char *dfu_result_str(dfu_result_t result)
{
    static const char *const names[] = {
        "ok", "wrong state", "bad size", "block out of order", "frames missing",
        "block CRC", "flash write/erase failed", "bad or missing image header",
        "image is for another board", "image CRC",
        "no answer from the AMS", "AMS is running but did not enter its bootloader",
        "timeout", "CAN bus error", "no previous firmware stored"};
    return ((unsigned)result < (sizeof(names) / sizeof(names[0]))) ? names[result] : "?";
}
