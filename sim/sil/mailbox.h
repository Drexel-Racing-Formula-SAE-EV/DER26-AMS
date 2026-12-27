/* mailbox.h. Author: Mahad Faisal* (2026) */
#ifndef DER26_STM32_SIL_MAILBOX_H
#define DER26_STM32_SIL_MAILBOX_H

#include <stdint.h>

#define SIL_PASS 0x50415353u
#define SIL_RUNNING 0x52554E21u
#define SIL_FAIL 0x4641494Cu
#define SIL_FRAME_CAPACITY 64u

typedef struct {
    uint32_t tick_ms;
    uint32_t id;
    uint8_t data[8];
} sil_can_frame_t;

typedef struct {
    uint32_t status;
    uint32_t failure_line;
    uint32_t frame_count;
    uint32_t authority_mask;
    sil_can_frame_t frames[SIL_FRAME_CAPACITY];
} sil_mailbox_t;

_Static_assert(sizeof(sil_can_frame_t) == 16u, "SIL frame layout");
_Static_assert(sizeof(sil_mailbox_t) == 1040u, "SIL mailbox layout");

extern volatile sil_mailbox_t sil_mailbox;

#endif
