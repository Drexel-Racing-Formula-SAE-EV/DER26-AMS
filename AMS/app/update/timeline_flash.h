/*
 * timeline_flash.h - keeps timelines (shared/diag/timeline.h) in the AMS's flash.
 * Author: Mahad Faisal* (2026)
 *
 * 15 places at 0x08180000. A timeline that survived a reset is written at the start,
 * about 0.1 s, before the scheduler runs. One made because BMS_OK dropped is written a
 * few words at a time while BMS_OK stays low: the core waits up to 0.1 ms per word. The
 * places are only erased at a start that finds all of them full, up to a few seconds.
 *
 * Read them with ST-LINK:
 *   STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -u 0x08180000 0x40000 ams_flash.bin
 *   python Tools/logs/timeline.py ams_flash.bin       (in DER26-ECU)
 */
#ifndef TIMELINE_FLASH_H
#define TIMELINE_FLASH_H
#include <stdbool.h>
#include <stdint.h>

/* Behind the staging slot, see shared/boot/dfu_shared.h. */
#define TIMELINE_FLASH_BASE  0x08180000u
#define TIMELINE_FLASH_SIZE  0x00040000u
#define TIMELINE_FLASH_PLACE 0x00004100u    /* 16,608 bytes and room to the next 256 */
#define TIMELINE_FLASH_PLACES (TIMELINE_FLASH_SIZE / TIMELINE_FLASH_PLACE)

/* Before the scheduler, BMS_OK low. */
void timeline_flash_start(void);
/* Fan task. */
void timeline_flash_poll(bool bms_ok);
#endif
