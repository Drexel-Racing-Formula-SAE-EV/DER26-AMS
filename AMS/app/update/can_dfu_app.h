/* can_dfu_app.h - application side of the bootloader (AMS_CAN_BOOT=1):
 * entering it, confirming a new image, firmware status and CLI over CAN.
 * Author: Mahad Faisal* (2026) */
#ifndef CAN_DFU_APP_H
#define CAN_DFU_APP_H
#include <stdbool.h>
#include <stdint.h>
#include "app/app.h"

#ifndef AMS_CAN_BOOT
#define AMS_CAN_BOOT 0
#endif
/* Images without the CLI: the USB port still answers `dfu`, `dfu id`, `help`. */
#ifndef AMS_DFU_SERIAL
#define AMS_DFU_SERIAL 0
#endif
#if AMS_DFU_SERIAL && (!AMS_CAN_BOOT || AMS_ENABLE_CLI)
#error "AMS_DFU_SERIAL is for bootloader images without the CLI"
#endif
#define CAN_DFU_CMD_ID 0x7E0u
#define CAN_DFU_CLI_ID 0x7E2u

/* CAN RX interrupt. */
void can_dfu_app_on_frame_isr(const uint8_t data[8]);
void can_link_on_frame_isr(const uint8_t data[8]);
/* Supervisor task: act on a request; confirm a healthy new image once. */
void can_dfu_app_poll(app_data_t *data);
/* CAN task: publish the firmware status about once per second. */
void can_link_publish(app_data_t *data);
/* CLI task: a command line that arrived over CAN, and its output. */
bool can_link_take_line(char out[CLI_LINESZ]);
int can_link_print(cli_device_t *cli, const char *line, uint32_t length);
/* AMS_DFU_SERIAL: start-up, USART3 interrupt, CAN task (10 Hz). */
void can_dfu_serial_init(void);
void can_dfu_serial_irq(void);
void can_dfu_serial_poll(app_data_t *data);
/* `dfu`, `dfu id` */
int can_dfu_cli(app_data_t *data, int argc, char *argv[]);
#endif
