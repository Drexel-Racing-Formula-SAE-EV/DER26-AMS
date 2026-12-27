/* The CAN/USB update service is tested in can_dfu/. Tests of the rest of the
 * application link these empty entry points unless they build the real one.
 * Author: Mahad Faisal* (2026) */
#include "app/update/can_dfu_app.h"

__attribute__((weak)) void can_dfu_app_poll(app_data_t *data) { (void)data; }
__attribute__((weak)) void can_dfu_app_on_frame_isr(const uint8_t data[8]) { (void)data; }
__attribute__((weak)) void can_dfu_serial_poll(app_data_t *data) { (void)data; }
__attribute__((weak)) int can_dfu_cli(app_data_t *data, int argc, char *argv[])
{
    (void)data; (void)argc; (void)argv;
    return 0;
}
