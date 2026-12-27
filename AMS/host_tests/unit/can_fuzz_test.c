/* can_fuzz_test.c - random CAN frames into the AMS message readers, built with
 * the address and undefined-behaviour checkers. Real code: the receive
 * interrupt, the queue, the reader in the CAN task, and the two bootloader
 * messages (the command and the CLI line). The random numbers start from a
 * fixed seed, so a failure repeats: can_fuzz_test [seed] [seconds]
 * Author: Mahad Faisal* (2026) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "app/app.h"
#include "logic/faults/ams_safety.h"

#define CHECK(x) do { if(!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s (seed %u, frame %lu)\n", __FILE__, __LINE__, #x, seed, frames); exit(1); \
} } while(0)

app_data_t app;
static CAN_HandleTypeDef hcan;
static CAN_TypeDef regs;
static uint32_t tick;
static unsigned seed = 1u;
static unsigned long frames;
static CAN_RxHeaderTypeDef next_header;
static uint8_t next_data[8];
static bool next_ok;

uint32_t osKernelGetTickCount(void) { return tick; }
uint32_t HAL_GetTick(void) { return tick; }
uint32_t ams_safety_tick_now(void) { return tick; }
void ams_safety_force_bms_low(void) {}
void set_bms(bool state) { CHECK(!state); }
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) { (void)port; (void)pin; (void)state; }
void ams_fault_log_event(ams_fault_log_event_t event, uint16_t detail, uint32_t a, uint32_t b)
{ (void)event; (void)detail; (void)a; (void)b; }
void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo, CAN_RxHeaderTypeDef *header,
                                       uint8_t data[])
{
    CHECK((can == &hcan) && (fifo == CAN_RX_FIFO0));
    if(!next_ok) return HAL_ERROR;
    *header = next_header;
    memcpy(data, next_data, 8u);
    return HAL_OK;
}

#include "drivers/can/canbus.c"
#include "drivers/can/canbus_tx.c"
#include "drivers/can/canbus_rx.c"
void task_wake_isr(TaskHandle_t task) { (void)task; }
#include "drivers/can/canbus_errors.c"

/* The bootloader command restarts the chip: here it only counts. */
static uint32_t restarts;
#undef __DMB
#undef NVIC_SystemReset
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#define __DSB() ((void)0)
#define __DMB() ((void)0)
#define NVIC_SystemReset() ((void)0)
#define SCB_CleanDCache_by_Addr(address, size) ((void)0)
#define SCB_InvalidateDCache_by_Addr(address, size) ((void)0)
#include "shared/boot/dfu_shared.h"
#define enter_bootloader enter_bootloader_on_the_chip
#define can_dfu_app_on_frame_isr on_frame_with_restart
#include "app/update/can_dfu_app.c"
#undef enter_bootloader
#undef can_dfu_app_on_frame_isr
void can_dfu_app_on_frame_isr(const uint8_t d[8])
{
    if((d[0] == DFU_CMD_RESCUE) && (d[1] == 'D') && (d[2] == 'F') && (d[3] == 'U') && (d[4] == DFU_BOARD_AMS))
    {
        restarts++;
        return;
    }
    on_frame_with_restart(d);
}

static uint32_t rnd(uint32_t n)
{
    static uint64_t s;
    if(s == 0u) s = 0x9E3779B97F4A7C15u * (seed + 1u);
    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
    return (uint32_t)(s >> 32) % n;
}

static const uint32_t known[] = {
    CAN_ID_ECU_FEEDBACK, CAN_DFU_CMD_ID, CAN_DFU_CLI_ID,
#if AMS_ENABLE_MISSION_CAN
    AMS_MISSION_CAN_REQUEST_ID,
#endif
};

static void random_frame(void)
{
    static const uint8_t edge[] = {0u, 1u, 0x7Fu, 0x80u, 0xFEu, 0xFFu};
    memset(&next_header, 0, sizeof(next_header));
    next_ok = rnd(200u) != 0u;
    next_header.RTR = (rnd(20u) == 0u) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    next_header.IDE = (rnd(4u) == 0u) ? CAN_ID_EXT : CAN_ID_STD;
    next_header.StdId = (rnd(2u) == 0u) ? known[rnd(sizeof(known) / sizeof(known[0]))] : rnd(0x800u);
    next_header.ExtId = (rnd(2u) == 0u) ? CHARGER_RX_ID : rnd(0x20000000u);
    next_header.DLC = (rnd(2u) == 0u) ? 8u : rnd(9u);
    for(unsigned i = 0u; i < 8u; i++)
    {
        const uint32_t kind = rnd(4u);
        next_data[i] = (uint8_t)((kind == 0u) ? edge[rnd(sizeof(edge))] : (kind == 1u) ? (32u + rnd(95u)) : rnd(256u));
    }
    if((next_header.StdId == CAN_DFU_CMD_ID) && (rnd(2u) == 0u))
    {
        memcpy(&next_data[1], "DFU", 3u);
        next_data[4] = (uint8_t)rnd(3u);
        next_data[0] = (uint8_t)rnd(12u);
    }
    if((next_header.StdId == CAN_DFU_CLI_ID) && (rnd(8u) != 0u))
    {
        static uint32_t index; /* mostly in order, so that long lines happen */
        index = (rnd(30u) == 0u) ? 0u : ((index + 1u) & 31u);
        next_data[0] = (uint8_t)(index | (rnd(4u) << 5) | ((rnd(25u) == 0u) ? 0x80u : 0u));
        for(unsigned i = 1u; i < 8u; i++) next_data[i] = (uint8_t)(32u + rnd(95u));
        next_header.DLC = 8u;
    }
}

int main(int argc, char **argv)
{
    if(argc > 1) seed = (unsigned)strtoul(argv[1], NULL, 0);
    const double seconds = (argc > 2) ? atof(argv[2]) : 0.0;
    canbus_device_t *const dev = &app.board.canbus;
    hcan.Instance = &regs;
    dev->hcan = &hcan;
    const clock_t start = clock();
    uint32_t lines = 0u, taken = 0u;
    while((frames < 2000000ul) || (((double)(clock() - start) / CLOCKS_PER_SEC) < seconds))
    {
        for(uint32_t burst = rnd(2u * CANBUS_RX_QUEUE_DEPTH) + 1u; burst != 0u; burst--)
        {
            random_frame();
            frames++;
            tick += rnd(40u);
            HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
        }
        CHECK(canbus_rx_queue_count(dev) < CANBUS_RX_QUEUE_DEPTH);
        app.state = (state_t)rnd((uint32_t)STATE_ERROR + 1u);
        taken += canbus_process_rx_queue(dev, &app, rnd(2u) ? 1000u : rnd(CANBUS_RX_QUEUE_DEPTH));
        CHECK(dev->rx_packet.dlc <= 8u);
        char line[CLI_LINESZ];
        if((rnd(3u) == 0u) && can_link_take_line(line))
        {
            CHECK(memchr(line, 0, sizeof(line)) != NULL);
            CHECK(line[0] != '\0');
            lines++;
        }
    }
    CHECK((taken > 1000u) && (lines > 10u) && (restarts > 0u));
#if !AMS_CHARGER_ONLY_BUILD
    CHECK(dev->rx_feedback_count > 1000u);
#endif
    CHECK(app.board.charger.last_rx_tick != 0u);
    printf("PASS CAN fuzz: %lu random frames, seed %u, %.0f s; %u read by the task, %u CLI lines, %u restarts asked\n",
           frames, seed, (double)(clock() - start) / CLOCKS_PER_SEC, (unsigned)taken, (unsigned)lines, (unsigned)restarts);
    return 0;
}
