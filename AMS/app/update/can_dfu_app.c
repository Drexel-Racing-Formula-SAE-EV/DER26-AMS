/* can_dfu_app.c - see can_dfu_app.h and AMS/shared/boot/dfu_shared.h.
 * Author: Mahad Faisal* (2026) */
#include "app/update/can_dfu_app.h"
#include "shared/diag/task_wait.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#if AMS_CAN_BOOT
#include "main.h"
#include "app/cli.h"
#include "logic/faults/ams_safety.h"
#include "shared/boot/dfu_shared.h"

_Static_assert(CAN_DFU_CMD_ID == DFU_CAN_ID_CMD, "DFU command id");
_Static_assert(CAN_DFU_CLI_ID == DFU_CAN_ID_CLI_IN, "CLI id");

/* A new image is healthy once the supervisor has run this long with every
 * task heartbeat good and frames acknowledged on CAN. BMS_OK is deliberately
 * not part of it: a low cell must not roll back firmware. */
#define CAN_DFU_HEALTHY_MS          5000u
#define CAN_DFU_HEALTHY_TX_FRAMES   20u

static volatile bool s_request;
/* Entering the bootloader opens the AIRs, so CAN requests are ignored while the
 * pack carries current. Refreshed by the supervisor; a stale answer (stuck
 * tasks) does not block a rescue. */
#define CAN_DFU_MAX_CURRENT_A       5.0f
#define CAN_DFU_LOADED_STALE_MS     1000u
static volatile bool s_loaded;
static volatile uint32_t s_loaded_tick;

static bool pack_loaded(void)
{
    return s_loaded && ((uint32_t)(ams_safety_tick_now() - s_loaded_tick) < CAN_DFU_LOADED_STALE_MS);
}


static void enter_bootloader(void)
{
    volatile uint32_t *const request = (volatile uint32_t *)DFU_REQUEST_ADDR;
    ams_safety_force_bms_low();
    __disable_irq();
    request[0] = DFU_REQUEST_MAGIC;
    request[1] = ~DFU_REQUEST_MAGIC;
    SCB_CleanDCache_by_Addr((uint32_t *)DFU_REQUEST_ADDR, 32);
    __DSB();
    NVIC_SystemReset();
}

void can_dfu_app_on_frame_isr(const uint8_t d[8])
{
    if((d[1] != 'D') || (d[2] != 'F') || (d[3] != 'U') || (d[4] != DFU_BOARD_AMS))
    {
        return;
    }
    if(pack_loaded())
    {
        return;
    }
    if(d[0] == DFU_CMD_ENTER)
    {
        s_request = true;
    }
    else if(d[0] == DFU_CMD_RESCUE)
    {
        enter_bootloader(); /* from here: the tasks may be stuck */
    }
}

static void confirm_image(void)
{
    volatile uint32_t *const confirm = (volatile uint32_t *)(DFU_APP_SLOT + DFU_CONFIRM_OFFSET);
    if(*confirm == 0u)
    {
        return;
    }
    /* One word, once per update (about 16 us of flash stall). */
    __disable_irq();
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
                FLASH_SR_PGPERR | FLASH_SR_ERSERR;
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
    *confirm = 0u;
    __DSB();
    while((FLASH->SR & FLASH_SR_BSY) != 0u) { }
    FLASH->CR = FLASH_CR_LOCK;
    SCB_InvalidateDCache_by_Addr((uint32_t *)(DFU_APP_SLOT + DFU_CONFIRM_OFFSET), 32);
    __enable_irq();
}

void can_dfu_app_poll(app_data_t *data)
{
    static bool s_confirm_done;
    static bool s_healthy_marked;
    if(!AMS_ENABLE_IWDG) IWDG->KR = 0xAAAAu; /* started by the bootloader for a new image */
    s_loaded_tick = ams_safety_tick_now();
    s_loaded = data->current_valid && (fabsf(data->current) > CAN_DFU_MAX_CURRENT_A);
    if(s_request)
    {
        enter_bootloader();
    }
    if(!s_healthy_marked &&
       ((uint32_t)(ams_safety_tick_now() - data->heartbeat.boot_tick) >= DFU_EARLY_CRASH_MS))
    {
        dfu_mark_healthy();
        SCB_CleanDCache_by_Addr((uint32_t *)DFU_REQUEST_ADDR, 32);
        s_healthy_marked = true;
    }
    if(!s_confirm_done &&
       ((uint32_t)(ams_safety_tick_now() - data->heartbeat.boot_tick) >= CAN_DFU_HEALTHY_MS) &&
       !data->task_heartbeat_fault && (data->heartbeat.safety_stale_mask == 0u) &&
       (data->board.canbus.tx_complete_count >= CAN_DFU_HEALTHY_TX_FRAMES))
    {
        confirm_image();
        s_confirm_done = true;
    }
}

/* ---- firmware status and CLI over CAN --------------------------------- */
#define FW_STATUS_PERIOD_MS 1000u
#define LINE_REPEAT_MS      5000u /* the ECU repeats a line it got no answer to */
#define PRINT_TIMEOUT_MS    250u

static uint32_t app_crc(void)
{
    return ((const dfu_header_t *)DFU_APP_SLOT)->payload_crc;
}

static bool app_confirmed(void)
{
    return *(const volatile uint32_t *)(DFU_APP_SLOT + DFU_CONFIRM_OFFSET) == 0u;
}

void can_link_publish(app_data_t *data)
{
    static uint32_t last;
    static bool started;
    const uint32_t now = osKernelGetTickCount();
    if(started && ((uint32_t)(now - last) < FW_STATUS_PERIOD_MS))
    {
        return;
    }
    started = true;
    last = now;
    /* The log only changes in the bootloader: read it once. */
    static const dfu_log_entry_t *s_log;
    static bool s_log_read;
    if(!s_log_read)
    {
        s_log = dfu_log_last((const uint8_t *)DFU_LOG_BASE, NULL);
        s_log_read = true;
    }
    uint8_t d[8] = {(uint8_t)(dfu_running_boot_version() | (DFU_CAN_CONTRACT << 4))};
    if(app_confirmed()) d[1] |= DFU_FW_CONFIRMED;
    if(*(const uint32_t *)DFU_BACKUP_SLOT == DFU_IMAGE_MAGIC) d[1] |= DFU_FW_BACKUP;
    if(AMS_ENABLE_CLI) d[1] |= DFU_FW_CLI;
    if(AMS_ENABLE_SERVICE_CLI) d[1] |= DFU_FW_CLI_FULL;
    if(s_log != NULL)
    {
        d[1] |= (uint8_t)(s_log->event << 4);
        d[2] = (uint8_t)s_log->sequence;
        d[3] = (uint8_t)(s_log->sequence >> 8);
    }
    dfu_put32(&d[4], app_crc());
    (void)canbus_tx_aux(&data->board.canbus, DFU_CAN_ID_FW, d);
}

#if AMS_ENABLE_CLI
static struct
{
    char text[CLI_LINESZ];
    uint32_t used;
    uint32_t next;       /* expected frame index */
    volatile bool ready;
    uint8_t last_id;     /* 0xFF: none yet */
    uint32_t last_tick;
} s_line = {.last_id = 0xFFu};

void can_link_on_frame_isr(const uint8_t d[8])
{
    extern app_data_t app;
    const uint32_t index = d[0] & 31u;
    const uint8_t id = (d[0] >> 5) & 3u;
    const uint32_t now = osKernelGetTickCount();
    if(s_line.ready)
    {
        return;
    }
    if(index == 0u)
    {
        s_line.used = 0u;
        s_line.next = 0u;
    }
    if(index != s_line.next)
    {
        return; /* repeated or out of order: the ECU sends the line again */
    }
    s_line.next++;
    for(uint32_t i = 1u; (i < 8u) && (d[i] != 0u); i++)
    {
        if((d[i] < 32u) || (d[i] > 126u) || (s_line.used >= (CLI_LINESZ - 1u)))
        {
            s_line.next = 0u;
            return;
        }
        s_line.text[s_line.used++] = (char)d[i];
    }
    if((d[0] & 0x80u) == 0u)
    {
        return;
    }
    s_line.text[s_line.used] = '\0';
    s_line.next = 0u;
    if((id == s_line.last_id) && ((uint32_t)(now - s_line.last_tick) < LINE_REPEAT_MS))
    {
        return; /* already accepted; only the answer got lost */
    }
    s_line.last_id = id;
    s_line.last_tick = now;
    if(cli_stop_line(s_line.text))
    {
        /* As on the serial port: STOP must not queue behind a long report. */
        app.board.cli.stop_requested = true;
        app.board.cli.report_cancel = true;
    }
    s_line.ready = (s_line.used != 0u);
    task_wake_isr(app.cli_task);
}

bool can_link_take_line(char out[CLI_LINESZ])
{
    if(!s_line.ready)
    {
        return false;
    }
    memcpy(out, s_line.text, CLI_LINESZ);
    s_line.ready = false;
    return true;
}

int can_link_print(cli_device_t *cli, const char *line, uint32_t length)
{
    static uint8_t s_sequence;
    extern app_data_t app;
    const uint32_t start = osKernelGetTickCount();
    uint32_t sent = 0u;
    uint32_t frames = 0u;
    while(sent <= length)
    {
        uint8_t d[8] = {s_sequence};
        for(uint32_t i = 1u; (i < 8u) && (sent <= length); i++, sent++)
        {
            d[i] = (sent < length) ? (uint8_t)line[sent] : (uint8_t)'\n';
        }
        while(!canbus_tx_aux(&app.board.canbus, DFU_CAN_ID_CLI_OUT, d))
        {
            if(cli->report_cancel || ((uint32_t)(osKernelGetTickCount() - start) > PRINT_TIMEOUT_MS))
            {
                cli->report_cancel = true; /* nobody is acknowledging */
                return HAL_TIMEOUT;
            }
            osDelay(1u);
        }
        s_sequence++;
        frames++;
    }
    osDelay(frames); /* about 7 KB/s: the ECU's serial port drains 11 KB/s */
    return HAL_OK;
}
#else
void can_link_on_frame_isr(const uint8_t data[8]) { (void)data; }
#endif

int can_dfu_cli(app_data_t *data, int argc, char *argv[])
{
    if(AMS_ENABLE_CLI)
    {
        static char line[CLI_LINESZ];
        cli_device_t *const cli = &data->board.cli;
        if((argc == 2) && !strcmp(argv[1], "id"))
        {
            const dfu_header_t *const h = (const dfu_header_t *)DFU_APP_SLOT;
            const dfu_log_entry_t *const last = dfu_log_last((const uint8_t *)DFU_LOG_BASE, NULL);
            snprintf(line, sizeof(line), "DFU-ID board:1 boot:%u crc:%08lX confirmed:%u version:%.35s",
                     (unsigned)dfu_running_boot_version(), (unsigned long)app_crc(),
                     (unsigned)app_confirmed(), h->version);
            (void)cli_printline(cli, line);
            snprintf(line, sizeof(line), "last update: %s",
                     dfu_event_str((last != NULL) ? last->event : 0u));
            return cli_printline(cli, line);
        }
        if(argc == 1)
        {
            /* Entering the bootloader opens the AIRs. */
            if(data->current_valid && (fabsf(data->current) > CAN_DFU_MAX_CURRENT_A))
            {
                (void)cli_printline(cli, "Refused: pack current is above 5 A");
                return CLI_RESULT_REFUSED;
            }
            (void)cli_printline(cli, "DFU-ENTER: BMS_OK low, restarting into the bootloader (60 s)");
            osDelay(50u);
            s_request = true;
            return HAL_OK;
        }
        (void)cli_printline(cli, "Usage: dfu | dfu id");
    }
    else
    {
        (void)data; (void)argc; (void)argv;
    }
    return -1;
}

#if AMS_DFU_SERIAL
/* ---- flash-only serial port: USART3, PD8/PD9, 115200 ------------------- */
static struct
{
    char rx[32];
    uint32_t used;
    bool overflow;
    volatile bool ready;      /* line for the task; the interrupt keeps off */
    char tx[256];
    uint32_t tx_length;
    volatile uint32_t tx_next;
    bool enter;
} s_serial;

void can_dfu_serial_init(void)
{
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    GPIO_InitTypeDef pin = {0};
    pin.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_PULLUP; /* idle, not floating, without a cable */
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    pin.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOD, &pin);
    USART3->CR1 = 0u;
    USART3->BRR = (HAL_RCC_GetPCLK1Freq() + (DFU_BAUD_DEFAULT / 2u)) / DFU_BAUD_DEFAULT;
    USART3->CR3 = USART_CR3_OVRDIS;
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    HAL_NVIC_SetPriority(USART3_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
}

void can_dfu_serial_irq(void)
{
    const uint32_t status = USART3->ISR;
    if((status & USART_ISR_RXNE) != 0u)
    {
        const uint8_t c = (uint8_t)USART3->RDR;
        USART3->ICR = USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF;
        if(s_serial.ready)
        {
            /* the task has not taken the previous line yet */
        }
        else if((c == '\r') || (c == '\n'))
        {
            s_serial.rx[s_serial.used] = '\0';
            s_serial.ready = (s_serial.used != 0u) && !s_serial.overflow;
            if(!s_serial.ready) s_serial.used = 0u;
            s_serial.overflow = false;
        }
        else if((c == 8u) || (c == 127u))
        {
            if(s_serial.used != 0u) s_serial.used--;
        }
        else if((c < 32u) || (c > 126u) || (s_serial.used >= (sizeof(s_serial.rx) - 1u)))
        {
            s_serial.overflow = true;
        }
        else
        {
            s_serial.rx[s_serial.used++] = (char)c;
        }
    }
    if(((USART3->CR1 & USART_CR1_TXEIE) != 0u) && ((status & USART_ISR_TXE) != 0u))
    {
        if(s_serial.tx_next < s_serial.tx_length)
        {
            USART3->TDR = (uint8_t)s_serial.tx[s_serial.tx_next++];
        }
        else
        {
            USART3->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

void can_dfu_serial_poll(app_data_t *data)
{
    int n;
    if((USART3->CR1 & USART_CR1_TXEIE) != 0u)
    {
        return; /* still answering */
    }
    if(s_serial.enter)
    {
        s_request = true; /* the answer is out: the supervisor restarts us */
        return;
    }
    if(!s_serial.ready)
    {
        return;
    }
    if(!strcmp(s_serial.rx, "dfu id"))
    {
        const dfu_log_entry_t *const last = dfu_log_last((const uint8_t *)DFU_LOG_BASE, NULL);
        n = snprintf(s_serial.tx, sizeof(s_serial.tx),
                     "DFU-ID board:1 boot:%u crc:%08lX confirmed:%u version:%.35s\r\nlast update: %s\r\n",
                     (unsigned)dfu_running_boot_version(), (unsigned long)app_crc(), (unsigned)app_confirmed(),
                     ((const dfu_header_t *)DFU_APP_SLOT)->version,
                     dfu_event_str((last != NULL) ? last->event : 0u));
    }
    else if(!strcmp(s_serial.rx, "dfu"))
    {
        /* Entering the bootloader opens the AIRs. */
        s_serial.enter = !(data->current_valid && (fabsf(data->current) > CAN_DFU_MAX_CURRENT_A));
        n = snprintf(s_serial.tx, sizeof(s_serial.tx), "%s\r\n", s_serial.enter ?
                     "DFU-ENTER: BMS_OK low, restarting into the bootloader (60 s)" :
                     "Refused: pack current is above 5 A");
    }
    else
    {
        n = snprintf(s_serial.tx, sizeof(s_serial.tx),
                     "AMS flash port: `dfu id` = firmware and last update, `dfu` = bootloader.\r\n"
                     "For AMS data use the ECU: `ams why`, `ams`, `ams fw`.\r\n");
    }
    s_serial.tx_length = (n < (int)sizeof(s_serial.tx)) ? (uint32_t)n : (sizeof(s_serial.tx) - 1u);
    s_serial.tx_next = 0u;
    s_serial.used = 0u;
    __DMB();
    s_serial.ready = false;
    taskENTER_CRITICAL();
    USART3->CR1 |= USART_CR1_TXEIE;
    taskEXIT_CRITICAL();
}
#endif
#else
#include "app/cli.h"
void can_dfu_app_on_frame_isr(const uint8_t data[8]) { (void)data; }
void can_dfu_app_poll(app_data_t *data) { (void)data; }
int can_dfu_cli(app_data_t *data, int argc, char *argv[])
{
    const bool id = (argc == 2) && !strcmp(argv[1], "id");
    (void)cli_printline(&data->board.cli, id ?
        "DFU-ID board:1 boot:0 crc:00000000 confirmed:1 version:no bootloader" :
        "No bootloader in this build: install AMS-first-install.bin once by ST-LINK");
    return id ? HAL_OK : CLI_RESULT_UNAVAILABLE;
}
#endif
