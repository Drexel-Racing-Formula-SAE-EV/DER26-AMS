/*
 * boot_main.c - DER26 bootloader hardware layer (STM32F767, registers only).
 * IDENTICAL COPY in DER26-AMS and DER26-ECU; BOOT_BOARD selects the board.
 *
 * Updates arrive over the USB serial port (USART3, PD8/PD9, 115200,
 * faster while flashing) on both
 * boards and over CAN1 on the AMS. Polled, no interrupts; the outputs that
 * enable the car are held off. After every reset it listens for BOOT_WINDOW_MS
 * before starting the application, which is what makes a crashing application
 * recoverable without a debugger.
 * Author: Mahad Faisal* (2026)
 */
#include "stm32f767xx.h"
#include "boot_core.h"
#include "dfu_link.h"

#ifndef BOOT_BOARD
#error "BOOT_BOARD must be 1 (AMS) or 2 (ECU)"
#endif
#define BOOT_WINDOW_MS        300u
#define BOOT_SESSION_IDLE_MS  60000u
#define SERIAL_RING           1024u /* four whole blocks may wait during flash work */

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);

void Reset_Handler(void)
{
    const uint32_t *source = &_sidata;
    for(uint32_t *p = &_sdata; p < &_edata;) *p++ = *source++;
    for(uint32_t *p = &_sbss; p < &_ebss;) *p++ = 0u;
    (void)main();
    for(;;) { }
}

static void fault_handler(void)
{
    NVIC_SystemReset();
}

__attribute__((section(".isr_vector"), used))
static void (*const vectors[16])(void) = {
    (void (*)(void))&_estack, Reset_Handler,
    fault_handler, fault_handler, fault_handler, fault_handler, fault_handler,
    0, 0, 0, 0, fault_handler, fault_handler, 0, fault_handler, fault_handler};

static uint32_t s_cycles_per_ms = 16000u; /* HSI until clock_init() */
static bool s_reply_serial;

static uint32_t cycles(void) { return DWT->CYCCNT; }

/* Harmless when the watchdog is not running. */
static void feed(void) { IWDG->KR = 0xAAAAu; }

/* ---- flash ---------------------------------------------------------- */
#define FLASH_ERRORS (FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | \
                      FLASH_SR_PGPERR | FLASH_SR_ERSERR)

static bool flash_wait(void)
{
    while((FLASH->SR & FLASH_SR_BSY) != 0u)
    {
        feed();
    }
    const bool ok = (FLASH->SR & FLASH_ERRORS) == 0u;
    FLASH->SR = FLASH_ERRORS | FLASH_SR_EOP;
    return ok;
}

static void flash_unlock(void)
{
    if((FLASH->CR & FLASH_CR_LOCK) != 0u)
    {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xCDEF89ABu;
    }
    (void)flash_wait(); /* drop flags left by an earlier operation */
}

static bool flash_erase(uint32_t address, uint32_t length)
{
    /* nDBANK = 1: one bank, 32K x4 / 128K / 256K x7.
     * nDBANK = 0: two 1 MB banks of 16K x4 / 64K / 128K x7. */
    const bool dual = (FLASH->OPTCR & FLASH_OPTCR_nDBANK) == 0u;
    const uint32_t unit = dual ? 0x4000u : 0x8000u;
    uint32_t offset = address - DFU_BOOT_BASE;
    const uint32_t end = offset + length;
    if((address < DFU_LOG_BASE) || (end > 0x200000u))
    {
        return false; /* never the bootloader */
    }
    flash_unlock();
    while(offset < end)
    {
        const uint32_t bank = dual ? (offset & 0x100000u) : 0u;
        const uint32_t local = offset - bank;
        uint32_t sector, next;
        if(local < (4u * unit))      { sector = local / unit;               next = (sector + 1u) * unit; }
        else if(local < (8u * unit)) { sector = 4u;                         next = 8u * unit; }
        else                         { sector = 4u + (local / (8u * unit)); next = (sector - 3u) * 8u * unit; }
        if(bank != 0u)
        {
            sector += 16u; /* SNB: bank 2 sector 12 is coded 0b10000 */
        }
        if(!flash_wait())
        {
            return false;
        }
        FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos);
        FLASH->CR |= FLASH_CR_STRT;
        __DSB();
        const bool ok = flash_wait();
        FLASH->CR = 0u;
        if(!ok)
        {
            return false;
        }
        offset = bank + next;
    }
    return true;
}

static bool flash_program(uint32_t address, const uint32_t *words, uint32_t count)
{
    volatile uint32_t *target = (volatile uint32_t *)address;
    bool ok = (address >= DFU_LOG_BASE);
    flash_unlock();
    while(ok && (count-- != 0u))
    {
        ok = flash_wait();
        FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
        *target = *words;
        __DSB();
        ok = flash_wait() && ok && (*target == *words);
        target++;
        words++;
    }
    FLASH->CR = 0u;
    return ok;
}

static const uint8_t *flash_map(uint32_t address) { return (const uint8_t *)address; }

/* ---- CAN1, PD0/PD1, 1 Mbit/s ----------------------------------------- */
#if BOOT_BOARD == 1
static bool can_init(void)
{
    const uint32_t start = cycles();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    (void)RCC->APB1ENR;
    GPIOD->AFR[0] = (GPIOD->AFR[0] & ~0xFFu) | 0x99u;
    GPIOD->OSPEEDR |= 0xFu;
    GPIOD->MODER = (GPIOD->MODER & ~0xFu) | 0xAu;

    CAN1->MCR = CAN_MCR_INRQ;
    while((CAN1->MSR & CAN_MSR_INAK) == 0u)
    {
        if((cycles() - start) > (10u * s_cycles_per_ms)) return false;
    }
    /* 24 MHz / 3, 8 tq: 1 + 6 + 1 = 87.5 % sample point, SJW 1. */
    CAN1->BTR = ((6u - 1u) << CAN_BTR_TS1_Pos) | (3u - 1u);
    CAN1->FMR = CAN_FMR_FINIT | (14u << CAN_FMR_CAN2SB_Pos);
    CAN1->FM1R |= 1u;   /* list */
    CAN1->FS1R &= ~1u;  /* 16-bit */
    CAN1->FFA1R &= ~1u; /* FIFO 0 */
    CAN1->sFilterRegister[0].FR1 = (DFU_CAN_ID_CMD << 5) | (DFU_CAN_ID_DATA << 21);
    CAN1->sFilterRegister[0].FR2 = CAN1->sFilterRegister[0].FR1;
    CAN1->FA1R = 1u;
    CAN1->FMR = (14u << CAN_FMR_CAN2SB_Pos);
    /* Retransmit until acknowledged, recover from bus-off, FIFO order. */
    CAN1->MCR = CAN_MCR_ABOM | CAN_MCR_TXFP;
    return true; /* leaves init mode after 11 recessive bits */
}

static void can_reply(const uint8_t d[8])
{
    const uint32_t start = cycles();
    while((CAN1->TSR & CAN_TSR_TME0) == 0u)
    {
        feed();
        if((cycles() - start) > (20u * s_cycles_per_ms))
        {
            CAN1->TSR = CAN_TSR_ABRQ0;
            return;
        }
    }
    CAN1->sTxMailBox[0].TDTR = 8u;
    CAN1->sTxMailBox[0].TDLR = dfu_get32(d);
    CAN1->sTxMailBox[0].TDHR = dfu_get32(&d[4]);
    CAN1->sTxMailBox[0].TIR = (DFU_CAN_ID_REPLY << CAN_TI0R_STID_Pos) | CAN_TI0R_TXRQ;
}

static bool can_poll(uint32_t *id, uint8_t d[8])
{
    if((CAN1->RF0R & CAN_RF0R_FMP0) == 0u)
    {
        return false;
    }
    const uint32_t rir = CAN1->sFIFOMailBox[0].RIR;
    const uint32_t dlc = CAN1->sFIFOMailBox[0].RDTR & CAN_RDT0R_DLC;
    dfu_put32(d, CAN1->sFIFOMailBox[0].RDLR);
    dfu_put32(&d[4], CAN1->sFIFOMailBox[0].RDHR);
    CAN1->RF0R = CAN_RF0R_RFOM0;
    while((CAN1->RF0R & CAN_RF0R_RFOM0) != 0u) { }
    *id = rir >> CAN_RI0R_STID_Pos;
    return ((rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) == 0u) && (dlc == 8u);
}

#else
static bool can_init(void) { return false; }
static void can_reply(const uint8_t d[8]) { (void)d; }
static bool can_poll(uint32_t *id, uint8_t d[8]) { (void)id; (void)d; return false; }
#endif

/* ---- USB serial port: USART3 on PD8/PD9, received by DMA ------------- */
static uint8_t s_ring[SERIAL_RING];
static uint32_t s_ring_tail;
static dfu_link_rx_t s_link;
static uint32_t s_pclk1;
static uint32_t s_baud = DFU_BAUD_DEFAULT;

static void serial_baud(uint32_t baud)
{
    const uint32_t start = cycles();
    /* let the last reply finish at the old speed */
    while(((USART3->ISR & USART_ISR_TC) == 0u) && ((cycles() - start) < (5u * s_cycles_per_ms))) { }
    USART3->CR1 &= ~USART_CR1_UE;
    USART3->BRR = (s_pclk1 + (baud / 2u)) / baud;
    USART3->CR1 |= USART_CR1_UE;
    s_link.have = 0u;
    s_baud = baud;
}

static void serial_init(uint32_t pclk1)
{
    s_pclk1 = pclk1;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    (void)RCC->APB1ENR;
    GPIOD->AFR[1] = (GPIOD->AFR[1] & ~0xFFu) | 0x77u;
    GPIOD->PUPDR = (GPIOD->PUPDR & ~(0xFu << 16)) | (0x4u << 16); /* RX pull-up */
    GPIOD->MODER = (GPIOD->MODER & ~(0xFu << 16)) | (0xAu << 16);
    DMA1_Stream1->PAR = (uint32_t)&USART3->RDR;
    DMA1_Stream1->M0AR = (uint32_t)s_ring;
    DMA1_Stream1->NDTR = SERIAL_RING;
    DMA1_Stream1->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_EN;
    USART3->BRR = (pclk1 + (DFU_BAUD_DEFAULT / 2u)) / DFU_BAUD_DEFAULT;
    USART3->CR3 = USART_CR3_DMAR | USART_CR3_OVRDIS;
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

static void serial_reply(const uint8_t d[8])
{
    uint8_t frame[8u + DFU_LINK_OVERHEAD];
    const size_t size = dfu_link_pack(frame, DFU_LINK_REPLY, d, 8u);
    for(size_t i = 0u; i < size; i++)
    {
        const uint32_t start = cycles();
        while((USART3->ISR & USART_ISR_TXE) == 0u)
        {
            feed();
            if((cycles() - start) > (2u * s_cycles_per_ms)) return;
        }
        USART3->TDR = frame[i];
    }
}

static bool serial_poll(void)
{
    while(s_ring_tail != ((SERIAL_RING - DMA1_Stream1->NDTR) % SERIAL_RING))
    {
        const uint8_t byte = s_ring[s_ring_tail];
        s_ring_tail = (s_ring_tail + 1u) % SERIAL_RING;
        if(dfu_link_feed(&s_link, byte))
        {
            return true;
        }
    }
    return false;
}

static void reply_out(const uint8_t d[8])
{
    if(s_reply_serial) serial_reply(d);
    else can_reply(d);
}

/* ---- start-up --------------------------------------------------------- */
/* 96 MHz core, 24 MHz APB1. Uses the crystal, or HSI if it does not start
 * (then the serial port still works but CAN is too inaccurate to join). */
static bool clock_init(uint32_t *pclk1)
{
    uint32_t start = cycles();
    bool crystal = true;
    RCC->CR |= RCC_CR_HSEON;
    while((RCC->CR & RCC_CR_HSERDY) == 0u)
    {
        if((cycles() - start) > (100u * s_cycles_per_ms))
        {
            crystal = false;
            break;
        }
    }
    RCC->PLLCFGR = (crystal ? (RCC_PLLCFGR_PLLSRC_HSE | 4u) : 8u) | /* 2 MHz in */
                   (96u << RCC_PLLCFGR_PLLN_Pos) | (4u << RCC_PLLCFGR_PLLQ_Pos) |
                   (2u << RCC_PLLCFGR_PLLR_Pos);
    RCC->CR |= RCC_CR_PLLON;
    start = cycles();
    while((RCC->CR & RCC_CR_PLLRDY) == 0u)
    {
        if((cycles() - start) > (10u * s_cycles_per_ms))
        {
            *pclk1 = 16000000u;
            return false;
        }
    }
    FLASH->ACR = FLASH_ACR_LATENCY_3WS;
    while((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_3WS) { }
    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }
    s_cycles_per_ms = 96000u;
    *pclk1 = 24000000u;
    SCB_EnableICache();
    return crystal;
}

/* An application that has not proven itself must not be able to hang: the
 * longest watchdog period runs until it configures its own. */
static void start_watchdog(void)
{
    const uint32_t start = cycles();
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 6u;
    IWDG->RLR = 4095u; /* about 32 s */
    while((IWDG->SR != 0u) && ((cycles() - start) < (100u * s_cycles_per_ms))) { }
    feed();
}

__attribute__((noreturn)) static void start_application(void)
{
    const uint32_t *app = (const uint32_t *)DFU_APP_VECTORS;
    /* Hand over the chip as after reset, except the held outputs. */
    FLASH->CR = FLASH_CR_LOCK;
    DMA1_Stream1->CR = 0u;
    RCC->APB1RSTR = RCC_APB1RSTR_CAN1RST | RCC_APB1RSTR_USART3RST;
    RCC->AHB1RSTR = RCC_AHB1RSTR_DMA1RST;
    (void)RCC->AHB1RSTR;
    RCC->APB1RSTR = 0u;
    RCC->AHB1RSTR = 0u;
    RCC->APB1ENR &= ~(RCC_APB1ENR_CAN1EN | RCC_APB1ENR_USART3EN);
    RCC->AHB1ENR &= ~RCC_AHB1ENR_DMA1EN;
    SCB_DisableICache();
    RCC->CFGR &= ~RCC_CFGR_SW;
    while((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) { }
    RCC->CFGR = 0u;
    RCC->CR &= ~RCC_CR_PLLON;
    while((RCC->CR & RCC_CR_PLLRDY) != 0u) { }
    RCC->PLLCFGR = 0x24003010u; /* reset value */
    RCC->CR &= ~RCC_CR_HSEON;
    FLASH->ACR = 0u;
    /* RCC->CSR reset flags stay set for the application. */
    SCB->VTOR = DFU_APP_VECTORS;
    __DSB();
    __ISB();
    __asm volatile("msr msp, %0\n bx %1" : : "r"(app[0]), "r"(app[1]));
    __builtin_unreachable();
}

static void hold_outputs_off(void)
{
#if BOOT_BOARD == 1
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    (void)RCC->AHB1ENR;
    GPIOE->BSRR = 1u << 16u; /* BMS_OK = PE0 */
    GPIOE->MODER = (GPIOE->MODER & ~3u) | 1u;
#else
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOFEN;
    (void)RCC->AHB1ENR;
    GPIOA->BSRR = ((1u << 5) | (1u << 7)) << 16u;   /* Firmware_OK, Cascadia_ON */
    GPIOF->BSRR = ((1u << 10) | (1u << 13)) << 16u; /* MTR_EN, buzzer */
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 10) | (3u << 14))) | (1u << 10) | (1u << 14);
    GPIOF->MODER = (GPIOF->MODER & ~((3u << 20) | (3u << 26))) | (1u << 20) | (1u << 26);
#endif
}

static const boot_io_t io = {flash_erase, flash_program, flash_map, reply_out};
static boot_core_t core;

static void on_link_frame(void)
{
    uint8_t *const payload = &s_link.buffer[3];
    s_reply_serial = true;
    if((s_link.buffer[1] == DFU_LINK_CMD) && (s_link.buffer[2] == 8u))
    {
        if(((payload[0] == DFU_CMD_ENTER) || (payload[0] == DFU_CMD_RESCUE)) &&
           (payload[4] == DFU_BOARD_ANY))
        {
            payload[4] = BOOT_BOARD; /* the cable already picks the board */
        }
        if((payload[0] == DFU_CMD_BAUD) && core.session)
        {
            const uint32_t baud = dfu_get32(&payload[4]);
            const bool ok = (baud >= DFU_BAUD_DEFAULT) && (baud <= DFU_BAUD_MAX) &&
                            (baud <= (s_pclk1 / 16u));
            uint8_t answer[8] = {DFU_CMD_BAUD | 0x80u, 0u, 0u, ok ? DFU_OK : DFU_ERR_SIZE};
            serial_reply(answer);
            if(ok) serial_baud(baud);
            return;
        }
        boot_core_on_frame(&core, DFU_CAN_ID_CMD, payload);
    }
    else if((s_link.buffer[1] == DFU_LINK_WRITE) && (s_link.buffer[2] == (8u + DFU_BLOCK_SIZE)))
    {
        boot_core_on_write(&core, payload, &payload[8]);
    }
}

int main(void)
{
    volatile uint32_t *const request = (volatile uint32_t *)DFU_REQUEST_ADDR;
    uint32_t id;
    uint32_t pclk1 = 16000000u;
    uint8_t data[8];

    hold_outputs_off();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    const bool requested = (request[0] == DFU_REQUEST_MAGIC) && (request[1] == ~DFU_REQUEST_MAGIC);
    const bool clean = (request[0] == DFU_CLEAN_MAGIC) && (request[1] == ~DFU_CLEAN_MAGIC);
    request[0] = 0u;
    request[1] = 0u;
    /* The application clears these flags when it starts, so they describe how
     * it last ended. A power-up, a reset button, a restart on purpose or one by
     * the debugger is not a crash. */
    const uint32_t cause = RCC->CSR;
    const bool debugger = (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0u;
    const bool crashed = !requested && !clean && !debugger && ((cause & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) == 0u) &&
                         ((cause & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_SFTRSTF |
                                    RCC_CSR_LPWRRSTF)) != 0u);

    volatile uint32_t *const start = (volatile uint32_t *)DFU_START_ADDR;
    const uint32_t early = !crashed ? 0u : dfu_start_valid() ? (start[0] + 1u) : 1u;
    start[0] = early;
    start[1] = ~early;
    start[2] = DFU_BOOT_VERSION;

    boot_core_init(&core, &io, BOOT_BOARD);
    core.early_crashes = early;
    core.reset_flags = (uint8_t)(cause >> 24);
    const bool can_ok = clock_init(&pclk1) && can_init();
    serial_init(pclk1);
    uint32_t last = cycles();
    uint32_t idle_ms = 0u;
    bool stay = requested;
    for(;;)
    {
        bool heard = false;
        feed();
        if(can_ok && can_poll(&id, data))
        {
            s_reply_serial = false;
            boot_core_on_frame(&core, id, data);
            heard = true;
        }
        if(serial_poll())
        {
            on_link_frame();
            heard = true;
        }
        if(heard && (core.session || stay))
        {
            stay = true;
            idle_ms = 0u;
            last = cycles();
        }
        while((cycles() - last) >= s_cycles_per_ms)
        {
            last += s_cycles_per_ms;
            idle_ms++;
        }
        if((s_baud != DFU_BAUD_DEFAULT) && (idle_ms >= DFU_BAUD_IDLE_MS))
        {
            serial_baud(DFU_BAUD_DEFAULT); /* the PC could not follow, or left */
        }
        if(core.run_requested || (idle_ms >= (stay ? BOOT_SESSION_IDLE_MS : BOOT_WINDOW_MS)))
        {
            if(core.run_requested || stay)
            {
                /* Let the reply out, then come back through a clean reset. */
                const uint32_t start = cycles();
                while((cycles() - start) < (5u * s_cycles_per_ms)) { }
                dfu_mark_clean_restart();
                __DSB();
                NVIC_SystemReset();
            }
            if(boot_core_select(&core, crashed))
            {
                if(!boot_core_app_confirmed(&core))
                {
                    start_watchdog();
                }
                start_application();
            }
            idle_ms = 0u; /* nothing to run: keep listening */
        }
    }
}
