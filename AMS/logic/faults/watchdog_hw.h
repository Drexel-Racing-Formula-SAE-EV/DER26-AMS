/*
 * watchdog_hw.h
 * Author: Mahad Faisal* (2026)
 *
 * The registers of the independent watchdog, for ams_watchdog.c, which includes it
 * after its other headers. The PC tests have their own version in host_tests/standin/.
 */
#ifndef WATCHDOG_HW_H
#define WATCHDOG_HW_H

static enum
{
    IWDG_START_IDLE,
    IWDG_START_WAIT_CLOCK,
    IWDG_START_WAIT_UPDATE,
} g_iwdg_start_phase;

static inline bool watchdog_hw_start_begun(void)
{
    return g_iwdg_start_phase != IWDG_START_IDLE;
}

static bool watchdog_start_hw(void)
{
    if(!AMS_ENABLE_IWDG)
    {
        return false;
    }
    if(g_watchdog_hw_started)
    {
        return true;
    }
    const uint32_t prescaler_code = 4u; /* /64 */
    uint32_t reload = ((AMS_IWDG_TIMEOUT_MS * 32u) / 64u);
    if(reload == 0u)
    {
        reload = 1u;
    }
    if(reload > 4095u)
    {
        reload = 4095u;
    }
    reload -= 1u;

    /* The update crosses into the LSI clock domain. Leave it pending
     * between calls so a retry cannot restart or rewrite the handshake. */
    const uint32_t update_mask = IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU;
    const ams_irq_state_t irq = ams_safety_irq_save();
    if(g_iwdg_start_phase == IWDG_START_IDLE)
    {
        IWDG->KR = 0xCCCCu;
        g_iwdg_start_phase = IWDG_START_WAIT_CLOCK;
    }

    if(g_iwdg_start_phase == IWDG_START_WAIT_CLOCK &&
       (RCC->CSR & RCC_CSR_LSIRDY) != 0u && (IWDG->SR & update_mask) == 0u)
    {
        IWDG->KR = 0x5555u;
        IWDG->PR = prescaler_code;
        IWDG->RLR = reload;
        g_iwdg_start_phase = IWDG_START_WAIT_UPDATE;
        ams_safety_irq_restore(irq);
        return false;
    }

    if(!g_watchdog_hw_started && g_iwdg_start_phase == IWDG_START_WAIT_UPDATE &&
       (IWDG->SR & update_mask) == 0u &&
       IWDG->PR == prescaler_code && IWDG->RLR == reload)
    {
        IWDG->KR = 0xAAAAu;
        g_watchdog_hw_started = true;
        late_timer_start(AMS_IWDG_TIMEOUT_MS);
    }
    ams_safety_irq_restore(irq);
    return g_watchdog_hw_started;
}

static void watchdog_feed_hw(void)
{
    if(AMS_ENABLE_IWDG && g_watchdog_hw_started)
    {
        IWDG->KR = 0xAAAAu;
        late_timer_fed();
    }
}

#endif
