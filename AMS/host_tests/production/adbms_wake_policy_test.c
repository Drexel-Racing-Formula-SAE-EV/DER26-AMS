/* Exercise the production 6830 driver + accumulator, replacing only HAL/time.
 * Simulated wire time is deterministic; this is not target WCET evidence.
 * Author: Mahad Faisal* (2026) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32f7xx_hal.h"
/* Fake MMIO used by the real per-frame prescaler policy. */
static SPI_TypeDef spi_regs;
static RCC_TypeDef rcc_regs;
#undef SPI6
#define SPI6 (&spi_regs)
#undef RCC
#define RCC (&rcc_regs)
#undef __HAL_RCC_SPI6_FORCE_RESET
#undef __HAL_RCC_SPI6_RELEASE_RESET
#define __HAL_RCC_SPI6_FORCE_RESET() do { spi_regs.SR=0; spi_regs.CR1=0; spi_regs.CR2=0; } while(0)
#define __HAL_RCC_SPI6_RELEASE_RESET() ((void)0)
#include "logic/cells/accumulator.h"
static uint64_t sim_us;
static uint64_t held_poll_ready_us;
#if AMS_ADBMS_READY_POLL
static uint64_t model_poll_ready_us;
static bool model_poll_stuck;
#endif
static uint64_t last_mux_end_us;
static uint64_t model_aux_ready_us;
static bool reply_ref_off, reply_soak;
static bool model_diag, model_no_stim;
static int model_base_code=10000;
static uint8_t model_cfga[5][6];
static unsigned model_cfg_writes, model_fail_cfg_write;
static int model_stimulus;
static uint64_t model_stimulus_start;
static uint32_t timer_base;
static uint32_t extra_delay_once;
static bool timer_stopped;
static uint32_t model_counter, transfers, largest_timeout;
static bool bad_pec, bad_counter, fail_spi;
static uint8_t noisy_chips[3]; /* Chips with a bad checksum, one mask per read. */
static unsigned noisy_read;
static GPIO_PinState last_cs = GPIO_PIN_SET;
static uint32_t edge_count;
static unsigned failures;
#define CHECK(x) do { if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); failures++;} }while(0)
static uint32_t timer_read(TIM_HandleTypeDef *h)
{
    if(!timer_stopped) sim_us++;
    if(extra_delay_once){ sim_us += extra_delay_once; extra_delay_once=0; }
    return (uint32_t)sim_us - timer_base;
}
static void timer_set(TIM_HandleTypeDef *h, uint32_t v){timer_base=(uint32_t)sim_us-v;}
#undef __HAL_TIM_GET_COUNTER
#undef __HAL_TIM_SET_COUNTER
#define __HAL_TIM_GET_COUNTER(h) timer_read(h)
#define __HAL_TIM_SET_COUNTER(h,v) timer_set(h,v)
static unsigned test_lock_depth;
static uint32_t test_lock_delay_us;
static uint32_t test_lock_budget_ms;
static bool poison_on_unlock;
static bool poison_tx_on_acquire;
static void test_spi_lock(void);
static bool test_spi_service_try_lock(uint32_t timeout_ms);
static void test_spi_unlock(void);
#define adbms_spi_lock test_spi_lock
#define adbms_spi_service_try_lock test_spi_service_try_lock
#define adbms_spi_unlock test_spi_unlock
/* Include the real source so static helpers are tested without exported APIs. */
#include "drivers/cell_monitor_board.c"
#include "drivers/cell_monitor/adbms6830_bus.c"
#include "drivers/cell_monitor/adbms6830_config.c"
#include "drivers/cell_monitor/adbms6830_cells.c"
#include "drivers/cell_monitor/adbms6830_temps.c"
#include "drivers/cell_monitor/adbms6830_diag.c"
#include "drivers/cell_monitor/cell_monitor.c"
#include "logic/cells/accumulator.c"
#include "logic/cells/accumulator_stats.c"
#include "logic/cells/accumulator_balance.c"

static void test_spi_lock(void) {
    /* Emulate another owner modifying the shared TX scratch before acquisition. */
    if(poison_tx_on_acquire && test_lock_depth==0u)
        memset(write_buf,0xcd,sizeof(write_buf));
    test_lock_depth++;
}
static bool test_spi_service_try_lock(uint32_t timeout_ms)
{
    test_lock_budget_ms = timeout_ms;
    uint32_t wait_us = timeout_ms * 1000u;
    if(test_lock_delay_us > wait_us)
    {
        sim_us += wait_us;
        return false;
    }
    sim_us += test_lock_delay_us;
    test_spi_lock();
    return true;
}
static void test_spi_unlock(void) {
    CHECK(test_lock_depth > 0);
    if(poison_on_unlock && test_lock_depth == 1u)
        memset(spi_txrx_rx_buf, 0xcd, sizeof(spi_txrx_rx_buf));
    test_lock_depth--;
}

uint32_t HAL_GetTick(void){return (uint32_t)(sim_us/1000u);}
uint32_t osKernelGetTickCount(void){return HAL_GetTick();}
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pin,GPIO_PinState value)
{
    if(value!=last_cs) edge_count++;
    last_cs=value;
}
static uint32_t clock_us(void *p){return (uint32_t)sim_us;}
static cell_result_t wait_us(void *p,uint32_t us){sim_us+=us;return CELL_OK;}
static void wire_time(SPI_HandleTypeDef *h,uint16_t n,uint32_t timeout)
{
    uint32_t div=1u<<(((h->Init.BaudRatePrescaler & SPI_CR1_BR)>>3u)+1u);
    uint32_t us=((uint32_t)n*8u*div+107u)/108u;
    CHECK(timeout*1000u >= us);
    if(timeout>largest_timeout) largest_timeout=timeout;
    transfers++; sim_us+=us;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p,uint16_t pin) { return last_cs; }
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *h,uint8_t *p,uint16_t n,uint32_t timeout)
{
    CHECK(test_lock_depth > 0);
    wire_time(h,n,timeout);
    if(model_diag && n>=12 && p[0]==0 && p[1]==1) {
        unsigned count=(n-4)/8;
        for(unsigned ic=0;ic<count;ic++) memcpy(model_cfga[ic],p+4+(count-1-ic)*8,6);
        model_cfg_writes++;
        if(model_cfg_writes==model_fail_cfg_write) return HAL_TIMEOUT;
    }
    if(model_diag && n==4 && (p[0]==4 || p[0]==5)) {
        model_stimulus=p[0]==5 ? ((p[1]&0x80) ? 1 : -1) : 0;
        model_stimulus_start=sim_us;
    }
    if(fail_spi) {
        if(n>=2 && p[0]==0x07 && p[1]==0x23) {
            CHECK(h->Init.BaudRatePrescaler==SPI_BAUDRATEPRESCALER_256);
            h->Instance->SR |= SPI_SR_BSY;
            h->State=HAL_SPI_STATE_BUSY_TX;
        }
        return HAL_TIMEOUT;
    }
    CHECK(n>=4);
    uint16_t pec=Pec15_Calc(2,p);
    CHECK(p[2]==(pec>>8) && p[3]==(pec&255));
    if(p[0]==0x07u && p[1]==0x23u) {
        CHECK(h->Init.BaudRatePrescaler==SPI_BAUDRATEPRESCALER_256);
        CHECK((h->Instance->CR1 & SPI_CR1_BR)==SPI_BAUDRATEPRESCALER_256);
        last_mux_end_us=sim_us;
    }
    if(p[0]==0x04u && p[1]>=0x11u && p[1]<=0x13u && last_mux_end_us!=0u)
        CHECK(sim_us-last_mux_end_us>=3000u);
    if(p[0]==0x04u && p[1]>=0x11u && p[1]<=0x13u)
        model_aux_ready_us=sim_us+1112u; /* datasheet slowest AUX period */
#if AMS_ADBMS_READY_POLL
    if(p[0]==0x04u && p[1]>=0x11u && p[1]<=0x13u) model_poll_ready_us=model_aux_ready_us;
    if(p[0]==0x04u && p[1]>=1u && p[1]<=3u) model_poll_ready_us=sim_us+8000u;
#endif
    if(p[0]==0 && (p[1]==0x27 || p[1]==0x2e)) model_counter=0;
    else model_counter=(model_counter%63u)+1u;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h,uint8_t *tx,uint8_t *rx,uint16_t n,uint32_t timeout)
{
    CHECK(test_lock_depth > 0);
    wire_time(h,n,timeout);
    if(fail_spi) return HAL_TIMEOUT;
    if(n == 1u && held_poll_ready_us != 0u)
    {
        CHECK(last_cs == GPIO_PIN_RESET && tx[0] == 0xffu);
        rx[0] = sim_us >= held_poll_ready_us ? 0xffu : 0u;
        return HAL_OK;
    }
    memset(rx,0,n);
    uint16_t command=(uint16_t)((tx[0]<<8)|tx[1]);
#if AMS_ADBMS_READY_POLL
    if(command==0x071E || command==0x071F) {
        CHECK(n==5 || n==6);
        memset(rx+4,(!model_poll_stuck && sim_us>=model_poll_ready_us) ? 0xFF : 0,n-4);
        model_counter=(model_counter%63u)+1u;
        return HAL_OK;
    }
#endif
    CHECK(n>=12 && (n-4)%8==0);
    if(command==0x0019u && model_aux_ready_us) CHECK(sim_us>=model_aux_ready_us);
    for(unsigned i=4;i+7<n;i+=8)
    {
        uint8_t *p=rx+i;
        /* Coherent normal cells/AUX codes, status C counter, COMM ACK. */
        for(unsigned k=0;k<6;k+=2){p[k]=0xa8; p[k+1]=0x61;}
        if(command==0x0002){ memset(p,0,6); p[0]=reply_ref_off?0:0x80; p[2]=reply_soak?0x80:0; } /* REFON, no soak */
        if(command==0x0722){p[0]=0x67;p[1]=0x98;p[2]=0x77;p[3]=1;p[4]=0x1f;p[5]=0xff;}
        if(command==0x0012 || command==0x0030){p[0]=p[1]=p[4]=p[5]=0;p[2]=0;p[3]=1;}
        if(model_diag) {
            if(command==0x0002) memcpy(p,model_cfga[(i-4)/8],6);
            if(command==0x0026) memset(p,0,6);
            if(command==0x0019) {
                if(model_stimulus) CHECK(sim_us-model_stimulus_start>=6000u);
                int16_t code=(int16_t)(model_base_code+(model_no_stim ? 0 : model_stimulus*300));
                for(unsigned k=0;k<6;k+=2) { p[k]=(uint8_t)code; p[k+1]=(uint8_t)((uint16_t)code>>8); }
            }
        }
        p[6]=(uint8_t)(((model_counter+(bad_counter?1u:0u))&63u)<<2);
        uint16_t pec=pec10_calc(1,6,p); p[6]|=(uint8_t)(pec>>8);p[7]=(uint8_t)pec;
        if(bad_pec) p[7]^=1;
        if(noisy_read<3u && ((noisy_chips[noisy_read]>>((i-4)/8))&1u)) p[7]^=1;
    }
    if(noisy_read<3u) noisy_read++;
    return HAL_OK;
}
static adbms6830_driver_t dev;
static adbms6830_asic ics[5];
static SPI_HandleTypeDef spi;
static TIM_HandleTypeDef tim;
static TIM_TypeDef timer;
static GPIO_TypeDef gpio;
static cell_board_t board;
static void reset_dev(unsigned count)
{
    memset(&dev,0,sizeof(dev));memset(ics,0,sizeof(ics));
    memset(&spi,0,sizeof(spi));memset(&tim,0,sizeof(tim));
    sim_us=0; timer_base=0; edge_count=0;model_counter=0;transfers=0;largest_timeout=0;
    last_mux_end_us=0; model_aux_ready_us=0; reply_ref_off=reply_soak=false;
    bad_pec=bad_counter=fail_spi=timer_stopped=false;extra_delay_once=0;last_cs=GPIO_PIN_SET;
    memset(noisy_chips,0,sizeof(noisy_chips));noisy_read=3u;
    memset(&spi_regs,0,sizeof(spi_regs));
    spi.Instance=SPI6;
    spi.State=HAL_SPI_STATE_READY;
    spi.Init.DataSize=SPI_DATASIZE_8BIT;
    spi.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_256;
    spi_regs.CR1=spi.Init.BaudRatePrescaler|SPI_CR1_SPE;
    tim.Instance=&timer;
    cell_board_set(&board,&spi,&gpio,2,&gpio,4,&tim);dev.port=&cell_board_port;dev.board=&board;
    dev.config=cell_board_settings((uint8_t)count,(uint8_t)count,15,STRING_B);
    dev.ics=ics;dev.ics_capacity=count;dev.num_ics=count;dev.physical_chain_count=count;
    dev.monitored_cell_count=15;dev.string=dev.write_string=STRING_B;
    
    adbms6830_bind_runtime_hooks(&dev,wait_us,clock_us,NULL);
}
static void read_clean(void)
{
    uint8_t response[40];
    CHECK(adbms6830_rd48_checked(&dev,adbms6830_RDCFGA,response)==CELL_OK);
    CHECK(adbms6830_last_read_integrity_ok(&dev));
    CHECK(dev.wake.verified);
}
/* Audit real entry points. Generic packets prove transport/wake behavior,
 * not valid hardware configuration/reference thresholds. */
#define WAKE_AUDIT(label, operation) do { \
    reset_dev(5);read_clean();sim_us+=100000u; \
    uint32_t cold0=dev.session.cold_wake_count,warm0=dev.session.warm_wake_count; \
    uint64_t t0=sim_us;cell_result_t result=(operation); \
    printf("WAKE_AUDIT %s status:%d cold:%lu warm:%lu time_us:%llu\n",label,(int)result, \
      (unsigned long)(dev.session.cold_wake_count-cold0), \
      (unsigned long)(dev.session.warm_wake_count-warm0),(unsigned long long)(sim_us-t0)); \
    CHECK(dev.session.cold_wake_count==cold0); \
}while(0)
/* Whatever the bus reports, only its OK becomes the library's OK. */
static void bus_errors_stay_errors(void)
{
    for(int s=AMS_SPI_OK;s<=AMS_SPI_QUARANTINED+1;s++)
        CHECK((cell_from_spi((ams_spi_status_t)s)==CELL_OK)==(s==AMS_SPI_OK));
    for(int r=CELL_OK;r<=CELL_TIMEOUT+1;r++)
        CHECK((cell_to_spi((cell_result_t)r)==AMS_SPI_OK)==(r==CELL_OK));
}
int main(void)
{
    bus_errors_stay_errors();
    const uint32_t rates[]={SPI_BAUDRATEPRESCALER_64,SPI_BAUDRATEPRESCALER_128,SPI_BAUDRATEPRESCALER_256};
    for(unsigned rate=0;rate<3;rate++) {
        reset_dev(5);
        spi.Init.BaudRatePrescaler=rates[rate];
        spi_regs.CR1=rates[rate]|SPI_CR1_SPE|SPI_CR1_CPOL|SPI_CR1_CPHA;
        uint32_t original=spi_regs.CR1;
        uint64_t start=sim_us;
        CHECK(adbms6830_spi_write(&dev,STCOMM,sizeof(STCOMM),1)==CELL_OK);
        CHECK(sim_us-start==247u); /* 13 bytes at /256, not the fast default */
        CHECK(spi.Init.BaudRatePrescaler==rates[rate] && spi_regs.CR1==original);
        CHECK(last_cs==GPIO_PIN_SET && test_lock_depth==0);
        CHECK(dev.session.warm_wake_count==0 && dev.session.cold_wake_count==0);
        fail_spi=true;
        CHECK(adbms6830_spi_write(&dev,STCOMM,sizeof(STCOMM),1)==CELL_TIMEOUT);
        CHECK(spi.Init.BaudRatePrescaler==rates[rate] && spi_regs.CR1==original);
        CHECK(spi.State==HAL_SPI_STATE_READY && !(spi_regs.SR & SPI_SR_BSY));
        CHECK(last_cs==GPIO_PIN_SET && test_lock_depth==0 && !dev.wake.verified);
        fail_spi=false;
        CHECK(adbms6830_spi_write(&dev,STCOMM,sizeof(STCOMM),1)==CELL_OK);
        uint8_t comm_reply[40];
        CHECK(adbms6830_spi_write_read(&dev,STCOMM,4,comm_reply,sizeof(comm_reply),1)==CELL_OK);
        CHECK(spi_regs.CR1==original && spi.Init.BaudRatePrescaler==rates[rate]);
        fail_spi=true;
        CHECK(adbms6830_spi_write_read(&dev,STCOMM,4,comm_reply,sizeof(comm_reply),1)==CELL_TIMEOUT);
        CHECK(spi_regs.CR1==original && spi.Init.BaudRatePrescaler==rates[rate]);
        fail_spi=false;
        CHECK(adbms6830_spi_write(&dev,STCOMM,sizeof(STCOMM),0)==CELL_ERROR);
        last_cs=GPIO_PIN_RESET;
        CHECK(adbms6830_spi_write(&dev,STCOMM,sizeof(STCOMM),1)==CELL_BUSY);
        CHECK(spi_regs.CR1==original && spi.Init.BaudRatePrescaler==rates[rate]);
        last_cs=GPIO_PIN_SET;
        spi_regs.SR=SPI_SR_BSY;
        CHECK(adbms6830_spi_write(&dev,STCOMM,sizeof(STCOMM),1)==CELL_BUSY);
        CHECK(spi_regs.CR1==original && test_lock_depth==0);
    }
    puts("PASS mux /256 wire rate, success/timeout restoration, CS-high/idle guards and no added wakes");

    reset_dev(5);
    held_poll_ready_us = sim_us + 200u;
    uint32_t elapsed_us = 0u, clock_bytes = 0u;
    bool observed_busy = false, complete = false;
    unsigned initial_edges = edge_count;
    CHECK(adbms6830_poll_conversion_checked(&dev, adbms6830_PLCADC, 400u, &elapsed_us,
                                            &clock_bytes, &observed_busy, &complete) == CELL_OK);
    CHECK(observed_busy && complete && clock_bytes > 2u);
    CHECK(edge_count == initial_edges + 2u && last_cs == GPIO_PIN_SET && test_lock_depth == 0u);
    held_poll_ready_us = sim_us + 1000u;
    initial_edges = edge_count;
    CHECK(adbms6830_poll_conversion_checked(&dev, adbms6830_PLCADC, 100u, &elapsed_us,
                                            &clock_bytes, &observed_busy, &complete) == CELL_TIMEOUT);
    CHECK(observed_busy && !complete && edge_count == initial_edges + 2u);
    CHECK(last_cs == GPIO_PIN_SET && test_lock_depth == 0u);
    /* This byte straddles the conversion window at /256 and reads ready. */
    held_poll_ready_us = sim_us + 181u;
    CHECK(adbms6830_poll_conversion_checked(&dev, adbms6830_PLCADC, 100u, &elapsed_us,
                                            &clock_bytes, NULL, &complete) == CELL_TIMEOUT);
    CHECK(!complete && last_cs == GPIO_PIN_SET && test_lock_depth == 0u);
    initial_edges = edge_count;
    test_lock_delay_us = 8000u;
    CHECK(adbms6830_poll_conversion_checked(&dev, adbms6830_PLCADC, 400u, &elapsed_us,
                                            &clock_bytes, &observed_busy, &complete) == CELL_TIMEOUT);
    test_lock_delay_us = 0u;
    CHECK(test_lock_budget_ms == 5u && edge_count == initial_edges &&
          clock_bytes == 0u && test_lock_depth == 0u);
    held_poll_ready_us = 0u;
    puts("PASS held-CS conversion poll edges, completion and timeout cleanup");
    /* No startup delay is skipped without a whole-chain REFON reply. */
    reset_dev(5); read_clean();
    uint64_t ref_start=sim_us;
    CHECK(adbms6830_prepare_reference(&dev)==CELL_OK);
    CHECK(sim_us-ref_start>=4500u);
    uint32_t ref_transfers=transfers;
    ref_start=sim_us;
    CHECK(adbms6830_prepare_reference(&dev)==CELL_OK);
    CHECK(sim_us==ref_start && transfers==ref_transfers);
    /* Valid traffic renews watchdog evidence, not reference maturity. */
    for(unsigned i=0;i<20;i++) { sim_us+=100000u; read_clean(); }
    ref_start=sim_us;
    CHECK(adbms6830_prepare_reference(&dev)==CELL_OK && sim_us==ref_start);
    /* An unrelated reply after the evidence expires must not revive it. */
    sim_us+=1000001u;
    uint8_t ref_reply[40];
    CHECK(adbms6830_rd48_checked(&dev,RDSID,ref_reply)==CELL_OK);
    CHECK(!dev.wake.reference_known);
    ref_start=sim_us;
    CHECK(adbms6830_prepare_reference(&dev)==CELL_OK && sim_us-ref_start>=4500u);
    uint8_t ref_cfg[30]={0};
    CHECK(adbms6830_wr48_checked(&dev,adbms6830_WRCFGA,ref_cfg)==CELL_OK);
    CHECK(!dev.wake.reference_known);
    reply_ref_off=true;
    CHECK(adbms6830_prepare_reference(&dev)==CELL_ERROR);
    reply_ref_off=false; bad_pec=true;
    CHECK(adbms6830_prepare_reference(&dev)==CELL_ERROR);
    bad_pec=false;
    CHECK(adbms6830_prepare_reference(&dev)==CELL_OK);
    CHECK(adbms6830_cmd_checked(&dev,adbms6830_SRST)==CELL_OK);
    CHECK(!dev.wake.reference_known);
    reset_dev(5); reply_soak=true; read_clean(); sim_us+=10000u;
    CHECK(smb_read_temp(&dev)!=0); /* no short wait under unmodelled soak */
    CHECK(test_lock_depth==0u && last_cs==GPIO_PIN_SET);
    puts("PASS reference maturity, reuse, stale proof, writes, reset, PEC, soak rejection");
    reset_dev(5); read_clean();
    poison_tx_on_acquire=true;
    uint8_t cfg_payload[30]={0};
    CHECK(adbms6830_cmd_checked(&dev,adbms6830_MUTE)==CELL_OK);
    CHECK(adbms6830_wr48_checked(&dev,adbms6830_WRCFGA,cfg_payload)==CELL_OK);
    CHECK(test_lock_depth==0u);
    poison_tx_on_acquire=false;
    puts("PASS command/write preparation protected against competing scratch owner");
    /* Exhaust millisecond tick phases at the fine-clock boundary. A long
     * HAL completion observation must not refresh the physical lower bound. */
    for(unsigned phase=0; phase<1000; phase++) {
        reset_dev(5);
        uint32_t start=100000u+phase;
        sim_us=start+834u+2999u;
        uint32_t proof=adbms6830_frame_activity_lower_bound(&dev,start,44);
        CHECK(proof==start+834u);
        adbms6830_session_note_activity(&dev,proof,start/1000u);
        adbms6830_session_open(&dev);
        dev.session.coherent_snapshot_active=true;
        uint32_t n=edge_count;
        CHECK(adbms6830_session_require_awake(&dev)==CELL_OK);
        CHECK(edge_count==n);
        CHECK(dev.session.last_gap_us==2999u);
        adbms6830_session_note_activity(&dev,(uint32_t)sim_us,HAL_GetTick());
        CHECK(dev.session.last_gap_us==2999u);
        /* Restore the physical proof for the exact-expiry assertion. */
        adbms6830_session_note_activity(&dev,proof,start/1000u);
        sim_us++;
        CHECK(adbms6830_session_require_awake(&dev)==CELL_BUSY);
        CHECK(edge_count==n); /* no wake spliced into SNAP */
    }
    /* A full microsecond wrap must not resurrect the cached awake proof. */
    reset_dev(5); sim_us=100000u;
    adbms6830_session_note_activity(&dev,(uint32_t)sim_us,HAL_GetTick());
    adbms6830_session_open(&dev); dev.session.coherent_snapshot_active=true;
    sim_us += (1ULL<<32)+100u;
    CHECK(adbms6830_session_require_awake(&dev)==CELL_BUSY);
    CHECK(edge_count==0);
    /* Short intervals across both clocks' rollover remain legitimate. */
    reset_dev(5); sim_us=((uint64_t)UINT32_MAX)*1000u+500u;
    adbms6830_session_note_activity(&dev,(uint32_t)sim_us,HAL_GetTick());
    adbms6830_session_open(&dev); dev.session.coherent_snapshot_active=true;
    sim_us+=2500u;
    CHECK(adbms6830_session_require_awake(&dev)==CELL_OK);
    CHECK(edge_count==0);
    /* Opening a logical session cannot renew an expired physical proof. */
    reset_dev(5); sim_us=100000u;
    adbms6830_session_note_activity(&dev,(uint32_t)sim_us,HAL_GetTick());
    sim_us+=8000u;
    adbms6830_session_open(&dev); dev.session.coherent_snapshot_active=true;
    CHECK(adbms6830_session_require_awake(&dev)==CELL_BUSY);
    CHECK(edge_count==0);
    puts("PASS 1000 tick phases, exact idle boundary, clock wraps, session reopen");
    reset_dev(5);
    CHECK(adbms6830_wakeup_checked(&dev)==CELL_OK);
    CHECK(dev.session.cold_wake_count==1 && dev.session.warm_wake_count==0);
    CHECK(sim_us>=10000 && sim_us<10100 && edge_count==10);
    uint8_t command[4] = {0, 0x2c, 0x59, 0x90};
    uint8_t reply[40];
    CHECK(adbms6830_spi_write_read(&dev, command, 4, reply, 40, 1)==CELL_OK);
    CHECK(dev.session.frame_trace_sequence == 1u);
    CHECK(dev.session.frame_trace[0].bytes == 44u);
    CHECK(dev.session.frame_trace[0].end_us - dev.session.frame_trace[0].start_us >= 834u);
    for(unsigned j=0; j<40; j++)
        CHECK(adbms6830_spi_write_read(&dev, command, 4, reply, 40, 1)==CELL_OK);
    CHECK(dev.session.frame_trace_sequence == 41u);
    CHECK(dev.session.frame_trace[8].status == HAL_OK);
    uint32_t frame_start=(uint32_t)sim_us;
    sim_us += 10000u; /* late observation must not become recent activity */
    CHECK(adbms6830_frame_activity_lower_bound(&dev, frame_start, 44)==frame_start+834u);
    frame_start=UINT32_MAX-400u; sim_us=(uint64_t)UINT32_MAX+1000u;
    CHECK(adbms6830_frame_activity_lower_bound(&dev, frame_start, 44)==frame_start+834u);
    sim_us=50000u;
    poison_on_unlock = true;
    CHECK(adbms6830_spi_write_read(&dev, command, 4, reply, 40, 1)==CELL_OK);
    CHECK(reply[0] != 0xcd); /* RX must be copied before ownership release. */
    CHECK(test_lock_depth == 0u);
    poison_on_unlock = false;
    uint32_t edges=edge_count;
    CHECK(adbms6830_wakeup_checked(&dev)==CELL_OK && edge_count==edges);
    read_clean(); sim_us+=100000;
    uint64_t before=sim_us;
    CHECK(adbms6830_wakeup_checked(&dev)==CELL_OK);
    CHECK(dev.session.warm_wake_count==1 && sim_us-before>=500 && sim_us-before<600);
    read_clean();sim_us+=1000000;
    CHECK(adbms6830_wakeup_checked(&dev)==CELL_OK && dev.session.cold_wake_count==2);
    read_clean();dev.string=STRING_A;
    CHECK(adbms6830_wakeup_checked(&dev)==CELL_OK && dev.session.cold_wake_count==3);
    dev.write_string=STRING_A;read_clean();
    bad_pec=true;uint8_t response[40];
    CHECK(adbms6830_rd48_checked(&dev,adbms6830_RDCFGA,response)==CELL_OK && !dev.wake.verified);
    bad_pec=false;before=dev.session.cold_wake_count;read_clean();
    CHECK(dev.session.cold_wake_count==before+1);
    bad_counter=true;CHECK(adbms6830_rd48_checked(&dev,adbms6830_RDCFGA,response)==CELL_OK && !dev.wake.verified);
    bad_counter=false;adbms6830_resync_command_counter_tracking(&dev);read_clean();
    /* Noise on a different chip each time: every chip answered well once in
     * three reads, so the result is complete. No single read was clean. */
    noisy_chips[0]=0x05;noisy_chips[1]=0x02;noisy_chips[2]=0x08;noisy_read=0;
    memset(response,0,sizeof(response));
    CHECK(adbms6830_rd48_checked(&dev,adbms6830_RDCFGA,response)==CELL_OK);
    CHECK(noisy_read==2u && adbms6830_last_read_integrity_ok(&dev));
    for(unsigned ic=0;ic<5;ic++) {
        const uint8_t *r=&response[ic*8u];
        CHECK(pec10_calc(1,6,response+ic*8u)==((uint16_t)((r[6]&3u)<<8)|r[7]));
    }
    /* All chips silent once, then clean. */
    noisy_chips[0]=0x1f;noisy_chips[1]=0;noisy_read=0;
    CHECK(adbms6830_rd48_checked(&dev,adbms6830_RDCFGA,response)==CELL_OK && adbms6830_last_read_integrity_ok(&dev));
    /* One chip bad on all three reads stays bad. */
    noisy_chips[0]=noisy_chips[1]=noisy_chips[2]=0x04;noisy_read=0;
    CHECK(adbms6830_rd48_checked(&dev,adbms6830_RDCFGA,response)==CELL_OK && !adbms6830_last_read_integrity_ok(&dev));
    CHECK(noisy_read==3u && dev.health.last_pec_fail_mask==0x04u);
    read_clean();
    puts("PASS noisy replies are retried and combined per chip");
    bool owned=false;CHECK(adbms6830_transaction_session_begin(&dev,&owned)==CELL_OK);
    dev.session.coherent_snapshot_active=true;sim_us+=4300;
    edges=edge_count;CHECK(adbms6830_rd48_checked(&dev,adbms6830_RDCFGA,response)==CELL_BUSY);
    CHECK(edge_count==edges);dev.session.coherent_snapshot_active=false;
    adbms6830_transaction_session_end(&dev,owned);
    sim_us+=5000;extra_delay_once=5000;
    CHECK(adbms6830_wakeup_checked(&dev)==CELL_BUSY && !dev.wake.activity_valid);
    CHECK(last_cs==GPIO_PIN_SET && dev.session.wake_gap_abort_count==1);
    timer_stopped=true;CHECK(adbms6830_wakeup_checked(&dev)==CELL_TIMEOUT);
    timer_stopped=false;CHECK(last_cs==GPIO_PIN_SET);read_clean();
    fail_spi=true;CHECK(adbms6830_rd48_checked(&dev,adbms6830_RDCFGA,response)==CELL_TIMEOUT && !dev.wake.verified);
    fail_spi=false;read_clean();
    /* Explicit reset and clock-epoch replacement cannot retain warm proof. */
    CHECK(adbms6830_cmd_checked(&dev,adbms6830_SRST)==CELL_OK && !dev.wake.verified);
    read_clean();adbms6830_bind_runtime_hooks(&dev,wait_us,clock_us,NULL);CHECK(!dev.wake.verified);
    /* Timestamp zero and the 32-bit microsecond wrap are valid. */
    reset_dev(5);sim_us=UINT32_MAX-20000u;read_clean();sim_us+=30000u;
    before=dev.session.cold_wake_count;CHECK(adbms6830_wakeup_checked(&dev)==CELL_OK);
    CHECK(dev.session.cold_wake_count==before && dev.session.warm_wake_count==1);
    for(unsigned n=1;n<=5;n+=4)
    {
        reset_dev(n);read_clean();sim_us+=100000;
        before=sim_us;adbms6830_session_begin_scan(&dev);
        CHECK(smb_read_temp(&dev)==0);adbms6830_session_end_scan(&dev);
        printf("TEMP %u ICs: %llu us, wakes %lu, cold %lu warm %lu\n",n,
          (unsigned long long)(sim_us-before),(unsigned long)dev.session.wake_count_last_scan,
          (unsigned long)dev.session.cold_wake_count,(unsigned long)dev.session.warm_wake_count);
        CHECK(sim_us-before<31000u);CHECK(dev.session.cold_wake_count==1);
        CHECK(dev.session.wake_count_last_scan<=5);
        for(unsigned i=0;i<n;i++) CHECK(dev.last_temp_updated_mask[i]!=0);
        CHECK(largest_timeout<=3);
    }
    /* Real successful voltage+temperature production calls at 5 SMBs. */
    reset_dev(5);read_clean();sim_us+=100000;before=sim_us;
    CHECK(smb_read_voltage(&dev)==0);
#if AMS_ESTIMATOR_VOLTAGE_SOURCE == AMS_ESTIMATOR_VOLTAGE_SOURCE_RAW
    if(AMS_ADBMS_OPTIONAL_PRODUCT_DIVISOR > 1u) {
        uint64_t extra_start=sim_us;
        uint32_t reads=dev.health.avg8_read_count;
        CHECK(smb_read_voltage(&dev)==0);
        CHECK(dev.health.avg8_read_count==reads);
        CHECK(dev.last_acell_updated_mask[0]==0u);
        CHECK(dev.last_cell_updated_mask[0]!=0u);
        before += sim_us-extra_start;
    }
#endif
    CHECK(smb_read_temp(&dev)==0);
    printf("VOLT+TEMP nominal wire/delay model: %llu us\n",(unsigned long long)(sim_us-before));
    CHECK(sim_us-before<70000u);
    /* Status AUX conversion spans the scheduler gap, not a blocking 20 ms
     * extension of the measurement scan. Reference values in this wire model
     * are intentionally generic: test sequencing/transport, not thresholds. */
    CHECK(adbms6830_start_status_conversion(&dev)==CELL_OK);
    CHECK(dev.status_conversion_pending);
    CHECK(adbms6830_complete_status_conversion(&dev)==CELL_BUSY);
    CHECK(adbms6830_start_status_conversion(&dev)==CELL_OK);
    sim_us+=25000; before=sim_us;
    (void)adbms6830_complete_status_conversion(&dev);
    CHECK(!dev.status_conversion_pending && sim_us-before<6000u);
    printf("STATUS completion nominal wire model: %llu us\n",(unsigned long long)(sim_us-before));
    CHECK(adbms6830_start_status_conversion(&dev)==CELL_OK);
    uint8_t different_aux[2]={0x04,0x11};
    CHECK(adbms6830_cmd_checked(&dev,different_aux)==CELL_OK);
    sim_us+=25000;
    CHECK(adbms6830_complete_status_conversion(&dev)==CELL_BUSY);
    CHECK(adbms6830_start_status_conversion(&dev)==CELL_OK);
    sim_us+=1501000;
    CHECK(adbms6830_complete_status_conversion(&dev)==CELL_BUSY);
    /* Publication must not make an old physical sample appear new. */
    static accumulator_t acc;
    reset_dev(NSMBS);read_clean();sim_us+=100000;
    CHECK(smb_read_temp(&dev)==0);
    for(unsigned i=0;i<NSMBS;i++)
    {
        CHECK(dev.temp_scheduled_mask[i]==dev.last_temp_updated_mask[i]);
        CHECK(dev.temp_attempted_mask[i]==dev.temp_scheduled_mask[i]);
        CHECK((dev.temp_capture_tick_valid_mask[i]&dev.last_temp_updated_mask[i])
              ==dev.last_temp_updated_mask[i]);
    }
    memset(&acc,0,sizeof(acc));acc.smb=dev;
    unsigned sensor=0;while(!(dev.last_temp_updated_mask[0]&(1u<<sensor)))sensor++;
    /* Generic wire fixture codes are not calibrated thermistor values. */
    ics[0].temp.raw[sensor]=5000;
    uint32_t captured=dev.temp_capture_tick_ms[0][sensor];
    accumulator_update_temp_stats_at(&acc,captured+12001u);
    CHECK(acc.temp_last_update_ms[0][sensor]==captured);
    CHECK(!(acc.usable_temp_mask[0]&(1u<<sensor)));
    /* Timestamp zero and wrap are valid, not missing-data sentinels. */
    acc.smb.temp_capture_tick_ms[0][sensor]=0;
    acc.smb.temp_sample_generation[0][sensor]++;
    accumulator_update_temp_stats_at(&acc,1u);
    CHECK(acc.temp_last_update_ms[0][sensor]==0u);
    acc.smb.temp_capture_tick_ms[0][sensor]=UINT32_MAX-5u;
    acc.smb.temp_sample_generation[0][sensor]++;
    accumulator_update_temp_stats_at(&acc,4u);
    CHECK(acc.usable_temp_mask[0]&(1u<<sensor));
    /* Scheduled failures differ from unrelated mux positions and are counted
     * once even if the stats API evaluates the same generation repeatedly. */
    memset(acc.smb.last_temp_updated_mask,0,sizeof(acc.smb.last_temp_updated_mask));
    memset(acc.smb.temp_scheduled_mask,0,sizeof(acc.smb.temp_scheduled_mask));
    acc.smb.temp_scheduled_mask[0]=1u<<sensor;
    acc.smb.temp_visit_generation++;
    unsigned other=(sensor+1u)%24u;
    accumulator_update_temp_stats_at(&acc,5u);
    CHECK(acc.temp_failed_visits[0][sensor]==1u);
    CHECK(acc.temp_failed_visits[0][other]==0u);
    accumulator_update_temp_stats_at(&acc,5u);
    CHECK(acc.temp_failed_visits[0][sensor]==1u);
    acc.smb.temp_scheduled_mask[0]=0;
    accumulator_update_temp_stats_at(&acc,6u);
    CHECK(acc.temp_failed_visits[0][sensor]==1u);
    /* Early transport rejection must not replay the last update mask. */
    acc.smb.last_temp_updated_mask[0]=1u<<sensor;
    acc.smb_transport_ready=false;
    CHECK(accumulator_read_temp(&acc)==-1);
    CHECK(acc.smb.last_temp_updated_mask[0]==0u);
    /* The public wrapper must use RTOS time, not a constant zero. Test both
     * entry points and keep the producer timestamp unchanged throughout. */
    acc.smb.last_temp_updated_mask[0]=1u<<sensor;
    acc.smb.temp_capture_tick_ms[0][sensor]=100u;
    acc.smb.temp_sample_generation[0][sensor]++;
    sim_us=101000u;
    accumulator_update_temp_stats(&acc);
    CHECK(acc.temp_last_update_ms[0][sensor]==100u);
    CHECK(acc.usable_temp_mask[0]&(1u<<sensor));
    CHECK(accumulator_stat_temp(&acc)==0);
    CHECK(acc.usable_temp_mask[0]&(1u<<sensor));
    sim_us=(100u+ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS)*1000ull;
    accumulator_update_temp_stats(&acc);
    CHECK(acc.usable_temp_mask[0]&(1u<<sensor)); /* exact revisit limit */
    sim_us+=1000u;
    accumulator_update_temp_stats(&acc);
    CHECK(!(acc.usable_temp_mask[0]&(1u<<sensor)));
    /* The same API preserves a legitimate zero timestamp and wrap age. */
    acc.smb.temp_capture_tick_ms[0][sensor]=0u;
    acc.smb.temp_sample_generation[0][sensor]++;
    sim_us=1000u;
    accumulator_update_temp_stats(&acc);
    CHECK(acc.temp_last_update_ms[0][sensor]==0u);
    CHECK(acc.usable_temp_mask[0]&(1u<<sensor));
    acc.smb.temp_capture_tick_ms[0][sensor]=UINT32_MAX-5u;
    acc.smb.temp_sample_generation[0][sensor]++;
    sim_us=((uint64_t)UINT32_MAX+5u)*1000u;
    accumulator_update_temp_stats(&acc);
    CHECK(acc.usable_temp_mask[0]&(1u<<sensor));
    puts("PASS public temperature wrappers, stale boundary, zero and wrap");
    /* Exercise eight real mux positions with realistic cadence. The generic
     * wire fixture returns supply-like AUX values; substitute valid NTC codes
     * only after capture so scheduling/transport stay production paths. */
    reset_dev(NSMBS);read_clean();memset(&acc,0,sizeof(acc));
    for(unsigned step=0;step<8;step++)
    {
        sim_us=100000u+step*100000u;
        CHECK(smb_read_temp(&dev)==0);
        for(unsigned ic=0;ic<NSMBS;ic++)
            for(unsigned s=0;s<24;s++)
                if(dev.last_temp_updated_mask[ic]&(1u<<s))ics[ic].temp.raw[s]=5000;
        acc.smb=dev;
        accumulator_update_temp_stats_at(&acc,osKernelGetTickCount());
    }
    CHECK(acc.temp_full_usable && acc.usable_temp_count==NSMBS*NTEMPS);
    CHECK(acc.temp_sweep_count==1u);
    CHECK(acc.temp_oldest_required_age_ms<800u);
    uint32_t last_sweep=acc.temp_last_sweep_tick;
    int16_t filtered=acc.temp_filtered_deci_c[0][0];
    accumulator_update_temp_stats_at(&acc,osKernelGetTickCount());
    CHECK(acc.updated_temp_count==0u && acc.temp_sweep_count==1u);
    CHECK(acc.temp_filtered_deci_c[0][0]==filtered);
    /* A failed visit keeps the last good reading and asks for the same mux
     * position again; ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT in a row lose it. */
    memset(acc.smb.last_temp_updated_mask,0,sizeof(acc.smb.last_temp_updated_mask));
    memset(acc.smb.temp_scheduled_mask,0,sizeof(acc.smb.temp_scheduled_mask));
    acc.smb.temp_visit_generation++;
    acc.smb.temp_scheduled_mask[0]=1u;
    accumulator_update_temp_stats_at(&acc,last_sweep+100u);
    CHECK(acc.temp_consecutive_misses[0][0]==1u);
    CHECK(acc.temp_consecutive_misses[0][1]==0u);
    CHECK((acc.usable_temp_mask[0]&1u) && acc.temp_full_usable);
    CHECK(acc.smb.temp_repeat_visit); acc.smb.temp_repeat_visit=false;
    for(unsigned miss=2u;miss<ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT;miss++)
    {
        acc.smb.temp_visit_generation++;
        accumulator_update_temp_stats_at(&acc,last_sweep+120u);
        CHECK((acc.usable_temp_mask[0]&1u) && acc.smb.temp_repeat_visit); acc.smb.temp_repeat_visit=false;
    }
    acc.smb.temp_visit_generation++;
    accumulator_update_temp_stats_at(&acc,last_sweep+140u);
    CHECK(!(acc.usable_temp_mask[0]&1u) && !acc.temp_full_usable);
    CHECK(!acc.smb.temp_repeat_visit); /* a dead sensor must not stall the sweep */
    CHECK(acc.usable_temp_mask[0]&2u);
    CHECK(acc.temp_last_sweep_tick==last_sweep);
    acc.smb.temp_visit_generation++;
    acc.smb.last_temp_updated_mask[0]=1u;
    acc.smb.temp_sample_generation[0][0]++;
    acc.smb.temp_capture_tick_ms[0][0]=last_sweep+200u;
    accumulator_update_temp_stats_at(&acc,last_sweep+200u);
    CHECK(acc.temp_consecutive_misses[0][0]==0u && (acc.usable_temp_mask[0]&1u));
    /* A missing timestamp never becomes a newly fresh valid sample. */
    acc.smb.last_temp_updated_mask[0]=4u;
    acc.smb.temp_capture_tick_valid_mask[0]&=~4u;
    int16_t prior=acc.temp_deci_c[0][2];
    ics[0].temp.raw[2]=10000;
    accumulator_update_temp_stats_at(&acc,last_sweep+201u);
    CHECK(acc.updated_temp_count==0u && acc.temp_deci_c[0][2]==prior);
    /* An invalid electrical sample stays invalid between its scheduled
     * visits; unrelated scans must not erase the open-sensor diagnostic. */
    acc.smb.last_temp_updated_mask[0]=8u;
    acc.smb.temp_sample_generation[0][3]++;
    acc.smb.temp_capture_tick_ms[0][3]=last_sweep+202u;
    ics[0].temp.raw[3]=-10000;
    for(unsigned visit=1u;visit<=ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT;visit++)
    {
        /* The first open readings keep the last good value; the last one counts. */
        acc.smb.temp_scheduled_mask[0]=8u;
        acc.smb.temp_visit_generation++;
        if(visit>1u) acc.smb.temp_sample_generation[0][3]++;
        accumulator_update_temp_stats_at(&acc,last_sweep+202u);
        CHECK(((acc.temp_open_mask[0]&8u)!=0u)==(visit==ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT));
        CHECK(((acc.usable_temp_mask[0]&8u)!=0u)==(visit!=ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT));
    }
    acc.smb.temp_scheduled_mask[0]=0u;
    memset(acc.smb.last_temp_updated_mask,0,sizeof(acc.smb.last_temp_updated_mask));
    accumulator_update_temp_stats_at(&acc,last_sweep+203u);
    CHECK(acc.temp_open_mask[0]&8u);
    CHECK(!(acc.usable_temp_mask[0]&8u));
    /* Time-based filter is 1/8 at the configured nominal eight-step revisit. */
    CHECK(accumulator_iir_deci_c(0,800,800u)==100);
    CHECK(accumulator_iir_deci_c(0,800,1600u)>100);
    CHECK(accumulator_iir_deci_c(-100,100,0u)==-100);
    puts("PASS rolling sweep, duplicate rejection, failed visit, recovery, timestamp provenance and time filter");
    /* Real driver path: a sweep with a few failed scans in a row
     * keeps every sensor and re-reads the same position; a dead link is lost
     * ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT scans after it dies. */
    for(unsigned bad=1u;bad<=ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT+1u;bad++)
    {
        static accumulator_t live;
        reset_dev(NSMBS);read_clean();memset(&live,0,sizeof(live));live.smb=dev;
        unsigned lost_scan=0u;
        for(unsigned step=0u;step<45u;step++)
        {
            sim_us=(step+1u)*100000u;
            const bool fail=(step>=12u)&&(step<12u+bad);
            fail_spi=fail;
            (void)smb_read_temp(&live.smb);
            fail_spi=false;
            for(unsigned ic=0;ic<NSMBS;ic++)
                for(unsigned s=0;s<24;s++)
                    if(live.smb.last_temp_updated_mask[ic]&(1u<<s))live.smb.ics[ic].temp.raw[s]=5000;
            accumulator_update_temp_stats_at(&live,osKernelGetTickCount());
            if(step>=8u && !live.temp_full_usable && !lost_scan) lost_scan=step-12u+1u;
        }
        printf("temperature scans failing in a row: %u -> %s", bad, lost_scan?"lost at scan ":"all sensors kept\n");
        if(lost_scan) printf("%u\n",lost_scan);
        CHECK((lost_scan!=0u)==(bad>=ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT));
        if(lost_scan) CHECK(lost_scan==ACCUMULATOR_TEMP_FAILED_VISIT_LIMIT);
        CHECK(live.temp_full_usable); /* recovered by the end */
        CHECK(live.temp_oldest_required_age_ms<=ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS);
    }
    /* Persistent SPI failure remains bounded and cannot publish freshness. */
    reset_dev(5);read_clean();fail_spi=true;
    before=sim_us;CHECK(smb_read_temp(&dev)!=0);
    CHECK(sim_us-before<45000u);
    for(unsigned ic=0;ic<5;ic++)CHECK(dev.last_temp_updated_mask[ic]==0u);
    puts("PASS capture age, wrap, scheduled visits and transport rejection");
    WAKE_AUDIT("SID",adbms6830_read_sid(&dev));
    WAKE_AUDIT("configuration",adbms6830_verify_config_readback(&dev));
    WAKE_AUDIT("status",adbms6830_read_status(&dev,false));
    WAKE_AUDIT("references",adbms6830_refresh_diagnostics(&dev));
    WAKE_AUDIT("mute",adbms6830_mute_checked(&dev));
    WAKE_AUDIT("unmute",adbms6830_unmute_checked(&dev));
    reset_dev(5);read_clean();
    uint32_t cold0=dev.session.cold_wake_count,warm0=dev.session.warm_wake_count;
    for(unsigned burst=0;burst<20;burst++)read_clean();
    CHECK(dev.session.cold_wake_count==cold0 && dev.session.warm_wake_count==warm0);
    puts("PASS nested/burst wake checks do not emit additional wake trains");
    if(failures){fprintf(stderr,"%u failures\n",failures);return 1;}
    puts("PASS production 6822/6830 wake/idle/integrity/timing regressions");return 0;
}
