/*
 * record.c
 * Author: Mahad Faisal* (2026)
 *
 * Everything the AMS sends to the cell chips, written down: the real driver and the real
 * scan task on the simulated chips of the fault rig. cell_monitor/run.sh compares it with
 * the files in recordings/.
 *
 * One line for each time a chip select is low:
 *   us since the last line | us from select to the first byte | us from the last byte to release | what
 * what is "A" or "B" (the end of the chain), then "wake" for a pulse without bytes, or the
 * bytes. "read 32" is 32 more bytes clocked out to read. "/256" is a change of the SPI clock.
 */
#define RIG_PART
#include "../rig/ams_rig.c"
#undef main

static uint64_t last_end, selected_at, bytes_at, bytes_end;
static char text[4000];
static int used;
static uint32_t clock_div;
static char line_now[4200], line_before[4200];
static unsigned repeats;
static bool sums_only;                  /* for the sweeps: only count and checksum */
static uint32_t sum, lines;

static void flush(void)
{
    if(repeats != 0u) printf("  and %u times the same\n", repeats);
    repeats = 0u;
    line_before[0] = 0;
}

static void print_line(const char *line)
{
    if(sums_only)
    {
        const char *what = strrchr(line, '|');
        for(; *what; what++) sum = (sum ^ (uint8_t)*what) * 16777619u;
        lines++;
        return;
    }
    if(!strcmp(line, line_before)) { repeats++; return; }
    flush();
    puts(line);
    strcpy(line_before, line);
}

static void select_edge(char chain, bool low)
{
    if(low)
    {
        selected_at = now; used = 0; text[0] = 0; bytes_at = bytes_end = 0;
        return;
    }
    if(selected_at == 0u) return;            /* it was high already */
    const unsigned lead = (unsigned)((bytes_at ? bytes_at : now) - selected_at);
    const unsigned tail = bytes_at ? (unsigned)(now - bytes_end) : 0u;
    snprintf(line_now, sizeof(line_now), "%7u %4u %4u | %c%s", (unsigned)(selected_at - last_end), lead, tail, chain, bytes_at ? text : " wake");
    print_line(line_now);
    last_end = now; selected_at = 0u;
}

static void frame(const uint8_t *tx, bool reads, uint16_t n, uint32_t div, uint64_t start)
{
    if(bytes_at == 0u) bytes_at = start;
    bytes_end = start + ((uint64_t)n * 8u * div + 107u) / 108u;
    if(div != clock_div) used += sprintf(text + used, " /%u", (unsigned)div);
    clock_div = div;
    const uint16_t shown = (reads && (n > 4u)) ? 4u : n;
    used += sprintf(text + used, " ");
    for(uint16_t i = 0u; i < shown; i++) used += sprintf(text + used, "%02X", tx[i]);
    if(shown == n) return;
    used += sprintf(text + used, " read %u", n - shown);
    for(uint16_t i = shown; i < n; i++) if(tx[i] != tx[shown]) { used += sprintf(text + used, " (mixed)"); return; }
    used += sprintf(text + used, " x %02X", tx[shown]);
}

static void title(const char *name)
{
    flush();
    printf("\n## %s\n", name);
    last_end = now;
}
static void result(int r) { flush(); printf("result %s\n", r ? "failed" : "ok"); }

/* ---- the calls of the AMS, one by one, without tasks */
static accumulator_t *const acc = &app.acc;
static int start_measurement(void) { return adbms6830_start_adc_cell_voltage_measurement(&acc->smb); }
static int cells(void) { return accumulator_read_volt(acc); }
static int temperatures(void) { return accumulator_read_temp(acc); }
static int config_check(void) { return adbms6830_verify_config_readback(&acc->smb); }
static int status_check(void) { return adbms6830_refresh_diagnostics(&acc->smb); }
static int power_on_test(void) { return adbms6830_run_startup_post(&acc->smb); }
static int second_aux_test(void) { return adbms6830_run_aux2_redundancy(&acc->smb, 5u); }
static int thermistor_open_wire(void) { return adbms6830_run_thermistor_open_wire(&acc->smb, 5u); }
static int s_adc_test(void) { return adbms6830_run_s_periodic_diagnostic(&acc->smb); }
static int cell_open_wire(void) { adbms6830_open_wire_result_t r; return accumulator_run_c_open_wire_diagnostic(acc, &r); }
static int balance_on(void) { return accumulator_set_balance(acc); }
static int balance_off(void) { return accumulator_clear_balance(acc); }
static int balance_off_fast(void) { return accumulator_emergency_balance_inhibit(acc, ACCUMULATOR_BALANCE_INHIBIT_USER); }
static int chip_settings(void) { return !accumulator_rewrite_chip_settings(acc, 1u); }
static int restart(void) { return !accumulator_restart_smb(acc, NULL, NULL, NULL); }

static const struct { const char *name; int (*run)(void); } calls[] =
{
    {"start the cell measurement", start_measurement}, {"read all cells", cells}, {"read the temperatures", temperatures},
    {"check the settings", config_check}, {"check the status", status_check},
    {"balancing on", balance_on}, {"balancing off", balance_off}, {"balancing off, the fast way", balance_off_fast},
    {"settings of chip 2 after a reset", chip_settings},
    {"test: power-on", power_on_test}, {"test: second AUX converter", second_aux_test}, {"test: thermistor wires", thermistor_open_wire},
    {"test: S converter", s_adc_test}, {"test: cell wires", cell_open_wire}, {"start the chain again", restart},
};

/* The chain just started, all cells read, and some cells higher than the others. */
static void fresh(void)
{
    const bool was = sums_only;
    sums_only = true;
    (void)restart(); (void)start_measurement(); spend(now + 20000u); (void)cells(); accumulator_update_voltage_stats(acc);
    sums_only = was;
    last_end = now;
}

static unsigned fail_at, frame_n;
static bool one_fails(void) { return ++frame_n == fail_at; }

/* Every frame of a call cut off once, and the replies that go wrong. */
static void sweep(const char *name, int (*run)(void))
{
    printf("%s:", name);
    sums_only = true;
    frame_fails = one_fails;
    for(fail_at = 1u; fail_at <= 400u; fail_at++)
    {
        frame_n = lines = 0u; sum = 2166136261u;
        const int r = run();
        if((frame_n < fail_at) && (fail_at > 1u)) break;
        printf("%s%u/%08X%s", (fail_at % 6u == 1u) ? "\n  " : " ", (unsigned)lines, (unsigned)sum, r ? "!" : "");
        frame_fails = NULL; fresh(); frame_fails = one_fails;
    }
    frame_fails = NULL;
    sums_only = false;
    printf("\n");
}

#if AMS_ENABLE_CLI
ams_spi6_dma_stats_t ams_spi6_dma_stats(void) { return (ams_spi6_dma_stats_t){0}; }
int can_dfu_cli(app_data_t *d, int argc, char *argv[]) { (void)d; (void)argc; (void)argv; return 0; }
const crash_flash_t *crash_flash(void) { return NULL; }
#endif

static void setup(void)
{
    srand(5);
    if(mmap((void *)0x40000000u, 0x20100000u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0) == MAP_FAILED ||
       mmap((void *)0xE0000000u, 0x100000u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0) == MAP_FAILED ||
       mmap((void *)0x08000000u, 0x200000u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0) == MAP_FAILED) { perror("mmap"); exit(2); }
    inject = sc[0].f; T_END = 1u << 30;
    hadc1.Instance = ADC1; hadc2.Instance = ADC2; hcan1.Instance = CAN1; hcan1.State = HAL_CAN_STATE_READY; CAN1->TSR = tsr;
    hspi6.Instance = SPI6; hspi6.State = HAL_SPI_STATE_READY; hspi6.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256; hspi6.Init.DataSize = SPI_DATASIZE_8BIT;
    htim1.Instance = TIM1; htim2.Instance = TIM2; htim3.Instance = TIM3; htim4.Instance = TIM4; htim5.Instance = TIM5; huart3.Instance = USART3;
    for(int i = 0; i < N; i++) chip_reset(i);
    now = 200000; next_ms = now + 1000; plant_ms();
    memset((void *)CRASH_LOG_BASE, 0xFF, CRASH_LOG_SIZE);
    ams_safety_record_reset_cause(); ams_safety_store_last_crash(NULL);
    on_wire_frame = frame; on_wire_select = select_edge;
}

int main(int argc, char **argv)
{
    setup();
    title("start-up");
    app_create();
    if((argc > 1) && !strcmp(argv[1], "tasks"))
    {
        /* The scan task as it runs in the car. */
        running = true;
        title("scans, 1 s");
        run_until(now + 1000000u);
        title("scans with no answer from the chain for 0.3 s, then 0.4 s");
        Flt.chain_dead = true; run_until(now + 300000u); Flt.chain_dead = false; run_until(now + 400000u);
        title("scans after a reset of chip 2, 0.6 s");
        Flt.reset_chip[1] = true; run_until(now + 600000u);
        flush();
        return 0;
    }
    pack_ocv = 4120; wire_tests = true;
    for(int g = 0; g < 60; g += 7) Flt.cell_dv[g] = 60;
    plant_ms();
    fresh();
    for(size_t i = 0u; i < sizeof(calls) / sizeof(calls[0]); i++) { title(calls[i].name); result(calls[i].run()); }
    printf("\n# A frame cut off in the middle: lines sent/checksum, ! = the call failed\n");
    for(size_t i = 0u; i + 1u < sizeof(calls) / sizeof(calls[0]); i++) sweep(calls[i].name, calls[i].run);
    for(int fault = 0; fault < 4; fault++)
    {
        static const char *const names[] = {"no chip answers", "chip 3 and 4 do not answer", "every 10th reply damaged", "chip 2 was reset"};
        printf("\n# %s\n", names[fault]);
        for(size_t i = 0u; i < sizeof(calls) / sizeof(calls[0]); i++)
        {
            Flt.chain_dead = fault == 0; Flt.cut_at = (fault == 1) ? 3 : 0; Flt.pec = (fault == 2) ? 0.1 : 0;
            if(fault == 3) chip_reset(1);
            sums_only = true; lines = 0u; sum = 2166136261u;
            const int r = calls[i].run();
            sums_only = false;
            printf("%s: %u lines, %08X, %s\n", calls[i].name, (unsigned)lines, (unsigned)sum, r ? "failed" : "ok");
            Flt.chain_dead = false; Flt.cut_at = 0; Flt.pec = 0;
            fresh();
        }
    }
    return 0;
}
