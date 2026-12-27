/* `ams cli` over CAN: the real AMS and ECU link code and the real AMS TX queue,
 * over a bus that loses ECU frames. Run by cli_link_test.sh. Author: Mahad Faisal* (2026) */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
bool ecu_rx(uint32_t id, const uint8_t d[8]);
void ecu_tx_poll(void);
void bus_isr(void);
int ecu_cli(const char *line);
void ecu_fw(void);
bool ams_tx(uint32_t *id, uint8_t d[8]);
void ams_publish(void);
unsigned executed(void);
const char *last_line(void);
uint32_t now_ms;
unsigned loss; /* percent of ECU frames that fail on the bus */
static char out[400000];
static size_t used;
static unsigned fails;
#define CHECK(c) do { if(!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while(0)
void ecu_printed(const char *s) { used += (size_t)snprintf(out + used, sizeof(out) - used, "%s\n", s); }
void world(void) /* one millisecond, called from every osDelay */
{
    uint32_t id; uint8_t d[8];
    now_ms++;
    bus_isr();
    if(now_ms % 10u == 0u) ecu_tx_poll();
    for(int i = 0; i < 3; i++) if(ams_tx(&id, d)) CHECK(ecu_rx(id, d));
    ams_publish();
}
int main(void)
{
    static const char *const lines[] = {"status", "volt detail 2", "x", "1234567", "12345678",
        "a line that is quite a bit longer than one frame and still fits the AMS command buffer without being cut"};
    for(int i = 0; i < 1500; i++) world();
    ecu_fw(); CHECK(strstr(out, "boot:v3") && strstr(out, "cli:full"));
    for(loss = 0u; loss <= 90u; loss += 15u)
        for(unsigned k = 0; k < 24u; k++)
        {
            char want[200]; unsigned rows = 0; const unsigned before = executed();
            used = 0; out[0] = 0;
            CHECK(ecu_cli(lines[k % 6u]) == 0);
            CHECK(executed() == before + 1u); /* exactly once, whatever was lost */
            CHECK(!strcmp(last_line(), lines[k % 6u]));
            snprintf(want, sizeof(want), "echo %s\n", lines[k % 6u]); CHECK(strstr(out, want));
            for(char *p = out; (p = strstr(p, "row ")) != NULL; p++) { CHECK((unsigned)atoi(p + 4) == rows); rows++; }
            CHECK(rows == 120u); CHECK(!strstr(out, "lost"));
        }
    printf("AMS CLI over CAN: %u commands, %u failures\n", executed(), fails);
    return fails != 0u;
}
