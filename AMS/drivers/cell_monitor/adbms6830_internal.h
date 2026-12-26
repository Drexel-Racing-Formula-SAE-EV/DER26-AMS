#ifndef ADBMS6830_INTERNAL_H
#define ADBMS6830_INTERNAL_H

#include "drivers/cell_monitor/adbms6830_functions.h"
#include "drivers/cell_monitor/ams_spi_session.h"

static inline cell_result_t cell_from_spi(ams_spi_status_t status)
{
    switch(status)
    {
        case AMS_SPI_OK: return CELL_OK;
        case AMS_SPI_BUSY: return CELL_BUSY;
        case AMS_SPI_TIMEOUT: return CELL_TIMEOUT;
        default: return CELL_ERROR;
    }
}

static inline ams_spi_status_t cell_to_spi(cell_result_t result)
{
    switch(result)
    {
        case CELL_OK: return AMS_SPI_OK;
        case CELL_BUSY: return AMS_SPI_BUSY;
        case CELL_TIMEOUT: return AMS_SPI_TIMEOUT;
        default: return AMS_SPI_HW_ERROR;
    }
}

#define ADBMS6830_CONVERSION_POLL_TIMEOUT_US 30000u
#define ADAX_CMD_BYTE0    0x04u   /* ADAX base */
#define ADAX_CMD_BYTE1    0x10u   /* CH=00000 = all AUX/GPIO channels, OW/PUP off */

extern unsigned char shared_buf[BUFSZ];

// SPI communication
void adbms6830_set_cs(adbms6830_driver_t* dev, uint8_t state);
cell_result_t adbms6830_spi_write(adbms6830_driver_t* dev, uint8_t* data, uint16_t len, uint8_t use_cs);
cell_result_t adbms6830_spi_write_read(adbms6830_driver_t *dev, uint8_t* tx_Data, uint8_t tx_len, uint8_t* rx_data, uint16_t rx_len, uint8_t use_cs);

// Tx/Rx Utility
void adbms6830_cmd(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ]);
void adbms6830_wr48(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ], uint8_t* tx_data);
void adbms6830_rd48(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ], uint8_t* rx_data);
cell_result_t adbms6830_cmd_checked(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ]);
cell_result_t adbms6830_adcv_checked(adbms6830_driver_t *dev, RD rd, CONT cont, DCP dcp, RSTF rstf, OW_C_S owcs);
cell_result_t adbms6830_wr48_checked(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ], uint8_t* tx_data);
cell_result_t adbms6830_rd48_checked(adbms6830_driver_t* dev, uint8_t cmd[CMDSZ], uint8_t* rx_data);
/* These three do nothing on a chain that was never started: the call after them says CELL_ERROR. */
static inline void cell_lock(const adbms6830_driver_t *dev)
{
    if((dev != NULL) && (dev->port != NULL)) (void)dev->port->lock(dev->board, CELL_WAIT_FOREVER);
}

static inline void cell_unlock(const adbms6830_driver_t *dev)
{
    if((dev != NULL) && (dev->port != NULL)) dev->port->unlock(dev->board);
}

static inline uint32_t cell_now_ms(const adbms6830_driver_t *dev)
{
    return (dev != NULL) && (dev->port != NULL) ? dev->port->now_ms(dev->board) : 0u;
}

/* The bus session for the end of the chain that is in use now. */
static inline ams_spi_session_t cell_session(const adbms6830_driver_t *dev)
{
    return (ams_spi_session_t){.ops = &dev->port->spi, .context = dev->port->end(dev->board, dev->string)};
}

uint32_t adbms6830_runtime_time_us(const adbms6830_driver_t *dev);
void adbms6830_session_open(adbms6830_driver_t *dev);
void adbms6830_session_close(adbms6830_driver_t *dev);
cell_result_t adbms6830_session_require_awake(adbms6830_driver_t *dev);
cell_result_t adbms6830_poll_conversion_checked(
    adbms6830_driver_t *dev,
    const uint8_t poll_cmd[CMDSZ],
    uint32_t timeout_us,
    uint32_t *elapsed_us,
    uint32_t *clock_bytes,
    bool *observed_busy,
    bool *complete);
void adbms6830_note_counter_reset(adbms6830_driver_t *dev);
void adbms6830_note_counter_increment(adbms6830_driver_t *dev);
void adbms6830_parse_statc(adbms6830_driver_t *dev, const uint8_t *data);
void adbms6830_parse_statd(adbms6830_driver_t *dev, const uint8_t *data);
void adbms6830_parse_aux_gpio(adbms6830_driver_t *dev, uint8_t *data);
// Parsing Rx Data
void adbms6830_parse_cfga(adbms6830_driver_t* dev, uint8_t *data);
void adbms6830_parse_cfgb(adbms6830_driver_t* dev, uint8_t *data);
// Packing Tx Data
void adbms6830_pack_cfga(adbms6830_driver_t *dev);
void adbms6830_pack_cfgb(adbms6830_driver_t *dev);
void adbms6830_pack_comm(adbms6830_driver_t* dev);
void adbms6830_pack_clr_flag_data(adbms6830_driver_t* dev);
uint8_t adbms6830_cell_group_first_index(GRP group);
void adbms6830_diag_note_status(adbms6830_driver_t *dev,
                                       adbms6830_spi_op_t op,
                                       cell_result_t status);
uint16_t adbms6830_expected_ic_mask(const adbms6830_driver_t *dev);
void adbms6830_increment_u32_sat(uint32_t *value);
bool adbms6830_last_read_integrity_ok(const adbms6830_driver_t *dev);
void adbms6830_link_forget(adbms6830_driver_t *dev);
bool adbms6830_link_recent(const adbms6830_driver_t *dev,
                                uint32_t now_us, uint32_t now_ms);
uint16_t adbms6830_monitored_cell_mask(const adbms6830_driver_t *dev);
bool adbms6830_read_packet_counter_ok(const adbms6830_driver_t *dev,
                                             uint8_t current_ic);
bool adbms6830_read_packet_pec_ok(const uint8_t *data);
cell_result_t adbms6830_read_session_begin(
    adbms6830_driver_t *dev, bool *owned);
void adbms6830_read_session_end(adbms6830_driver_t *dev, bool owned);
cell_result_t adbms6830_spi_write_profile(adbms6830_driver_t *dev,
                                                    uint8_t *data,
                                                    uint16_t len,
                                                    uint8_t use_cs,
                                                    ams_spi_profile_t profile);
bool adbms6830_topology_valid(const adbms6830_driver_t *dev);
extern uint8_t adbms6830_WRCFGA[2];
extern uint8_t adbms6830_WRCFGB[2];
extern uint8_t adbms6830_RDCFGA[2];
extern uint8_t adbms6830_RDCFGB[2];
extern uint8_t adbms6830_RDCVA[2];
extern uint8_t adbms6830_RDCVB[2];
extern uint8_t adbms6830_RDCVC[2];
extern uint8_t adbms6830_RDCVD[2];
extern uint8_t adbms6830_RDCVE[2];
extern uint8_t adbms6830_RDCVF[2];
extern uint8_t adbms6830_RDSVA[2];
extern uint8_t adbms6830_RDSVB[2];
extern uint8_t adbms6830_RDSVC[2];
extern uint8_t adbms6830_RDSVD[2];
extern uint8_t adbms6830_RDSVE[2];
extern uint8_t adbms6830_RDSVF[2];
extern uint8_t adbms6830_RDAUXA[2];
extern uint8_t adbms6830_RDAUXB[2];
extern uint8_t adbms6830_RDSTATC[2];
extern uint8_t adbms6830_RDSTATD[2];
extern uint8_t adbms6830_WRPWM1[2];
extern uint8_t adbms6830_RDPWM1[2];
extern uint8_t adbms6830_WRPWM2[2];
extern uint8_t adbms6830_RDPWM2[2];
extern uint8_t adbms6830_CLRFLAG[2];
extern uint8_t adbms6830_CLOVUV[2];
extern uint8_t adbms6830_PLCADC[2];
extern uint8_t adbms6830_PLSADC[2];
extern uint8_t adbms6830_PLAUX1[2];
extern uint8_t adbms6830_WRCOMM[2];
extern uint8_t adbms6830_RDCOMM[2];
extern uint8_t adbms6830_MUTE[2];
extern uint8_t adbms6830_UNMUTE[2];
extern uint8_t adbms6830_SNAP[2];
extern uint8_t adbms6830_UNSNAP[2];
extern uint8_t adbms6830_SRST[2];

#endif
