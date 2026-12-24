/*
 * adbms6830.c
 *
 *  Created on: May 13, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Brendan Hoag
 */

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "cmsis_os2.h"

#include "drivers/cell_monitor/adbms6830_functions.h"
#include "logic/cells/thermistor_model.h"
#include "config/ams_build_profile.h"
#include "drivers/cell_monitor/ams_spi6_board.h"
#include "drivers/cell_monitor/adbms6830_internal.h"

///* =========================================================================
// * ICOMM / FCOMM nibble values (ADBMS6830 datasheet, COMM register)
// * ========================================================================= */
//#define ICOMM_START     0x6u  /* Generate I2C START then clock byte  */
//#define ICOMM_BLANK     0x0u  /* No START, continue clocking         */
//#define ICOMM_STOP      0x1u  /* Generate I2C STOP after byte        */
//#define FCOMM_ACK       0x0u  /* Master ACK                          */
//#define FCOMM_NACK_STOP 0x9u  /* Master NACK + STOP                  */
//#define I2C_WRITE       0x00u
//#define I2C_READ        0x01u
//
///* ADG728 I2C addresses (A1,A0 pins) */
#define ADG728_U2_ADDR  0x4Cu  /* TEMP0-7  -> GPIO1 */
#define ADG728_U3_ADDR  0x4Du  /* TEMP8-15 -> GPIO2 */
#define ADG728_U4_ADDR  0x4Eu  /* TEMP16-23-> GPIO3 */
//
///* ADAX channel bytes for GPIO1/2/3 (CH enum value packed into cmd[1]) */
#define ADAX_GPIO1  0x11u
#define ADAX_GPIO2  0x12u
#define ADAX_GPIO3  0x13u

#define SENSORS_PER_MUX   8u

/* WRCOMM / STCOMM copies â€” same bytes as in adg728_i2c.c but local
 * to avoid pulling in the adBms_Application layer headers here.       */
#define ICOMM_START_  0x6u
#define ICOMM_BLANK_  0x0u
#define ICOMM_STOP_   0x1u
/* For an I2C write, the ADBMS6830 must release SDA on the ninth clock so
 * the slave can pull it low for ACK.  Table 33 calls this write code
 * "Master no acknowledge" (0x8).  Using 0x0 would make the ADBMS6830 drive
 * the ACK bit low itself, preventing meaningful slave-ACK detection. */
#define FCOMM_RELEASE_FOR_SLAVE_ACK_ 0x8u
#define FCOMM_NACK_STOP_             0x9u




/* Read aux results */
uint8_t adbms6830_RDAUXA[2]        = { 0x00, 0x19 };
uint8_t adbms6830_RDAUXB[2]        = { 0x00, 0x1A };

/* Read redundant aux results */
static uint8_t RDRAXA[2]        = { 0x00, 0x1C };
static uint8_t RDRAXB[2]        = { 0x00, 0x1D };
static uint8_t RDRAXC[2]        = { 0x00, 0x1E };
static uint8_t RDRAXD[2]        = { 0x00, 0x25 };

/* GPIOs Comm commands */
uint8_t adbms6830_WRCOMM[2]        = { 0x07, 0x21 };
uint8_t adbms6830_RDCOMM[2]        = { 0x07, 0x22 };
static uint8_t STCOMM[13]       = { 0x07, 0x23, 0xB9, 0xE4 ,0x00 ,0x00 ,0x00 ,0x00 ,0x00 ,0x00 ,0x00 ,0x00 ,0x00};


/* Mux address and ADAX channel lookup by mux index (0=U2, 1=U3, 2=U4) */
static const uint8_t MUX_ADDRS[3]    = { ADG728_U2_ADDR, ADG728_U3_ADDR, ADG728_U4_ADDR };
static const uint8_t ADAX_CH[3]      = { ADAX_GPIO1,     ADAX_GPIO2,     ADAX_GPIO3     };

/* RDAUXA a_codes[] index for GPIO1/2/3 */
static const uint8_t GPIO_AUX_IDX[3] = { 0u, 1u, 2u };

static bool adbms6830_aux_code_valid(const uint8_t *packet, uint8_t gpio_ch)
{
    uint8_t byte_lo;
    uint8_t byte_hi;

    if((packet == NULL) || (gpio_ch >= ADBMS6830_MUX_COUNT))
    {
        return false;
    }

    byte_lo = (uint8_t)(gpio_ch * 2u);
    byte_hi = (uint8_t)(byte_lo + 1u);
    return !(((packet[byte_lo] == 0xFFu) && (packet[byte_hi] == 0xFFu)) ||
             ((packet[byte_lo] == 0x00u) && (packet[byte_hi] == 0x80u)));
}

void adbms6830_pack_comm(adbms6830_driver_t* dev)
{
	if(!adbms6830_topology_valid(dev))
	{
		return;
	}

	adbms6830_asic *ics = dev->ics;
	for(uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
	{
		ics[curr_ic].com.tx_data[0] = ((ics[curr_ic].comm.icomm[0] & 0x0F)  << 4  | (ics[curr_ic].comm.fcomm[0]   & 0x0F));
		ics[curr_ic].com.tx_data[1] = ((ics[curr_ic].comm.data[0] ));
		ics[curr_ic].com.tx_data[2] = ((ics[curr_ic].comm.icomm[1] & 0x0F)  << 4 ) | (ics[curr_ic].comm.fcomm[1]   & 0x0F);
		ics[curr_ic].com.tx_data[3] = ((ics[curr_ic].comm.data[1]));
		ics[curr_ic].com.tx_data[4] = ((ics[curr_ic].comm.icomm[2] & 0x0F)  << 4  | (ics[curr_ic].comm.fcomm[2]   & 0x0F));
		ics[curr_ic].com.tx_data[5] = ((ics[curr_ic].comm.data[2]));
	}
}

/* AUX-only cooperative ready polling. Primary C/S runs continuously and must
 * NEVER use PLADC as a substitute for its existing acquisition policy.
 * Readiness bits have no PEC: they permit the subsequent checked read only;
 * they do not confer measurement validity. No new conversion is issued;
 * the first poll uses the same activity-aware bridge readiness as a read. A preemption beyond the bounded window rejects it. */
static HAL_StatusTypeDef adbms6830_wait_aux_ready(adbms6830_driver_t *dev,
                                                 bool secondary,uint32_t limit_us)
{
#if !AMS_ADBMS_READY_POLL
    (void)secondary;
    return adbms6830_wait_cooperative(dev,limit_us);
#else
    if(!adbms6830_topology_valid(dev) || !dev->htim || !limit_us ||
       dev->session.coherent_snapshot_active) return HAL_ERROR;
    adbms_spi_lock();
    uint32_t start=adbms6830_runtime_time_us(dev);
    uint32_t epoch=dev->diagnostic_integrity_epoch;
    HAL_StatusTypeDef result=adbms6830_wait_cooperative(dev,secondary ? 7000u : 1000u);
    uint8_t frame[4]={0x07,secondary ? 0x1F : 0x1E,0,0};
    uint8_t response[(2u*ADBMS6830_MAX_TRACKED_ICS+7u)/8u];
    uint16_t pec=Pec15_Calc(2,frame); frame[2]=(uint8_t)(pec>>8);frame[3]=(uint8_t)pec;
    uint16_t n=(uint16_t)((2u*dev->physical_chain_count+7u)/8u);
    bool ready=false;
    if(result==HAL_OK && dev->diagnostic_integrity_epoch==epoch &&
       (uint32_t)(adbms6830_runtime_time_us(dev)-start)<limit_us+500u)
        result=adbms6830_wakeup_checked(dev);
    else if(result==HAL_OK) result=HAL_TIMEOUT;
    for(unsigned attempts=0;result==HAL_OK && attempts<32;attempts++) {
        uint32_t age=adbms6830_runtime_time_us(dev)-start;
        if(age>=limit_us+500u) {result=HAL_TIMEOUT;break;}
        /* Refuse to accept a poll from another wake/integrity epoch. */
        if(dev->diagnostic_integrity_epoch!=epoch || !adbms6830_link_recent(dev,adbms6830_runtime_time_us(dev),HAL_GetTick())) {
            result=HAL_TIMEOUT;break;
        }
        result=adbms6830_spi_write_read(dev,frame,4,response,n,1);
        if(result!=HAL_OK) break;
        adbms6830_note_counter_increment(dev);
        adbms6830_increment_u32_sat(&dev->session.aux_poll_count);
        age=adbms6830_runtime_time_us(dev)-start;
        if(age>limit_us+500u) {result=HAL_TIMEOUT;break;}
        if(response[n-1u]&1u) {ready=true;break;}
        adbms6830_increment_u32_sat(&dev->session.aux_poll_busy_count);
        if(age>=limit_us) {result=HAL_TIMEOUT;break;}
        uint32_t pause=limit_us-age;
        if(pause>250u) pause=250u;
        result=adbms6830_wait_cooperative(dev,pause);
    }
    if(result==HAL_OK && !ready) result=HAL_TIMEOUT;
    if(result!=HAL_OK) {
        adbms6830_increment_u32_sat(&dev->session.aux_poll_fail_count);
        adbms6830_link_forget(dev);
    }
    adbms_spi_unlock();
    return result;
#endif
}


/* ---------------------------------------------------------------------------
 * GPIO AUX channel mapping
 *
 * The three ADG728 mux outputs connect to:
 *   U2 â†’ GPIO1  (RDAUXA byte 0/1, a_codes[0])
 *   U3 â†’ GPIO2  (RDAUXA byte 2/3, a_codes[1])
 *   U4 â†’ GPIO3  (RDAUXA byte 4/5, a_codes[2])
 *
 * sensor_num  0â€“7  : U2, switch S1â€“S8, read from GPIO1 â†’ a_codes[0]
 * sensor_num  8â€“15 : U3, switch S1â€“S8, read from GPIO2 â†’ a_codes[1]
 * sensor_num 16â€“23 : U4, switch S1â€“S8, read from GPIO3 â†’ a_codes[2]
 * ------------------------------------------------------------------------- */

static void adbms6830_temp_debug_prepare(adbms6830_driver_t *dev,
                                         uint8_t sensor_num,
                                         bool force_aux_capture)
{
    adbms6830_temp_debug_t *dbg;
    adbms6830_temp_route_t route;

    if((dev == NULL) ||
       !adbms6830_temp_sensor_route(sensor_num, &route))
    {
        return;
    }

    dbg = &dev->temp_debug;
    memset(dbg, 0, sizeof(*dbg));

    dbg->valid = true;
    dbg->forced_aux_capture = force_aux_capture;
    dbg->sensor_num = route.sensor_num;
    dbg->mux_idx = route.mux_idx;
    dbg->switch_index = route.switch_index;
    dbg->switch_mask = route.switch_mask;
    dbg->mux_address = route.mux_address;
    dbg->gpio_channel = route.gpio_channel;
    dbg->expected_ic_mask = adbms6830_expected_ic_mask(dev);

    dbg->select_status = HAL_ERROR;
    dbg->wrc_status = HAL_ERROR;
    dbg->pre_rdcomm_status = HAL_ERROR;
    dbg->stcomm_status = HAL_ERROR;
    dbg->rdcomm_status = HAL_ERROR;
    dbg->wake_status = HAL_ERROR;
    dbg->adax_status = HAL_ERROR;
    dbg->rdaux_status = HAL_ERROR;
    dbg->overall_status = HAL_ERROR;
}


static void adbms6830_temp_debug_prepare_probe(adbms6830_driver_t *dev,
                                                uint8_t slave_addr,
                                                uint8_t data_byte)
{
    adbms6830_temp_debug_t *dbg;

    if(dev == NULL)
    {
        return;
    }

    dbg = &dev->temp_debug;
    memset(dbg, 0, sizeof(*dbg));

    dbg->valid = true;
    dbg->sensor_num = UINT8_MAX;
    dbg->mux_idx = UINT8_MAX;
    dbg->mux_address = slave_addr;
    dbg->switch_index = UINT8_MAX;
    dbg->switch_mask = data_byte;
    dbg->gpio_channel = UINT8_MAX;
    dbg->expected_ic_mask = adbms6830_expected_ic_mask(dev);

    dbg->select_status = HAL_ERROR;
    dbg->wrc_status = HAL_ERROR;
    dbg->pre_rdcomm_status = HAL_ERROR;
    dbg->stcomm_status = HAL_ERROR;
    dbg->rdcomm_status = HAL_ERROR;
    dbg->wake_status = HAL_ERROR;
    dbg->adax_status = HAL_ERROR;
    dbg->rdaux_status = HAL_ERROR;
    dbg->overall_status = HAL_ERROR;
}

static void adbms6830_invalidate_mux_selections(adbms6830_driver_t *dev)
{
    if(dev == NULL)
    {
        return;
    }

    for(uint8_t mux = 0u; mux < ADBMS6830_MUX_COUNT; mux++)
    {
        dev->mux_selection_valid_mask[mux] = 0u;
    }

    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        for(uint8_t mux = 0u; mux < ADBMS6830_MUX_COUNT; mux++)
        {
            dev->mux_selected_channel[ic][mux] = UINT8_MAX;
        }
    }
}

/* ---------------------------------------------------------------------------
 * adbms6830_gpio_i2c_write
 *
 * Issue a one-byte I2C write to a slave address via the ADBMS6830 COMM
 * register on every IC in the daisy-chain.
 * ------------------------------------------------------------------------- */
static HAL_StatusTypeDef adbms6830_gpio_i2c_write(adbms6830_driver_t *dev,
                                                   uint8_t slave_addr,
                                                   uint8_t data_byte,
                                                   uint16_t *ack_mask)
{
    HAL_StatusTypeDef status;
    uint16_t acknowledged = 0u;
    uint16_t expected_mask;

    if(ack_mask != NULL)
    {
        *ack_mask = 0u;
    }
    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);

    /* Pack COMM register: 3 slots.  FCOMM=0x8 releases SDA on each
     * ninth clock so the ADG728 can generate the address/data ACK.          *
     * Slot 0: START + address byte (write)                                 *
     * Slot 1: data byte                                                    *
     * Slot 2: STOP (data don't-care = 0xFF)                                */
    for(uint8_t curr_ic = 0u; curr_ic < (uint8_t)dev->num_ics; curr_ic++)
    {
        dev->ics[curr_ic].comm.icomm[0] = ICOMM_START_;
        dev->ics[curr_ic].comm.fcomm[0] = FCOMM_RELEASE_FOR_SLAVE_ACK_;
        dev->ics[curr_ic].comm.data[0]  = (uint8_t)(slave_addr << 1u);

        dev->ics[curr_ic].comm.icomm[1] = ICOMM_BLANK_;
        dev->ics[curr_ic].comm.fcomm[1] = FCOMM_RELEASE_FOR_SLAVE_ACK_;
        dev->ics[curr_ic].comm.data[1]  = data_byte;

        dev->ics[curr_ic].comm.icomm[2] = ICOMM_STOP_;
        dev->ics[curr_ic].comm.fcomm[2] = FCOMM_NACK_STOP_;
        dev->ics[curr_ic].comm.data[2]  = 0xFFu;
    }

    adbms6830_pack_comm(dev);

    for(uint8_t curr_ic = 0u; curr_ic < (uint8_t)dev->num_ics; curr_ic++)
    {
        for(uint8_t b = 0u; b < TX_DATA; b++)
        {
            uint8_t value = dev->ics[curr_ic].com.tx_data[b];
            shared_buf[((uint16_t)curr_ic * TX_DATA) + b] = value;
            dev->temp_debug.wrcomm_payload[curr_ic][b] = value;
        }
    }

    /* Write the COMM register, then read it back before STCOMM.  This is a
     * fail-closed service diagnostic: malformed data, PEC failure, counter
     * mismatch, or byte mismatch prevents any GPIO/I2C waveform generation. */
    status = adbms6830_wr48_checked(dev, adbms6830_WRCOMM, shared_buf);
    dev->temp_debug.wrc_status = status;
    if(status != HAL_OK)
    {
        dev->temp_debug.overall_status = status;
        return status;
    }

#if AMS_HW_BRINGUP
    status = adbms6830_rd48_checked(dev, adbms6830_RDCOMM, shared_buf);
    dev->temp_debug.pre_rdcomm_status = status;
    dev->temp_debug.pre_comm_pec_pass_mask = dev->health.last_pec_pass_mask;
    dev->temp_debug.pre_comm_pec_fail_mask = dev->health.last_pec_fail_mask;
    dev->temp_debug.pre_comm_counter_mismatch_mask =
        dev->health.last_cmd_counter_mismatch_mask;

    for(uint8_t curr_ic = 0u; curr_ic < (uint8_t)dev->num_ics; curr_ic++)
    {
        uint16_t bit = (uint16_t)(1u << curr_ic);
        const uint8_t *packet = &shared_buf[(uint16_t)curr_ic * RX_DATA];
        bool transport_valid =
            ((dev->temp_debug.pre_comm_pec_pass_mask & bit) != 0u) &&
            ((dev->temp_debug.pre_comm_counter_mismatch_mask & bit) == 0u);

        memcpy(dev->temp_debug.pre_rdcomm_packet[curr_ic], packet, RX_DATA);
        if(transport_valid &&
           (memcmp(packet,
                   dev->temp_debug.wrcomm_payload[curr_ic],
                   TX_DATA) == 0))
        {
            dev->temp_debug.pre_comm_match_mask |= bit;
        }
    }

    if((status != HAL_OK) ||
       (dev->temp_debug.pre_comm_match_mask != expected_mask))
    {
        dev->temp_debug.overall_status =
            (status != HAL_OK) ? status : HAL_ERROR;
        return dev->temp_debug.overall_status;
    }
#else
    /* Preserve the established production timing. The extra WRCOMM readback
     * is a controlled-bench diagnostic only. */
    dev->temp_debug.pre_rdcomm_status = HAL_OK;
    dev->temp_debug.pre_comm_match_mask = expected_mask;
#endif

    /* Exactly one explicit STCOMM transaction is issued for a tempsns CLI
     * request. Automatic mux scans are separately disabled in the bench
     * profile, so this path cannot retry in the background. */
    dev->temp_debug.stcomm_attempted = true;
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_STCOMM;
    }
    status = dev->session.active ? adbms6830_session_require_awake(dev) :
                                   adbms6830_wakeup_checked(dev);
    if(status == HAL_OK)
    {
        status = adbms6830_spi_write_profile(dev, STCOMM, sizeof(STCOMM), 1u, AMS_SPI_COMM);
    }
    dev->temp_debug.stcomm_status = status;
    if(status != HAL_OK)
    {
        dev->temp_debug.overall_status = status;
        return status;
    }
    adbms6830_note_counter_increment(dev);

    /* Read the post-transaction COMM image.  Keep PEC and command-counter
     * failures separate so a valid all-zero packet is not misreported as a
     * generic transport failure. */
    status = adbms6830_rd48_checked(dev, adbms6830_RDCOMM, shared_buf);
    dev->temp_debug.rdcomm_status = status;
    dev->temp_debug.comm_pec_pass_mask = dev->health.last_pec_pass_mask;
    dev->temp_debug.comm_pec_fail_mask = dev->health.last_pec_fail_mask;
    dev->temp_debug.comm_counter_mismatch_mask =
        dev->health.last_cmd_counter_mismatch_mask;
    if(status != HAL_OK)
    {
        dev->temp_debug.overall_status = status;
        return status;
    }

    for(uint8_t curr_ic = 0u; curr_ic < (uint8_t)dev->num_ics; curr_ic++)
    {
        uint16_t bit = (uint16_t)(1u << curr_ic);
        const uint8_t *packet = &shared_buf[(uint16_t)curr_ic * RX_DATA];
        bool transport_valid =
            ((dev->temp_debug.comm_pec_pass_mask & bit) != 0u) &&
            ((dev->temp_debug.comm_counter_mismatch_mask & bit) == 0u);
        bool address_ack =
            adbms6830_comm_address_acknowledged(packet);
        bool data_ack =
            adbms6830_comm_data_acknowledged(packet);

        memcpy(dev->temp_debug.rdcomm_packet[curr_ic], packet, RX_DATA);
        if(transport_valid)
        {
            dev->temp_debug.comm_transport_valid_mask |= bit;
        }
        if(address_ack)
        {
            dev->temp_debug.address_ack_mask |= bit;
        }
        if(data_ack)
        {
            dev->temp_debug.data_ack_mask |= bit;
        }

        if(transport_valid &&
           adbms6830_comm_write_acknowledged(packet))
        {
            acknowledged |= bit;
        }
    }

    dev->temp_debug.acknowledged_mask = acknowledged;
    if(ack_mask != NULL)
    {
        *ack_mask = acknowledged;
    }

    status = (acknowledged == expected_mask) ? HAL_OK : HAL_ERROR;
    dev->temp_debug.overall_status = status;
    return status;
}

/* ---------------------------------------------------------------------------
 * adbms6830_parse_aux_gpio
 *
 * Extract GPIO1/2/3 raw codes from an RDAUXA response buffer and store them
 * into ax_.a_codes[0..2] for each IC.
 * ------------------------------------------------------------------------- */
//static void adbms6830_parse_aux_gpio(adbms6830_driver_t *dev, uint8_t *data)
//{
//    for (uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
//    {
//        uint8_t *d = &data[curr_ic * RX_DATA];
//
//        /* GPIO1 = AUX channel 0, GPIO2 = channel 1, GPIO3 = channel 2     */
//        dev->ics[curr_ic].aux.a_codes[0] = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
//        dev->ics[curr_ic].aux.a_codes[1] = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8u));
//        dev->ics[curr_ic].aux.a_codes[2] = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8u));
//
//        /* PEC + command counter */
//        uint16_t received_pec = (uint16_t)(((d[RX_DATA - 2u] & 0x03u) << 8u) | d[RX_DATA - 1u]);
//        uint16_t calc_pec     = pec10_calc(1, RX_DATA - 2, d);
//        dev->ics[curr_ic].cccrc.cmd_cntr = d[RX_DATA - 2u] >> 2u;
//        dev->ics[curr_ic].cccrc.aux_pec  = (received_pec != calc_pec) ? 1u : 0u;
//    }
//}

void adbms6830_parse_aux_gpio(adbms6830_driver_t *dev, uint8_t *data)
{
    if(!adbms6830_topology_valid(dev) || (data == NULL))
    {
        return;
    }

    #define IS_VALID_CODE(lo, hi) \
        (!((d[lo] == 0xFFu) && (d[hi] == 0xFFu)) && \
         !((d[lo] == 0x00u) && (d[hi] == 0x80u)))

    #define STORE_AUX(idx, byte_lo, byte_hi)                                        \
    do {                                                                            \
        if (IS_VALID_CODE(byte_lo, byte_hi)) {                                      \
            dev->ics[curr_ic].aux.a_codes[idx] =                                    \
                (int16_t)((uint16_t)d[byte_lo] | ((uint16_t)d[byte_hi] << 8u));    \
        }                                                                           \
    } while(0)

    for (uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
    {
        uint8_t *d = &data[curr_ic * RX_DATA];

        uint16_t received_pec = (uint16_t)(((d[RX_DATA - 2u] & 0x03u) << 8u) | d[RX_DATA - 1u]);
        uint16_t calc_pec     = pec10_calc(1, RX_DATA - 2, d);
        dev->ics[curr_ic].cccrc.cmd_cntr = d[RX_DATA - 2u] >> 2u;
        dev->ics[curr_ic].cccrc.aux_pec  = (received_pec != calc_pec) ? 1u : 0u;

        if(dev->ics[curr_ic].cccrc.aux_pec ||
           !adbms6830_read_packet_counter_ok(dev, curr_ic))
        {
            continue;
        }

        STORE_AUX(0, 0, 1);
        STORE_AUX(1, 2, 3);
        STORE_AUX(2, 4, 5);
    }

    #undef STORE_AUX
    #undef IS_VALID_CODE
}

/* ---------------------------------------------------------------------------
 * adbms6830_read_temp_raw
 *
 * Select temperature sensor <sensor_num> (0â€“23) via its ADG728 mux, trigger
 * a single AUX conversion, read back the GPIO voltage, and store the raw
 * 16-bit ADC code into dev->ics[ic_idx].temp.raw[sensor_num].
 *
 * The ADG728 mapping is:
 *   sensor  0â€“7  â†’ U2 (0x4C), output on GPIO1 â†’ a_codes[0]
 *   sensor  8â€“15 â†’ U3 (0x4D), output on GPIO2 â†’ a_codes[1]
 *   sensor 16â€“23 â†’ U4 (0x4E), output on GPIO3 â†’ a_codes[2]
 *
 * @param ic_idx     Index of the target IC in dev->ics[]
 * @param sensor_num Temperature sensor index (0â€“23)
 * @param out_raw    Pointer to receive the raw ADC code (may be NULL)
 * @return  0 on success, -1 if arguments are out of range
 * ------------------------------------------------------------------------- */
int adbms6830_read_temp_raw(adbms6830_driver_t *dev,
                            uint8_t ic_idx,
                            uint8_t sensor_num,
                            int16_t *out_raw)
{
    uint32_t sensor_bit;

    if(!adbms6830_topology_valid(dev) ||
       (ic_idx >= (uint8_t)dev->num_ics) ||
       (sensor_num >= ADBMS6830_TEMP_SENSOR_COUNT) ||
       (out_raw == NULL))
    {
        return -1;
    }

    if(mux_set_channel(dev, sensor_num) != 0)
    {
        return -1;
    }
    if(adbms6830_wait_cooperative(dev, 3000u) != HAL_OK)
    {
        return -1;
    }

    if(mux_read_gpio_voltage(dev, sensor_num) != 0)
    {
        return -1;
    }

    sensor_bit = (uint32_t)(1UL << sensor_num);
    if((dev->last_temp_updated_mask[ic_idx] & sensor_bit) == 0u)
    {
        return -1;
    }

    *out_raw = dev->ics[ic_idx].temp.raw[sensor_num];
    return 0;
}

/* ---------------------------------------------------------------------------
 * mux_read_gpio_voltage
 *
 * Full cycle for a single temperature sensor:
 *   1. Select <sensor_num> on the appropriate ADG728 via I2C COMM.
 *   2. Trigger an AUX ADC conversion.
 *   3. Read back the GPIO voltage (RDAUXA).
 *   4. Store the raw code in dev->ics[ic_idx].temp.raw[sensor_num].
 *
 * All ICs in the daisy-chain receive the same mux command (broadcast), and
 * the raw result is stored per-IC.
 *
 * @param ic_idx     IC to store the result for (0 â€¦ num_ics-1)
 * @param sensor_num Sensor index 0â€“23
 * @return  0 on success, -1 if arguments are out of range
 * ------------------------------------------------------------------------- */

//int mux_read_gpio_voltage(adbms6830_driver_t *dev, uint8_t sensor_num)
//{
//    if (sensor_num >= 24u)
//    {
//        return -1;
//    }
//
////    uint8_t mux_idx    = sensor_num / SENSORS_PER_MUX;
////    uint8_t sw_pos     = sensor_num % SENSORS_PER_MUX;
////    uint8_t sw_mask    = (uint8_t)(1u << sw_pos);
////    uint8_t slave_addr = MUX_ADDRS[mux_idx];
////    uint8_t gpio_ch    = GPIO_AUX_IDX[mux_idx];
////
////    uint8_t sensor_num_n = (sensor_num + 1) % 24;
////    uint8_t mux_idx_n    = sensor_num_n / SENSORS_PER_MUX;
////	uint8_t sw_pos_n     = sensor_num_n % SENSORS_PER_MUX;
////	uint8_t sw_mask_n    = (uint8_t)(1u << sw_pos);
////	uint8_t slave_addr_n = MUX_ADDRS[mux_idx_n];
////
////    uint8_t adax_cmd[2] = { ADAX_CMD_BYTE0, ADAX_CH[mux_idx] };
//////    adbms6830_wakeup(dev);
////
////    adbms6830_cmd(dev, adax_cmd);
////    adbms6830_wait_cooperative(dev, 4000u);
////
////    adbms6830_rd48(dev, RDAUXA, shared_buf);
////    adbms6830_parse_aux_gpio(dev, shared_buf);
////
////    /* Store result for every IC in the chain */
////    for (uint8_t ic = 0; ic < dev->num_ics; ic++)
////    {
////        dev->ics[ic].temp.raw[sensor_num] = dev->ics[ic].aux.a_codes[gpio_ch];
////    }
////
////    adbms6830_gpio_i2c_write(dev, slave_addr_n, sw_mask_n);
////	adbms6830_wait_cooperative(dev, 3000u);
////
////
////    return 0;
//
//    /* Current sensor MUX config */
//    uint8_t mux_idx    = sensor_num / SENSORS_PER_MUX;
//    uint8_t sw_pos     = sensor_num % SENSORS_PER_MUX;
//    uint8_t sw_mask    = (uint8_t)(1u << sw_pos);
//    uint8_t slave_addr = MUX_ADDRS[mux_idx];
//    uint8_t gpio_ch    = GPIO_AUX_IDX[mux_idx];
//
//    /* Next sensor MUX config â€” written after the read to pre-stage for timing */
//    uint8_t sensor_num_n = (sensor_num + 1u) % 24u;
//    uint8_t mux_idx_n    = sensor_num_n / SENSORS_PER_MUX;
//    uint8_t sw_pos_n     = sensor_num_n % SENSORS_PER_MUX;
//    uint8_t sw_mask_n    = (uint8_t)(1u << sw_pos_n);   // BUG FIX: was sw_pos, not sw_pos_n
//    uint8_t slave_addr_n = MUX_ADDRS[mux_idx_n];
//
//    /* Trigger ADC conversion on the current GPIO channel */
//    uint8_t adax_cmd[2] = { ADAX_CMD_BYTE0, ADAX_CH[mux_idx] };
//    adbms6830_wakeup(dev);
//	adbms6830_cmd(dev, adax_cmd);
//    adbms6830_wait_cooperative(dev, 4000u);
//
//    /* Read back and parse the auxiliary GPIO result */
//    adbms6830_rd48(dev, RDAUXA, shared_buf);
//    adbms6830_parse_aux_gpio(dev, shared_buf);
//
//    /* Store raw ADC result for every IC in the chain */
//    for (uint8_t ic = 0; ic < dev->num_ics; ic++)
//    {
//        dev->ics[ic].temp.raw[sensor_num] = dev->ics[ic].aux.a_codes[gpio_ch];
//    }
//
//    /* Pre-stage the next MUX channel over I2C so it's settled before the next read */
//    adbms6830_gpio_i2c_write(dev, slave_addr_n, sw_mask_n);
//
//    return 0;
//}

int mux_set_channel(adbms6830_driver_t *dev, uint8_t sensor_num)
{
    HAL_StatusTypeDef status;
    uint16_t ack_mask = 0u;

    if(!adbms6830_topology_valid(dev) ||
       (sensor_num >= ADBMS6830_TEMP_SENSOR_COUNT))
    {
        return -1;
    }

    adbms6830_temp_debug_prepare(dev, sensor_num, false);

    uint8_t mux_idx    = sensor_num / SENSORS_PER_MUX;
    uint8_t sw_pos     = sensor_num % SENSORS_PER_MUX;
    uint8_t sw_mask    = (uint8_t)(1u << sw_pos);
    uint8_t slave_addr = MUX_ADDRS[mux_idx];

    dev->mux_selection_valid_mask[mux_idx] = 0u;
    status = adbms6830_gpio_i2c_write(dev, slave_addr, sw_mask, &ack_mask);

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        uint16_t bit = (uint16_t)(1u << ic);
        if((ack_mask & bit) != 0u)
        {
            dev->mux_selected_channel[ic][mux_idx] = sw_pos;
            dev->mux_selection_valid_mask[mux_idx] |= bit;
        }
        else
        {
            dev->mux_selected_channel[ic][mux_idx] = UINT8_MAX;
        }
    }

    dev->temp_debug.select_status = status;
    dev->temp_debug.overall_status = status;
    return (status == HAL_OK) ? 0 : -1;
}


static HAL_StatusTypeDef adbms6830_capture_aux_gpio_for_sensor(
    adbms6830_driver_t *dev,
    uint8_t sensor_num,
    bool require_acknowledged_selection,
    bool publish_sample)
{
    HAL_StatusTypeDef status;
    uint16_t selected_mask = 0u;
    uint16_t updated_mask = 0u;
    uint32_t sensor_bit;

    if(!adbms6830_topology_valid(dev) ||
       (sensor_num >= ADBMS6830_TEMP_SENSOR_COUNT))
    {
        return HAL_ERROR;
    }

    uint8_t mux_idx = sensor_num / SENSORS_PER_MUX;
    uint8_t sw_pos = sensor_num % SENSORS_PER_MUX;
    uint8_t gpio_ch = GPIO_AUX_IDX[mux_idx];
    sensor_bit = (uint32_t)(1UL << sensor_num);

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        uint16_t bit = (uint16_t)(1u << ic);
        if(publish_sample)
        {
            dev->last_temp_updated_mask[ic] &= ~sensor_bit;
        }
        if(((dev->mux_selection_valid_mask[mux_idx] & bit) != 0u) &&
           (dev->mux_selected_channel[ic][mux_idx] == sw_pos))
        {
            selected_mask |= bit;
        }
    }

    dev->temp_debug.selected_mask = selected_mask;

    if(require_acknowledged_selection && (selected_mask == 0u))
    {
        dev->temp_debug.overall_status = HAL_ERROR;
        return HAL_ERROR;
    }

    status = adbms6830_prepare_reference(dev);
    if(status != HAL_OK || !dev->wake.aux_no_soak)
    {
        dev->temp_debug.overall_status = (status != HAL_OK) ? status : HAL_ERROR;
        return dev->temp_debug.overall_status;
    }
    /* Single GPIO AUX: minimum update rate 0.9 kHz => 1112 us.
     * 1250 us includes margin; REFON mature and SOAKON=0 were verified. */
    uint8_t adax_cmd[2] = { ADAX_CMD_BYTE0, ADAX_CH[mux_idx] };
    /* Conservative age includes wake, command and conversion time. */
    uint32_t capture_tick = osKernelGetTickCount();
    status = adbms6830_wakeup_checked(dev);
    dev->temp_debug.wake_status = status;
    if(status == HAL_OK)
    {
        status = adbms6830_cmd_checked(dev, adax_cmd);
    }
    dev->temp_debug.adax_status = status;
    if(status != HAL_OK)
    {
        dev->temp_debug.overall_status = status;
        return status;
    }
    adbms6830_increment_u32_sat(&dev->session.aux_short_wait_count);
    if(adbms6830_wait_aux_ready(dev, false, 1250u) != HAL_OK)
    {
        dev->temp_debug.overall_status = HAL_TIMEOUT;
        return HAL_TIMEOUT;
    }

    /* Read back and parse the auxiliary GPIO result */
    status = adbms6830_rd48_checked(dev, adbms6830_RDAUXA, shared_buf);
    dev->temp_debug.rdaux_status = status;
    dev->temp_debug.aux_pec_pass_mask = dev->health.last_pec_pass_mask;
    dev->temp_debug.aux_pec_fail_mask = dev->health.last_pec_fail_mask;
    dev->temp_debug.aux_counter_mismatch_mask =
        dev->health.last_cmd_counter_mismatch_mask;
    if(status != HAL_OK)
    {
        dev->temp_debug.overall_status = status;
        return status;
    }
    adbms6830_parse_aux_gpio(dev, shared_buf);

    /* Publish only readings whose mux selection, transport, command counter,
     * PEC, and AUX code are all valid for this exact sensor. */
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        uint16_t bit = (uint16_t)(1u << ic);
        const uint8_t *packet = &shared_buf[(uint16_t)ic * RX_DATA];
        bool transport_valid = ((dev->health.last_pec_pass_mask & bit) != 0u) &&
                               ((dev->health.last_cmd_counter_mismatch_mask & bit) == 0u);
        bool code_valid = adbms6830_aux_code_valid(packet, gpio_ch);

        memcpy(dev->temp_debug.rdaux_packet[ic], packet, RX_DATA);
        if(transport_valid)
        {
            dev->temp_debug.aux_transport_valid_mask |= bit;
        }
        if(code_valid)
        {
            dev->temp_debug.aux_code_valid_mask |= bit;
        }

        if(publish_sample &&
           ((selected_mask & bit) != 0u) &&
           transport_valid &&
           code_valid)
        {
            uint8_t byte_lo = (uint8_t)(gpio_ch * 2u);
            int16_t raw = (int16_t)((uint16_t)packet[byte_lo] |
                                    ((uint16_t)packet[byte_lo + 1u] << 8u));
            dev->ics[ic].temp.raw[sensor_num] = raw;
            dev->temp_capture_tick_ms[ic][sensor_num] = capture_tick;
            dev->temp_sample_generation[ic][sensor_num]++;
            dev->temp_capture_tick_valid_mask[ic] |= sensor_bit;
            dev->last_temp_updated_mask[ic] |= sensor_bit;
            updated_mask |= bit;
        }
    }

    dev->temp_debug.updated_mask = updated_mask;

    if(publish_sample)
    {
        status = (updated_mask == adbms6830_expected_ic_mask(dev)) ? HAL_OK : HAL_ERROR;
    }
    else
    {
        uint16_t valid_raw_mask = (uint16_t)(dev->temp_debug.aux_transport_valid_mask &
                                             dev->temp_debug.aux_code_valid_mask);
        status = (valid_raw_mask == adbms6830_expected_ic_mask(dev)) ? HAL_OK : HAL_ERROR;
    }

    dev->temp_debug.overall_status = status;
    return status;
}


static int16_t adbms6830_code_delta_mv(int16_t a, int16_t b)
{
    int32_t delta = (int32_t)a - (int32_t)b;
    uint32_t magnitude;
    uint32_t millivolts;

    if(delta < 0)
    {
        delta = -delta;
    }
    magnitude = (uint32_t)delta;
    /* Both AUX and AUX2 result registers are normalized to the primary AUX
     * weight of 150 uV/bit, so compare the two paths in the physical mV
     * domain rather than comparing unequal native converter resolutions. */
    millivolts = ((magnitude * 150u) + 500u) / 1000u;
    return (millivolts > (uint32_t)INT16_MAX) ? INT16_MAX : (int16_t)millivolts;
}

static HAL_StatusTypeDef adbms6830_read_selected_auxa_raw(
    adbms6830_driver_t *dev,
    uint8_t gpio_ch,
    int16_t raw_out[ADBMS6830_MAX_TRACKED_ICS],
    uint16_t *valid_mask_out)
{
    HAL_StatusTypeDef status;
    uint16_t expected_mask;
    uint16_t valid_mask = 0u;

    if(!adbms6830_topology_valid(dev) ||
       (gpio_ch >= 3u) || (raw_out == NULL) || (valid_mask_out == NULL))
    {
        return HAL_ERROR;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);
    memset(raw_out, 0, sizeof(int16_t) * ADBMS6830_MAX_TRACKED_ICS);
    *valid_mask_out = 0u;

    status = adbms6830_rd48_checked(dev, adbms6830_RDAUXA, shared_buf);
    if(status != HAL_OK)
    {
        return status;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        uint16_t bit = (uint16_t)(1u << ic);
        const uint8_t *packet = &shared_buf[(uint16_t)ic * RX_DATA];
        bool transport_valid = ((dev->health.last_pec_pass_mask & bit) != 0u) &&
                               ((dev->health.last_cmd_counter_mismatch_mask & bit) == 0u);
        bool code_valid = adbms6830_aux_code_valid(packet, gpio_ch);
        uint8_t byte_lo = (uint8_t)(gpio_ch * 2u);

        if(transport_valid && code_valid)
        {
            raw_out[ic] = (int16_t)((uint16_t)packet[byte_lo] |
                                    ((uint16_t)packet[byte_lo + 1u] << 8u));
            valid_mask |= bit;
        }
    }

    *valid_mask_out = valid_mask;
    return (valid_mask == expected_mask) ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef adbms6830_capture_aux2_gpio_for_sensor(
    adbms6830_driver_t *dev,
    uint8_t sensor_num,
    int16_t raw_out[ADBMS6830_MAX_TRACKED_ICS],
    uint16_t *valid_mask_out)
{
    HAL_StatusTypeDef status;
    uint8_t mux_idx;
    uint8_t sw_pos;
    uint8_t gpio_ch;
    uint8_t adax2_cmd[2];
    uint16_t selected_mask = 0u;
    uint16_t valid_mask = 0u;
    uint16_t expected_mask;

    if(!adbms6830_topology_valid(dev) ||
       (sensor_num >= ADBMS6830_TEMP_SENSOR_COUNT) ||
       (raw_out == NULL) || (valid_mask_out == NULL))
    {
        return HAL_ERROR;
    }

    mux_idx = sensor_num / SENSORS_PER_MUX;
    sw_pos = sensor_num % SENSORS_PER_MUX;
    gpio_ch = GPIO_AUX_IDX[mux_idx];
    expected_mask = adbms6830_expected_ic_mask(dev);

    memset(raw_out, 0, sizeof(int16_t) * ADBMS6830_MAX_TRACKED_ICS);
    *valid_mask_out = 0u;

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        uint16_t bit = (uint16_t)(1u << ic);
        if(((dev->mux_selection_valid_mask[mux_idx] & bit) != 0u) &&
           (dev->mux_selected_channel[ic][mux_idx] == sw_pos))
        {
            selected_mask |= bit;
        }
    }
    if(selected_mask != expected_mask)
    {
        return HAL_ERROR;
    }

    /* ADAX2 command is 0x400 + CH[3:0]. ADAX_CH carries the matching ADAX
     * GPIO selector in its low nibble, so strip ADAX's mode bits here. */
    adax2_cmd[0] = 0x04u;
    adax2_cmd[1] = (uint8_t)(ADAX_CH[mux_idx] & 0x0Fu);

    status = adbms6830_prepare_reference(dev);
    if(status == HAL_OK)
    {
        status = adbms6830_cmd_checked(dev, adax2_cmd);
    }
    if(status == HAL_OK)
    {
        /* AUX2 minimum update rate is 110 Hz, not nominal 125 Hz.
         * 10 ms covers 9.091 ms plus margin; the reference is already ready. */
        status = adbms6830_wait_aux_ready(dev, true, 10000u);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_rd48_checked(dev, RDRAXA, shared_buf);
    }
    if(status != HAL_OK)
    {
        return status;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        uint16_t bit = (uint16_t)(1u << ic);
        const uint8_t *packet = &shared_buf[(uint16_t)ic * RX_DATA];
        bool transport_valid = ((dev->health.last_pec_pass_mask & bit) != 0u) &&
                               ((dev->health.last_cmd_counter_mismatch_mask & bit) == 0u);
        bool code_valid = adbms6830_aux_code_valid(packet, gpio_ch);
        uint8_t byte_lo = (uint8_t)(gpio_ch * 2u);

        if(((selected_mask & bit) != 0u) && transport_valid && code_valid)
        {
            int16_t raw = (int16_t)((uint16_t)packet[byte_lo] |
                                    ((uint16_t)packet[byte_lo + 1u] << 8u));
            dev->ics[ic].raux.ra_codes[gpio_ch] = raw;
            raw_out[ic] = raw;
            valid_mask |= bit;
        }
    }

    *valid_mask_out = valid_mask;
    return (valid_mask == expected_mask) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef adbms6830_run_aux2_redundancy(adbms6830_driver_t *dev,
                                                 uint8_t sensor_num)
{
#if AMS_ENABLE_ADBMS_AUX2_REDUNDANCY
    HAL_StatusTypeDef status;
    int16_t primary_raw[ADBMS6830_MAX_TRACKED_ICS] = {0};
    int16_t redundant_raw[ADBMS6830_MAX_TRACKED_ICS] = {0};
    uint16_t aux2_valid_mask = 0u;
    uint16_t expected_mask;
    uint8_t mux_idx;
    uint8_t gpio_ch;

    if(!adbms6830_topology_valid(dev) ||
       (sensor_num >= ADBMS6830_TEMP_SENSOR_COUNT))
    {
        return HAL_ERROR;
    }

    dev->aux2_health.sensor = sensor_num;
    dev->aux2_health.valid_mask = 0u;
    dev->aux2_health.disagree_mask = 0u;
    memset(dev->aux2_health.aux_raw, 0, sizeof(dev->aux2_health.aux_raw));
    memset(dev->aux2_health.aux2_raw, 0, sizeof(dev->aux2_health.aux2_raw));
    memset(dev->aux2_health.delta_mv, 0, sizeof(dev->aux2_health.delta_mv));
    adbms6830_increment_u32_sat(&dev->aux2_health.count);

    expected_mask = adbms6830_expected_ic_mask(dev);
    mux_idx = sensor_num / SENSORS_PER_MUX;
    gpio_ch = GPIO_AUX_IDX[mux_idx];

    status = (mux_set_channel(dev, sensor_num) == 0) ? HAL_OK : HAL_ERROR;
    if(status == HAL_OK)
    {
        status = adbms6830_wait_cooperative(dev, 3000u);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_capture_aux_gpio_for_sensor(dev,
                                                       sensor_num,
                                                       true,
                                                       false);
    }
    if(status == HAL_OK)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            primary_raw[ic] = dev->ics[ic].aux.a_codes[gpio_ch];
        }
        status = adbms6830_capture_aux2_gpio_for_sensor(dev,
                                                        sensor_num,
                                                        redundant_raw,
                                                        &aux2_valid_mask);
    }

    if(status == HAL_OK)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            uint16_t bit = (uint16_t)(1u << ic);
            int16_t delta_mv = adbms6830_code_delta_mv(primary_raw[ic],
                                                       redundant_raw[ic]);
            dev->aux2_health.aux_raw[ic] = primary_raw[ic];
            dev->aux2_health.aux2_raw[ic] = redundant_raw[ic];
            dev->aux2_health.delta_mv[ic] = delta_mv;
            if((aux2_valid_mask & bit) != 0u)
            {
                dev->aux2_health.valid_mask |= bit;
                if((uint16_t)delta_mv > AMS_ADBMS_AUX2_COMPARE_THRESHOLD_MV)
                {
                    dev->aux2_health.disagree_mask |= bit;
                }
            }
        }
        status = ((dev->aux2_health.valid_mask == expected_mask) &&
                  (dev->aux2_health.disagree_mask == 0u)) ? HAL_OK : HAL_ERROR;
    }

    if(status != HAL_OK)
    {
        adbms6830_increment_u32_sat(&dev->aux2_health.fail_count);
    }
    return status;
#else
    (void)dev;
    (void)sensor_num;
    return HAL_OK;
#endif
}

static HAL_StatusTypeDef adbms6830_thermistor_measure(adbms6830_driver_t *dev,
                                                      uint8_t sensor_num, uint8_t mode)
{
#if AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG
    HAL_StatusTypeDef status = HAL_OK;
    HAL_StatusTypeDef restore_status = HAL_OK;
    HAL_StatusTypeDef recovery_status = HAL_ERROR;
    cfa6830_ production_cfga[ADBMS6830_MAX_TRACKED_ICS];
    int16_t baseline[ADBMS6830_MAX_TRACKED_ICS] = {0};
    int16_t pulldown[ADBMS6830_MAX_TRACKED_ICS] = {0};
    int16_t pullup[ADBMS6830_MAX_TRACKED_ICS] = {0};
    int16_t recovery[ADBMS6830_MAX_TRACKED_ICS] = {0};
    uint16_t baseline_valid_mask = 0u;
    uint16_t pulldown_valid_mask = 0u;
    uint16_t pullup_valid_mask = 0u;
    uint16_t recovery_valid_mask = 0u;
    uint16_t expected_mask;
    uint8_t mux_idx;
    uint8_t gpio_ch;
    uint8_t adax_ow_down_cmd[2];
    uint8_t adax_ow_up_cmd[2];
    bool diagnostic_cfga_written = false;
    bool pull_up=(mode==1u);

    if(!adbms6830_topology_valid(dev) ||
       (sensor_num >= ADBMS6830_TEMP_SENSOR_COUNT))
    {
        return HAL_ERROR;
    }

    dev->therm_ow_health.sensor = sensor_num;
    dev->therm_ow_health.valid_mask = 0u;
    dev->therm_ow_health.suspect_mask = 0u;
    memset(dev->therm_ow_health.pullup_baseline_raw,0,sizeof(dev->therm_ow_health.pullup_baseline_raw));
    memset(dev->therm_ow_health.baseline_raw, 0,
           sizeof(dev->therm_ow_health.baseline_raw));
    memset(dev->therm_ow_health.pulldown_raw, 0,
           sizeof(dev->therm_ow_health.pulldown_raw));
    memset(dev->therm_ow_health.pullup_raw, 0,
           sizeof(dev->therm_ow_health.pullup_raw));
    memset(dev->therm_ow_health.recovery_raw, 0,
           sizeof(dev->therm_ow_health.recovery_raw));
    memset(dev->therm_ow_health.pulldown_delta_mv, 0,
           sizeof(dev->therm_ow_health.pulldown_delta_mv));
    memset(dev->therm_ow_health.pullup_delta_mv, 0,
           sizeof(dev->therm_ow_health.pullup_delta_mv));
    memset(dev->therm_ow_health.recovery_delta_mv, 0,
           sizeof(dev->therm_ow_health.recovery_delta_mv));


    expected_mask = adbms6830_expected_ic_mask(dev);
    mux_idx = sensor_num / SENSORS_PER_MUX;
    gpio_ch = GPIO_AUX_IDX[mux_idx];

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        production_cfga[ic] = dev->ics[ic].tx_cfga;
    }

    status = (mux_set_channel(dev, sensor_num) == 0) ? HAL_OK : HAL_ERROR;
    if(status == HAL_OK)
    {
        status = adbms6830_wait_cooperative(dev, 3000u);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_capture_aux_gpio_for_sensor(dev,
                                                       sensor_num,
                                                       true,
                                                       false);
    }
    if(status == HAL_OK)
    {
        baseline_valid_mask = expected_mask;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            baseline[ic] = dev->ics[ic].aux.a_codes[gpio_ch];
        }

        /* The current source must be present before the ADC samples if this is
         * to diagnose high-resistance/open wiring. Waiting after an immediate
         * conversion is not a soak. Temporarily enable the silicon's maximum
         * short-range ~4.1 ms AUX soak, then restore the exact production CFGA
         * before normal temperature publication resumes. */
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            dev->ics[ic].tx_cfga = production_cfga[ic];
            dev->ics[ic].tx_cfga.soakon = 1u;
            dev->ics[ic].tx_cfga.owrng = 0u;
            dev->ics[ic].tx_cfga.owa = 7u;
        }
        diagnostic_cfga_written = true; /* Even a failed write may reach some ICs. */
        status = adbms6830_wrcfga_checked(dev);
    }

    /* ADAX: command bit OW=1. PUP=0 uses the pull-down source; PUP=1 uses
     * pull-up. ADAX_CH supplies the selected GPIO/mux output. */
    adax_ow_down_cmd[0] = (uint8_t)(ADAX_CMD_BYTE0 | 0x01u);
    adax_ow_down_cmd[1] = ADAX_CH[mux_idx];
    adax_ow_up_cmd[0] = (uint8_t)(ADAX_CMD_BYTE0 | 0x01u);
    adax_ow_up_cmd[1] = (uint8_t)(ADAX_CH[mux_idx] | 0x80u);

    if(status == HAL_OK)
    {
        status = adbms6830_wakeup_checked(dev);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_cmd_checked(dev, pull_up ? adax_ow_up_cmd : adax_ow_down_cmd);
    }
    if(status == HAL_OK)
    {
        /* 4.1 ms programmed soak + ~1 ms AUX conversion + margin. */
        status = adbms6830_wait_cooperative(dev, 6000u);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_read_selected_auxa_raw(dev, gpio_ch,
                                                  pull_up ? pullup : pulldown,
                                                  pull_up ? &pullup_valid_mask : &pulldown_valid_mask);
    }

    /* With enough scan budget, retain the original compact pair: one
     * production/config restore, two stimuli, and fewer bus wakes. */
    if(mode==2u && status==HAL_OK) status=adbms6830_cmd_checked(dev,adax_ow_up_cmd);
    if(mode==2u && status==HAL_OK) status=adbms6830_wait_cooperative(dev,6000u);
    if(mode==2u && status==HAL_OK)
        status=adbms6830_read_selected_auxa_raw(dev,gpio_ch,pullup,&pullup_valid_mask);

    /* Restore the exact production CFGA even when the stimulus failed. A
     * failed restore is not merely an observational thermistor failure: it is
     * a configuration-integrity fault and is surfaced to the periodic config
     * checker as well as this diagnostic's own counter. */
    if(diagnostic_cfga_written)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            dev->ics[ic].tx_cfga = production_cfga[ic];
        }
        restore_status = adbms6830_wrcfga_checked(dev);
        if(restore_status == HAL_OK)
        {
            restore_status = adbms6830_verify_config_readback(dev);
        }
        if(restore_status != HAL_OK)
        {
            adbms6830_increment_u32_sat(
                &dev->therm_ow_health.config_restore_fail_count);
        }
    }

    /* Always acquire one ordinary unstimulated sample after CFGA restoration.
     * The diagnostic sample is never copied to the normal temperature image. */
    recovery_status = (restore_status == HAL_OK) ?
        adbms6830_capture_aux_gpio_for_sensor(dev, sensor_num, true, false) :
        restore_status;
    if(recovery_status == HAL_OK)
    {
        recovery_valid_mask = expected_mask;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            recovery[ic] = dev->ics[ic].aux.a_codes[gpio_ch];
        }
    }

    if((status == HAL_OK) && (restore_status == HAL_OK) &&
       (recovery_status == HAL_OK))
    {
        uint16_t combined_valid = (uint16_t)(baseline_valid_mask &
                                             (mode==2u ? (pullup_valid_mask & pulldown_valid_mask) :
                                              (pull_up ? pullup_valid_mask : pulldown_valid_mask)) &
                                             recovery_valid_mask);
        dev->therm_ow_health.valid_mask = combined_valid;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            uint16_t bit = (uint16_t)(1u << ic);
            int16_t down_delta = adbms6830_code_delta_mv(pulldown[ic], baseline[ic]);
            int16_t up_delta = adbms6830_code_delta_mv(pullup[ic], baseline[ic]);
            int16_t recovery_delta = adbms6830_code_delta_mv(recovery[ic], baseline[ic]);

            dev->therm_ow_health.baseline_raw[ic] = baseline[ic];
            dev->therm_ow_health.pullup_baseline_raw[ic] = baseline[ic];
            dev->therm_ow_health.pulldown_raw[ic] = pulldown[ic];
            dev->therm_ow_health.pullup_raw[ic] = pullup[ic];
            dev->therm_ow_health.recovery_raw[ic] = recovery[ic];
            dev->therm_ow_health.pulldown_delta_mv[ic] = down_delta;
            dev->therm_ow_health.pullup_delta_mv[ic] = up_delta;
            dev->therm_ow_health.recovery_delta_mv[ic] = recovery_delta;

            if(((combined_valid & bit) == 0u) ||
               ((mode!=1u) && (uint16_t)down_delta < AMS_ADBMS_THERM_OW_MIN_DELTA_MV) ||
               ((mode!=0u) && (uint16_t)up_delta < AMS_ADBMS_THERM_OW_MIN_DELTA_MV) ||
               ((uint16_t)recovery_delta > AMS_ADBMS_THERM_OW_RECOVERY_TOL_MV))
            {
                dev->therm_ow_health.suspect_mask |= bit;
            }
        }
        status = ((combined_valid == expected_mask) &&
                  (dev->therm_ow_health.suspect_mask == 0u)) ? HAL_OK : HAL_ERROR;
    }
    else if(restore_status != HAL_OK)
    {
        status = restore_status;
    }
    else if(recovery_status != HAL_OK)
    {
        status = recovery_status;
    }

    return status;
#else
    (void)dev;
    (void)sensor_num;
    return HAL_OK;
#endif
}

/* Each phase restores production CFGA and takes an unstimulated recovery
 * sample before returning. No stimulus/configuration is held across scans. */
static HAL_StatusTypeDef adbms6830_thermistor_step_owned(adbms6830_driver_t *dev,
    uint8_t sensor, bool *complete)
{
    if(!complete) return HAL_ERROR;
    *complete=true;
#if AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG
    if(!adbms6830_topology_valid(dev) || sensor>=ADBMS6830_TEMP_SENSOR_COUNT) {
        if(dev) { dev->therm_phase.pending=false; dev->therm_ow_health.valid_mask=0; }
        return HAL_ERROR;
    }
    adbms6830_therm_phase_t *phase=&dev->therm_phase;
    uint32_t now=HAL_GetTick();
    if(phase->pending && (phase->sensor!=sensor ||
        (uint32_t)(now-phase->started_ms)>1000u ||
        phase->integrity_epoch!=dev->diagnostic_integrity_epoch ||
        phase->fingerprint!=adbms6830_config_expected_fingerprint(dev) ||
        phase->string!=dev->string || phase->count!=(uint8_t)dev->num_ics ||
        phase->physical!=dev->physical_chain_count)) {
        phase->pending=false;
        dev->therm_ow_health.valid_mask=0;
        adbms6830_increment_u32_sat(&dev->therm_ow_health.fail_count);
        return HAL_ERROR;
    }
    bool second=phase->pending;
    if(!second) adbms6830_increment_u32_sat(&dev->therm_ow_health.count);
    HAL_StatusTypeDef status=adbms6830_thermistor_measure(dev,sensor,second ? 1u : 0u);
    if(!second && dev->therm_ow_health.valid_mask==adbms6830_expected_ic_mask(dev)) {
        phase->first=dev->therm_ow_health;
        phase->sensor=sensor; phase->started_ms=HAL_GetTick();
        phase->integrity_epoch=dev->diagnostic_integrity_epoch;
        phase->fingerprint=adbms6830_config_expected_fingerprint(dev);
        phase->string=dev->string; phase->count=(uint8_t)dev->num_ics;
        phase->physical=dev->physical_chain_count; phase->pending=true;
        dev->therm_ow_health.valid_mask=0; /* a half-test is never complete coverage */
        *complete=false;
        return HAL_OK;
    }
    phase->pending=false;
    if(second) {
        dev->therm_ow_health.valid_mask &= phase->first.valid_mask;
        dev->therm_ow_health.suspect_mask |= phase->first.suspect_mask;
        for(uint8_t ic=0;ic<(uint8_t)dev->num_ics;ic++) {
            dev->therm_ow_health.pullup_baseline_raw[ic]=dev->therm_ow_health.baseline_raw[ic];
            dev->therm_ow_health.baseline_raw[ic]=phase->first.baseline_raw[ic];
            dev->therm_ow_health.pulldown_raw[ic]=phase->first.pulldown_raw[ic];
            dev->therm_ow_health.pulldown_delta_mv[ic]=phase->first.pulldown_delta_mv[ic];
            if(phase->first.recovery_delta_mv[ic]>dev->therm_ow_health.recovery_delta_mv[ic])
                dev->therm_ow_health.recovery_delta_mv[ic]=phase->first.recovery_delta_mv[ic];
        }
        if(dev->therm_ow_health.suspect_mask) status=HAL_ERROR;
    }
    if(status!=HAL_OK) adbms6830_increment_u32_sat(&dev->therm_ow_health.fail_count);
    return status;
#else
    (void)dev; (void)sensor; return HAL_OK;
#endif
}

HAL_StatusTypeDef adbms6830_thermistor_open_wire_step(adbms6830_driver_t *dev,
    uint8_t sensor, bool *complete)
{
    adbms_spi_lock();
    HAL_StatusTypeDef status=adbms6830_thermistor_step_owned(dev,sensor,complete);
    adbms_spi_unlock();
    return status;
}

HAL_StatusTypeDef adbms6830_run_thermistor_open_wire(adbms6830_driver_t *dev,
    uint8_t sensor)
{
    if(!dev) return HAL_ERROR;
    /* Compact pair when explicitly requested or admitted with enough budget. */
    adbms_spi_lock();
    dev->therm_phase.pending=false;
    adbms6830_increment_u32_sat(&dev->therm_ow_health.count);
    HAL_StatusTypeDef status=adbms6830_thermistor_measure(dev,sensor,2u);
    if(status!=HAL_OK) adbms6830_increment_u32_sat(&dev->therm_ow_health.fail_count);
    adbms_spi_unlock();
    return status;
}


int mux_read_gpio_voltage(adbms6830_driver_t *dev, uint8_t sensor_num)
{
    HAL_StatusTypeDef status = adbms6830_capture_aux_gpio_for_sensor(
        dev, sensor_num, true, true);
    return (status == HAL_OK) ? 0 : -1;
}


HAL_StatusTypeDef adbms6830_temp_debug_capture(adbms6830_driver_t *dev,
                                                uint8_t sensor_num,
                                                bool force_aux_capture)
{
    HAL_StatusTypeDef select_status;
    HAL_StatusTypeDef aux_status = HAL_ERROR;

    if(!adbms6830_topology_valid(dev) ||
       (sensor_num >= ADBMS6830_TEMP_SENSOR_COUNT))
    {
        return HAL_ERROR;
    }

    select_status = (mux_set_channel(dev, sensor_num) == 0) ? HAL_OK : HAL_ERROR;
    dev->temp_debug.forced_aux_capture = force_aux_capture;
    dev->temp_debug.select_status = select_status;

    if(adbms6830_wait_cooperative(dev, 3000u) != HAL_OK)
    {
        dev->temp_debug.overall_status = HAL_TIMEOUT;
        return HAL_TIMEOUT;
    }

    if(select_status == HAL_OK)
    {
        aux_status = adbms6830_capture_aux_gpio_for_sensor(
            dev, sensor_num, true, true);
    }
    else if(force_aux_capture)
    {
        /* A raw AUX capture can reveal whether the mux transaction actually
         * changed the analog node even when RDCOMM reported NACK. Never
         * publish this sample because the channel identity is unverified. */
        aux_status = adbms6830_capture_aux_gpio_for_sensor(
            dev, sensor_num, false, false);
    }

    dev->temp_debug.overall_status =
        ((select_status == HAL_OK) && (aux_status == HAL_OK)) ? HAL_OK : HAL_ERROR;
    return dev->temp_debug.overall_status;
}


HAL_StatusTypeDef adbms6830_temp_bus_idle_capture(adbms6830_driver_t *dev)
{
    adbms6830_temp_bus_debug_t *dbg;
    HAL_StatusTypeDef status;
    uint8_t adax_cmd[2] = { ADAX_CMD_BYTE0, ADAX_CMD_BYTE1 };

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    dbg = &dev->temp_bus_debug;
    memset(dbg, 0, sizeof(*dbg));
    dbg->valid = true;
    dbg->expected_ic_mask = adbms6830_expected_ic_mask(dev);
    dbg->wake_status = HAL_ERROR;
    dbg->adax_status = HAL_ERROR;
    dbg->rdauxb_status = HAL_ERROR;
    dbg->overall_status = HAL_ERROR;

    /* This command only starts the high-impedance AUX ADC.  It does not write
     * COMM and it does not issue STCOMM, so GPIO4/SDA and GPIO5/SCL are never
     * actively pulled low by this diagnostic. */
    status = adbms6830_wakeup_checked(dev);
    dbg->wake_status = status;
    if(status == HAL_OK)
    {
        status = adbms6830_cmd_checked(dev, adax_cmd);
    }
    dbg->adax_status = status;
    if(status != HAL_OK)
    {
        dbg->overall_status = status;
        return status;
    }

    status = adbms6830_wait_cooperative(dev, ADBMS6830_AUX_CONVERSION_WAIT_US);
    if(status != HAL_OK)
    {
        dbg->overall_status = status;
        return status;
    }

    status = adbms6830_rd48_checked(dev, adbms6830_RDAUXB, shared_buf);
    dbg->rdauxb_status = status;
    dbg->pec_pass_mask = dev->health.last_pec_pass_mask;
    dbg->pec_fail_mask = dev->health.last_pec_fail_mask;
    dbg->counter_mismatch_mask = dev->health.last_cmd_counter_mismatch_mask;
    if(status != HAL_OK)
    {
        dbg->overall_status = status;
        return status;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        uint16_t bit = (uint16_t)(1u << ic);
        const uint8_t *packet = &shared_buf[(uint16_t)ic * RX_DATA];
        bool transport_valid = ((dbg->pec_pass_mask & bit) != 0u) &&
                               ((dbg->counter_mismatch_mask & bit) == 0u);
        bool gpio4_valid = !(((packet[0] == 0xFFu) && (packet[1] == 0xFFu)) ||
                             ((packet[0] == 0x00u) && (packet[1] == 0x80u)));
        bool gpio5_valid = !(((packet[2] == 0xFFu) && (packet[3] == 0xFFu)) ||
                             ((packet[2] == 0x00u) && (packet[3] == 0x80u)));

        memcpy(dbg->rdauxb_packet[ic], packet, RX_DATA);
        dbg->gpio4_raw[ic] = (int16_t)((uint16_t)packet[0] |
                                       ((uint16_t)packet[1] << 8u));
        dbg->gpio5_raw[ic] = (int16_t)((uint16_t)packet[2] |
                                       ((uint16_t)packet[3] << 8u));

        if(transport_valid)
        {
            dbg->transport_valid_mask |= bit;
        }
        if(gpio4_valid)
        {
            dbg->gpio4_code_valid_mask |= bit;
        }
        if(gpio5_valid)
        {
            dbg->gpio5_code_valid_mask |= bit;
        }
    }

    dbg->overall_status =
        ((dbg->transport_valid_mask == dbg->expected_ic_mask) &&
         (dbg->gpio4_code_valid_mask == dbg->expected_ic_mask) &&
         (dbg->gpio5_code_valid_mask == dbg->expected_ic_mask)) ?
        HAL_OK : HAL_ERROR;
    return dbg->overall_status;
}



HAL_StatusTypeDef adbms6830_temp_bus_scan_capture(adbms6830_driver_t *dev)
{
    adbms6830_temp_bus_scan_t *scan;
    bool all_transport_ok = true;

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    scan = &dev->temp_bus_scan;
    memset(scan, 0, sizeof(*scan));
    scan->valid = true;
    scan->first_address = ADBMS6830_TEMP_BUS_SCAN_FIRST_ADDR;
    scan->address_count = ADBMS6830_TEMP_BUS_SCAN_ADDRESS_COUNT;
    scan->data_byte = ADBMS6830_TEMP_BUS_SCAN_DATA_BYTE;
    scan->expected_ic_mask = adbms6830_expected_ic_mask(dev);
    scan->overall_status = HAL_ERROR;

    /* The scan intentionally writes 0x00, which opens every ADG728 switch.
     * Invalidate all cached channel identities before and after the scan so a
     * later AUX conversion can never be mislabeled as a previously selected
     * thermistor. */
    adbms6830_invalidate_mux_selections(dev);

    for(uint8_t index = 0u;
        index < ADBMS6830_TEMP_BUS_SCAN_ADDRESS_COUNT;
        index++)
    {
        uint8_t address =
            (uint8_t)(ADBMS6830_TEMP_BUS_SCAN_FIRST_ADDR + index);
        uint16_t ack_mask = 0u;
        HAL_StatusTypeDef probe_status;
        HAL_StatusTypeDef transport_status;
        const adbms6830_temp_debug_t *dbg;

        adbms6830_temp_debug_prepare_probe(
            dev, address, ADBMS6830_TEMP_BUS_SCAN_DATA_BYTE);
        probe_status = adbms6830_gpio_i2c_write(
            dev,
            address,
            ADBMS6830_TEMP_BUS_SCAN_DATA_BYTE,
            &ack_mask);
        dbg = &dev->temp_debug;

        scan->probe_status[index] = probe_status;
        scan->wrc_status[index] = dbg->wrc_status;
        scan->pre_rdcomm_status[index] = dbg->pre_rdcomm_status;
        scan->stcomm_status[index] = dbg->stcomm_status;
        scan->rdcomm_status[index] = dbg->rdcomm_status;
        scan->pre_comm_match_mask[index] = dbg->pre_comm_match_mask;
        scan->comm_pec_pass_mask[index] = dbg->comm_pec_pass_mask;
        scan->comm_pec_fail_mask[index] = dbg->comm_pec_fail_mask;
        scan->comm_counter_mismatch_mask[index] =
            dbg->comm_counter_mismatch_mask;
        scan->comm_transport_valid_mask[index] =
            dbg->comm_transport_valid_mask;
        scan->address_ack_mask[index] = dbg->address_ack_mask;
        scan->data_ack_mask[index] = dbg->data_ack_mask;
        scan->acknowledged_mask[index] = ack_mask;

        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            memcpy(scan->rdcomm_packet[index][ic],
                   dbg->rdcomm_packet[ic],
                   RX_DATA);
        }

        /* ACK is a discovery result, not a transport result. A healthy scan
         * can complete successfully while finding zero slaves. */
        if((dbg->wrc_status == HAL_OK) &&
           (dbg->pre_rdcomm_status == HAL_OK) &&
           (dbg->stcomm_status == HAL_OK) &&
           (dbg->rdcomm_status == HAL_OK) &&
           (dbg->pre_comm_match_mask == scan->expected_ic_mask) &&
           (dbg->comm_transport_valid_mask == scan->expected_ic_mask))
        {
            transport_status = HAL_OK;
        }
        else if((dbg->wrc_status == HAL_TIMEOUT) ||
                (dbg->pre_rdcomm_status == HAL_TIMEOUT) ||
                (dbg->stcomm_status == HAL_TIMEOUT) ||
                (dbg->rdcomm_status == HAL_TIMEOUT))
        {
            transport_status = HAL_TIMEOUT;
        }
        else if((dbg->wrc_status == HAL_BUSY) ||
                (dbg->pre_rdcomm_status == HAL_BUSY) ||
                (dbg->stcomm_status == HAL_BUSY) ||
                (dbg->rdcomm_status == HAL_BUSY))
        {
            transport_status = HAL_BUSY;
        }
        else
        {
            transport_status = HAL_ERROR;
        }

        scan->transport_status[index] = transport_status;
        if(transport_status != HAL_OK)
        {
            all_transport_ok = false;
        }

        if(dbg->address_ack_mask != 0u)
        {
            scan->any_ack_address_bitmap |= (uint8_t)(1u << index);
        }
        if(ack_mask == scan->expected_ic_mask)
        {
            scan->full_ack_address_bitmap |= (uint8_t)(1u << index);
        }
    }

    adbms6830_invalidate_mux_selections(dev);
    scan->overall_status = all_transport_ok ? HAL_OK : HAL_ERROR;
    return scan->overall_status;
}


/* ---------------------------------------------------------------------------
 * adbms6830_convert_temp
 *
 * Convert a raw GPIO ADC code to a voltage in volts.
 *
 * The ADBMS6830 AUX result registers use the signed offset representation:
 *   V = (raw_code + 10000) * 150e-6  (150 ÂµV per LSB)
 *
 * To convert voltage to temperature, apply your NTC/PTC transfer function
 * outside this function using the returned voltage and the known pull-up/
 * pull-down resistor values.
 *
 * @param dev        Driver handle
 * @param ic_idx     IC index
 * @param sensor_num Sensor index 0â€“23 (selects temp.raw[sensor_num])
 * @param vref       Reference / supply voltage used for the divider (V)
 *                   (not used in the raw-to-voltage step, kept for caller
 *                    convenience so signature matches the existing call-site)
 * @return Measured voltage at the GPIO pin in volts, or -1.0f on error.
 * ------------------------------------------------------------------------- */
float adbms6830_convert_temp(adbms6830_driver_t *dev,
                              uint8_t ic_idx,
                              uint8_t sensor_num,
                              float vref)
{
    (void)vref;   /* reserved for NTC conversion in the application layer */

    if ((dev == NULL) || (dev->ics == NULL) || (dev->num_ics <= 0) ||
        (ic_idx >= (uint8_t)dev->num_ics) || (sensor_num >= 24u))
    {
        return -1.0f;
    }

    int16_t raw = dev->ics[ic_idx].temp.raw[sensor_num];

    if(raw == INT16_MIN)
    {
        return -1.0f;
    }

    return ((float)raw + 10000.0f) * 150.0e-6f;


}

float voltage_to_temp(float v)
{
    /* Legacy public wrapper retained for existing callers. The input is the
     * signed DER26 ADBMS AUX code, despite the historic function name. */
    if(!isfinite(v) || (v < (float)INT16_MIN) || (v > (float)INT16_MAX))
    {
        return NAN;
    }

    thermistor_result_t result = thermistor_from_adbms_raw(
        (int16_t)lroundf(v), THERMISTOR_NOMINAL_VREG_V);
    return result.valid ? result.temperature_c : NAN;
}
