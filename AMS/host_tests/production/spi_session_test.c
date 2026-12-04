#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "ext_drivers/ams_spi_session.h"

typedef struct {
    char events[12];
    size_t count;
    ams_spi_status_t open_status;
    ams_spi_status_t select_status;
    ams_spi_status_t close_status;
    ams_spi_result_t step;
    ams_spi_status_t close_cause;
    bool selected;
    bool own_cs;
} fake_bus_t;

static void record(fake_bus_t *bus, char event)
{
    assert(bus->count < sizeof(bus->events) - 1u);
    bus->events[bus->count++] = event;
}

static ams_spi_status_t open_bus(void *context, ams_spi_profile_t profile, bool own_cs)
{
    fake_bus_t *bus = context;
    record(bus, profile == AMS_SPI_COMM ? 'C' : 'N');
    bus->own_cs = own_cs;
    return bus->open_status;
}

static ams_spi_status_t select_bus(void *context, bool selected)
{
    fake_bus_t *bus = context;
    assert(selected != bus->selected);
    if(selected && bus->select_status != AMS_SPI_OK) return bus->select_status;
    bus->selected = selected;
    record(bus, selected ? '+' : '-');
    return AMS_SPI_OK;
}

static ams_spi_result_t transfer(void *context, uint8_t *tx, uint8_t *rx,
                                 uint16_t length, uint32_t timeout_ms)
{
    fake_bus_t *bus = context;
    assert(bus->selected == bus->own_cs);
    assert(length != 0u && timeout_ms == 3u);
    record(bus, rx ? 'R' : 'W');
    if(rx != NULL && bus->step.status == AMS_SPI_OK) rx[0] = tx[0];
    return bus->step;
}

static ams_spi_status_t close_bus(void *context, ams_spi_status_t cause)
{
    fake_bus_t *bus = context;
    assert(!bus->selected);
    record(bus, 'E');
    bus->close_cause = cause;
    return bus->close_status;
}

int main(void)
{
    const ams_spi_ops_t ops = {open_bus, select_bus, transfer, close_bus};
    fake_bus_t fake = {0};
    ams_spi_session_t bus = {.ops = &ops, .context = &fake};
    uint8_t tx[] = {0xab, 0xcd, 0, 0}, rx[] = {0, 0, 0, 0};

    fake.step = (ams_spi_result_t){AMS_SPI_OK, AMS_SPI_WIRE_COMPLETE};
    assert(ams_spi_session_begin(&bus, AMS_SPI_COMM, true) == AMS_SPI_OK);
    assert(ams_spi_session_begin(&bus, AMS_SPI_COMM, true) == AMS_SPI_BUSY);
    assert(ams_spi_session_transfer(&bus, tx, NULL, sizeof(tx), 3u) == AMS_SPI_OK);
    assert(ams_spi_session_transfer(&bus, tx, rx, 1u, 3u) == AMS_SPI_OK);
    assert(rx[0] == tx[0] && bus.result.wire == AMS_SPI_WIRE_COMPLETE);
    assert(ams_spi_session_end(&bus, AMS_SPI_OK) == AMS_SPI_OK);
    assert(ams_spi_session_end(&bus, AMS_SPI_OK) == AMS_SPI_INVALID);
    assert(strcmp(fake.events, "C+WR-E") == 0);

    fake = (fake_bus_t){
        .step = {AMS_SPI_TIMEOUT, AMS_SPI_WIRE_UNKNOWN},
        .close_status = AMS_SPI_HW_ERROR
    };
    assert(ams_spi_session_begin(&bus, AMS_SPI_COMM, true) == AMS_SPI_OK);
    assert(ams_spi_session_transfer(&bus, tx, NULL, sizeof(tx), 3u) == AMS_SPI_TIMEOUT);
    assert(ams_spi_session_transfer(&bus, tx, NULL, sizeof(tx), 3u) == AMS_SPI_TIMEOUT);
    assert(ams_spi_session_end(&bus, AMS_SPI_OK) == AMS_SPI_TIMEOUT);
    assert(bus.result.wire == AMS_SPI_WIRE_UNKNOWN && bus.cleanup == AMS_SPI_HW_ERROR);
    assert(fake.close_cause == AMS_SPI_TIMEOUT && strcmp(fake.events, "C+W-E") == 0);

    fake = (fake_bus_t){.open_status = AMS_SPI_QUARANTINED};
    assert(ams_spi_session_begin(&bus, AMS_SPI_NORMAL, true) == AMS_SPI_QUARANTINED);
    assert(ams_spi_session_transfer(&bus, tx, NULL, 1u, 3u) == AMS_SPI_INVALID);
    assert(bus.result.wire == AMS_SPI_WIRE_NONE && strcmp(fake.events, "N") == 0);

    fake = (fake_bus_t){.step = {AMS_SPI_OK, AMS_SPI_WIRE_COMPLETE}};
    assert(ams_spi_session_begin(&bus, AMS_SPI_NORMAL, false) == AMS_SPI_OK);
    assert(ams_spi_session_transfer(&bus, tx, NULL, 1u, 3u) == AMS_SPI_OK);
    assert(ams_spi_session_end(&bus, AMS_SPI_TIMEOUT) == AMS_SPI_TIMEOUT);
    assert(bus.result.wire == AMS_SPI_WIRE_COMPLETE && strcmp(fake.events, "NWE") == 0);

    fake = (fake_bus_t){0};
    assert(ams_spi_session_begin(&bus, AMS_SPI_NORMAL, true) == AMS_SPI_OK);
    assert(ams_spi_session_transfer(&bus, tx, NULL, 0u, 3u) == AMS_SPI_INVALID);
    assert(ams_spi_session_end(&bus, AMS_SPI_OK) == AMS_SPI_INVALID);
    assert(bus.result.wire == AMS_SPI_WIRE_NONE && strcmp(fake.events, "NE") == 0);

    fake = (fake_bus_t){0};
    assert(ams_spi_session_begin(&bus, AMS_SPI_NORMAL, true) == AMS_SPI_OK);
    assert(ams_spi_session_set_cs(&bus, true) == AMS_SPI_OK);
    assert(ams_spi_session_set_cs(&bus, true) == AMS_SPI_OK);
    assert(ams_spi_session_set_cs(&bus, false) == AMS_SPI_OK);
    assert(ams_spi_session_set_cs(&bus, true) == AMS_SPI_OK);
    assert(ams_spi_session_end(&bus, AMS_SPI_TIMEOUT) == AMS_SPI_TIMEOUT);
    assert(bus.result.wire == AMS_SPI_WIRE_NONE && strcmp(fake.events, "N+-+-E") == 0);

    fake = (fake_bus_t){.select_status = AMS_SPI_QUARANTINED};
    assert(ams_spi_session_begin(&bus, AMS_SPI_NORMAL, true) == AMS_SPI_OK);
    assert(ams_spi_session_transfer(&bus, tx, NULL, 1u, 3u) == AMS_SPI_QUARANTINED);
    assert(ams_spi_session_end(&bus, AMS_SPI_OK) == AMS_SPI_QUARANTINED);
    assert(bus.result.wire == AMS_SPI_WIRE_NONE && strcmp(fake.events, "NE") == 0);

    puts("PASS portable SPI session ownership, held CS, wake edges, fault cutoff and cleanup");
    return 0;
}
