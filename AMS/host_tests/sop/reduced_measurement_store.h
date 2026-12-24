/*
 * reduced_measurement_store.h
 * Author: Mahad Faisal* (2026)
 *
 * Forced into every file of the topology guard test: a one-segment
 * measurement store with the configured pack's SoP/SoH model. Firmware builds
 * cannot get here, because accumulator.h rejects the mismatch.
 */
#ifndef REDUCED_MEASUREMENT_STORE_H_
#define REDUCED_MEASUREMENT_STORE_H_

#include "config/ams_pack_config.h"
enum { CONFIGURED_PACK_SEGMENTS = AMS_PACK_SEGMENTS };
#undef AMS_PACK_SEGMENTS
#define AMS_PACK_SEGMENTS 1
#define NSMBS 1
#define ACCUMULATOR_PHYSICAL_CHAIN_COUNT 1
#include "logic/cells/accumulator.h"
#undef AMS_PACK_SEGMENTS
#define AMS_PACK_SEGMENTS 4
_Static_assert(CONFIGURED_PACK_SEGMENTS == AMS_PACK_SEGMENTS,
               "keep in step with config/ams_pack_config.h");

#endif
