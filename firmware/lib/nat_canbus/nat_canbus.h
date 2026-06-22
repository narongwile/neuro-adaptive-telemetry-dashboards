// ============================================================================
//  nat_canbus.h  -  TWAI (CAN) ingest for the NAT gateway
// ============================================================================
//  Reads VCU / Inverter / BMS / safety frames off the powertrain bus, applies a
//  cheap software whitelist, and forwards each frame (raw, time-stamped) onto
//  the central PSRAM queue. Handles bus-off auto-recovery for EMI resilience.
//
//  Reuses the proven TWAI init/recovery patterns from BP_Bridge-node's
//  CAN32_util, specialised here for a non-blocking, queue-feeding gateway.
// ============================================================================
#pragma once

#include <stdbool.h>

// Install + start the TWAI driver on the configured pins/bitrate.
// Returns true on success.
bool natCan_begin();

// FreeRTOS task: drains the TWAI RX FIFO into the central queue and services
// bus-off recovery. Pin to NAT_CORE_INGEST. Never returns.
void natCan_rxTask(void* arg);
