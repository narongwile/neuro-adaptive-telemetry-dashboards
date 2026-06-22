// ============================================================================
//  nat_ble.h  -  Multi-device BLE Central (NimBLE) for the NAT gateway
// ============================================================================
//  Connects simultaneously to:
//    * Coospo H808S  - SIG Heart Rate Profile (0x180D / 0x2A37), low rate
//    * Interaxon Muse - proprietary EEG GATT, high rate (4 channels)
//  Every notification is time-stamped and pushed to the central PSRAM queue.
//  A watchdog task auto-reconnects either device without blocking CAN ingest.
// ============================================================================
#pragma once

#include <stdbool.h>

// Initialise NimBLE and prime the scanner. Returns true on success.
bool natBle_begin();

// FreeRTOS task: scan / connect / reconnect / Muse keep-alive watchdog.
// Pin to NAT_CORE_INGEST (same core as the NimBLE host). Never returns.
void natBle_managerTask(void* arg);
