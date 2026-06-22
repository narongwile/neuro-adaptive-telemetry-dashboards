// ============================================================================
//  nat_shared.h  -  Globals shared between ingest (CAN/BLE) and transport tasks
// ============================================================================
//  The central PSRAM queue is the single rendezvous point: every ingest path
//  time-stamps and pushes NatRecords here, and the Core-1 transport task is the
//  only consumer. Nothing on the ingest side ever blocks on the queue.
// ============================================================================
#pragma once

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "nat_protocol.h"

// ---- Live counters / link state (updated by ingest, snapshotted by STATUS) -
struct NatLiveStats {
  volatile uint32_t can_rx      = 0;
  volatile uint32_t can_drop    = 0;   // whitelist-rejected or queue-full
  volatile uint32_t eeg_rx      = 0;
  volatile uint32_t hr_rx       = 0;
  volatile uint32_t q_drop      = 0;   // enqueue failures (queue full)
  volatile uint32_t can_recover = 0;   // bus-off auto-recoveries
  volatile uint16_t q_peak      = 0;   // peak queue occupancy
  volatile uint8_t  can_state   = 0;   // twai_state_t snapshot
  volatile uint8_t  ble_muse    = 0;   // 1 = Muse streaming
  volatile uint8_t  ble_hr      = 0;   // 1 = HR strap streaming
};

// Defined in main.cpp
extern QueueHandle_t        g_telemetryQ;
extern NatLiveStats         g_stats;
extern volatile uint64_t    g_epochOffsetUs;   // unix_us - esp_timer_us, 0=unsynced

// Time-stamp `data` with the ESP32 monotonic micro-clock and push a record onto
// the central PSRAM queue. Non-blocking (0-tick): on a full queue it bumps
// g_stats.q_drop and returns false. Safe to call from the NimBLE host task and
// the CAN RX task. Returns true on success.
bool natEnqueue(uint8_t type, uint8_t sub, const void* data, uint16_t len);
