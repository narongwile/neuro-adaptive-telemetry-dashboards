// ============================================================================
//  nat_config.h  -  Compile-time configuration for the NAT gateway
// ============================================================================
//  All board pin-outs, CAN identifiers, BLE targets and FreeRTOS tuning live
//  here so the rest of the firmware stays hardware-agnostic.
// ============================================================================
#pragma once

#include <stdint.h>

// ---------------------------------------------------------------------------
//  Firmware identity
// ---------------------------------------------------------------------------
#ifndef NAT_FW_VERSION
#define NAT_FW_VERSION "1.0.0-dev"
#endif
#define NAT_DEVICE_NAME "NAT-GW"      // BLE central name shown during scan

// ---------------------------------------------------------------------------
//  CAN / TWAI  (ESP32-S3 DEV2025 board)
// ---------------------------------------------------------------------------
//  Pins are overridable from platformio.ini build_flags.
#ifndef NAT_CAN_TX_PIN
#define NAT_CAN_TX_PIN 14            // IO14 -> CAN transceiver TX
#endif
#ifndef NAT_CAN_RX_PIN
#define NAT_CAN_RX_PIN 13            // IO13 -> CAN transceiver RX
#endif

// Bus speed. Formula EV powertrain bus is typically 500 kbps.
//   Options: TWAI_TIMING_CONFIG_500KBITS / _250KBITS / _1MBITS ...
#define NAT_CAN_TIMING TWAI_TIMING_CONFIG_500KBITS()

// Driver-internal RX/TX FIFO depth (frames buffered by the TWAI peripheral
// before our task drains them into the PSRAM queue).
#define NAT_CAN_RX_QUEUE_LEN 64
#define NAT_CAN_TX_QUEUE_LEN 8

// ---- Software acceptance whitelist ----------------------------------------
//  TWAI offers only a single 32-bit hardware acceptance filter, which cannot
//  represent the several *disjoint* telemetry IDs we care about without also
//  letting through unwanted traffic. We therefore accept-all in hardware and
//  apply a cheap software whitelist in the RX task (still saves the cost of
//  enqueue + USB transport for irrelevant frames).
//
//  Set NAT_CAN_FILTER_ENABLE to 0 to forward *every* frame on the bus.
#define NAT_CAN_FILTER_ENABLE 1

// Telemetry IDs forwarded to the Pi (extend to match the car's DBC).
// These mirror the dashboard's vehicle_telemetry / safety fields.
#define NAT_CANID_VCU_STATUS    0x100   // drive state, APPS1/APPS2, brake
#define NAT_CANID_VCU_DYNAMICS  0x101   // vehicle speed, steering, g-force
#define NAT_CANID_INVERTER_1    0x200   // motor rpm, torque, inv mode
#define NAT_CANID_INVERTER_2    0x201   // motor temp, DC bus V/I
#define NAT_CANID_BMS_SUMMARY   0x300   // SOC, pack V, pack I, max temp
#define NAT_CANID_SAFETY_LOOP   0x400   // AMS_OK, IMD_OK, BSPD_OK, HV_ON

// ---------------------------------------------------------------------------
//  BLE biosignal targets
// ---------------------------------------------------------------------------
//  Coospo H808S - standard Bluetooth SIG Heart Rate Profile.
#define NAT_HR_SERVICE_UUID   "0000180d-0000-1000-8000-00805f9b34fb"
#define NAT_HR_MEAS_UUID      "00002a37-0000-1000-8000-00805f9b34fb"
//  Match the strap by advertised name fragment (case-sensitive contains()).
#define NAT_HR_NAME_HINT      "Coospo"

//  Interaxon Muse (MU-0x / Muse 2 / Muse S) - proprietary GATT service.
//  Pattern: 273e00XX-4c4d-454d-96be-f03bac821358
#define NAT_MUSE_SERVICE_UUID "0000fe8d-0000-1000-8000-00805f9b34fb"
#define NAT_MUSE_CTRL_UUID    "273e0001-4c4d-454d-96be-f03bac821358" // write cmds
#define NAT_MUSE_EEG_TP9_UUID "273e0003-4c4d-454d-96be-f03bac821358"
#define NAT_MUSE_EEG_AF7_UUID "273e0004-4c4d-454d-96be-f03bac821358"
#define NAT_MUSE_EEG_AF8_UUID "273e0005-4c4d-454d-96be-f03bac821358"
#define NAT_MUSE_EEG_TP10_UUID "273e0006-4c4d-454d-96be-f03bac821358"
#define NAT_MUSE_NAME_HINT    "Muse"

// EEG channel index carried in NatRecord.sub for NAT_MSG_EEG records.
enum NatEegChannel : uint8_t {
  NAT_EEG_TP9  = 0,
  NAT_EEG_AF7  = 1,
  NAT_EEG_AF8  = 2,
  NAT_EEG_TP10 = 3,
};

// How often to re-issue the Muse "resume streaming" keep-alive (ms).
#define NAT_MUSE_KEEPALIVE_MS 4000
// BLE watchdog / reconnect sweep period (ms).
#define NAT_BLE_WATCHDOG_MS 500

// ---------------------------------------------------------------------------
//  Central PSRAM telemetry queue
// ---------------------------------------------------------------------------
//  One unified, time-ordered queue holds every record type (CAN / EEG / HR /
//  status). Backed by 8 MB OCTAL PSRAM so it can absorb large bursts without
//  ever blocking an ingest path. At ~80 B/record, 4096 deep ~= 320 KB.
#define NAT_QUEUE_DEPTH 4096

// ---------------------------------------------------------------------------
//  FreeRTOS task layout  (Core 0 = ingest/ISR-adjacent, Core 1 = serialize/TX)
// ---------------------------------------------------------------------------
#define NAT_CORE_INGEST   0          // NimBLE host + CAN RX live here
#define NAT_CORE_TRANSPORT 1         // dequeue + serialize + USB-CDC TX

#define NAT_TASK_CANRX_STACK   4096
#define NAT_TASK_CANRX_PRIO    6     // high: drain TWAI FIFO promptly

#define NAT_TASK_BLEMGR_STACK  6144
#define NAT_TASK_BLEMGR_PRIO   4     // scan / connect / reconnect / keepalive

#define NAT_TASK_TX_STACK      6144
#define NAT_TASK_TX_PRIO       5     // high on core 1: keep the queue drained

#define NAT_TASK_STATUS_STACK  3072
#define NAT_TASK_STATUS_PRIO   2     // low: 1 Hz health beacon

// USB-CDC TX batching: how many records to coalesce into one USB write.
#define NAT_TX_BATCH 32
#define NAT_STATUS_PERIOD_MS 1000
