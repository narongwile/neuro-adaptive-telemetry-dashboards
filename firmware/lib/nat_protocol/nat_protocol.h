// ============================================================================
//  nat_protocol.h  -  NAT binary super-frame + record model
// ============================================================================
//  Wire format (little-endian), one self-describing frame per record:
//
//    +------+------+------+------+------+-------------+--------+---------+------+
//    | 0xAA | 0xBB | VER  | TYPE | SUB  | TS_US (u64) | LEN u16| PAYLOAD | CRC16|
//    +------+------+------+------+------+-------------+--------+---------+------+
//      sync0  sync1  proto                microseconds  bytes    LEN B     u16
//
//  CRC16 = CRC-16/CCITT-FALSE over [VER .. last payload byte] (i.e. every byte
//  after the two sync bytes), so a receiver re-syncs on 0xAA 0xBB and validates
//  the rest. Each record carries its own ESP32 monotonic micro-timestamp, which
//  gives the Pi finer-grained time alignment than a fixed multi-sensor bundle.
//
//  The legacy "Super-Frame" idea (CAN array + BLE array under one header) is a
//  strict subset of this: the Pi simply groups consecutive records that share a
//  time window. Per-record framing keeps ingest non-blocking and lossless under
//  bursty CAN + EEG load (>500 Hz combined).
// ============================================================================
#pragma once

#include <stdint.h>
#include <stddef.h>

// ---- Frame markers ---------------------------------------------------------
static const uint8_t NAT_SYNC0 = 0xAA;
static const uint8_t NAT_SYNC1 = 0xBB;
static const uint8_t NAT_PROTO_VERSION = 0x01;

// ---- Message / record types ------------------------------------------------
enum NatMsgType : uint8_t {
  // device -> host (Raspberry Pi 5)
  NAT_MSG_CAN      = 0x01,   // raw CAN frame: see NatCanPayload
  NAT_MSG_EEG      = 0x02,   // raw Muse EEG packet, sub = NatEegChannel
  NAT_MSG_HR       = 0x03,   // decoded heart rate + RR intervals
  NAT_MSG_IMU      = 0x04,   // reserved: RS485 / on-board IMU
  NAT_MSG_STATUS   = 0x10,   // gateway health beacon: see NatStatusPayload
  NAT_MSG_LOG      = 0x11,   // ASCII diagnostic line
  // host -> device
  NAT_MSG_TIMESYNC = 0x80,   // payload: u64 unix epoch microseconds
  NAT_MSG_PING     = 0x81,   // liveness probe (echoed back as STATUS)
};

// Maximum payload a single record can carry. A Muse EEG notification is 20 B;
// the STATUS struct is ~44 B; CAN is 14 B. 64 B leaves headroom.
#define NAT_REC_MAX_PAYLOAD 64

// In-RAM record as it travels through the central PSRAM queue.
typedef struct {
  uint64_t ts_us;                       // ingest time, esp_timer_get_time()
  uint8_t  type;                        // NatMsgType
  uint8_t  sub;                         // sub-id (e.g. EEG channel, CAN flags)
  uint16_t len;                         // payload length (<= MAX_PAYLOAD)
  uint8_t  data[NAT_REC_MAX_PAYLOAD];   // payload bytes
} NatRecord;

// ---- Payload layouts (packed, little-endian on the wire) -------------------
#pragma pack(push, 1)

// NAT_MSG_CAN payload
typedef struct {
  uint32_t id;        // CAN identifier (11- or 29-bit)
  uint8_t  dlc;       // data length code (0..8)
  uint8_t  flags;     // bit0 = extended ID, bit1 = RTR
  uint8_t  data[8];   // frame data (only first `dlc` bytes valid)
} NatCanPayload;       // 14 bytes
#define NAT_CAN_FLAG_EXT 0x01
#define NAT_CAN_FLAG_RTR 0x02

// NAT_MSG_HR payload (decoded from the SIG Heart Rate Measurement char)
typedef struct {
  uint16_t bpm;        // beats per minute
  uint8_t  contact;    // 1 = sensor contact detected, 0 = no/unknown
  uint8_t  rr_count;   // number of valid RR intervals following
  uint16_t rr[6];      // RR intervals, units of 1/1024 s (SIG spec)
} NatHrPayload;        // 16 bytes

// NAT_MSG_STATUS payload (1 Hz health beacon)
typedef struct {
  uint32_t can_rx;      // CAN frames forwarded
  uint32_t can_drop;    // CAN frames dropped (whitelist or queue-full)
  uint32_t eeg_rx;      // EEG packets forwarded
  uint32_t hr_rx;       // HR notifications forwarded
  uint32_t q_drop;      // total enqueue failures (queue full)
  uint16_t q_used;      // current queue occupancy (records)
  uint16_t q_peak;      // peak queue occupancy seen
  uint8_t  can_state;   // twai_state_t (0=stopped,1=running,2=bus_off,3=recover)
  uint8_t  ble_muse;    // 1 = Muse connected & streaming
  uint8_t  ble_hr;      // 1 = HR strap connected & streaming
  uint8_t  can_recover; // count of bus-off auto-recoveries
  uint32_t free_psram;  // bytes free in PSRAM
  uint32_t free_heap;   // bytes free in internal heap
  uint64_t epoch_us;    // synced unix epoch for ts_us=0 (0 if unsynced)
} NatStatusPayload;     // 44 bytes

#pragma pack(pop)

// ---- CRC-16/CCITT-FALSE ----------------------------------------------------
uint16_t nat_crc16(const uint8_t* data, size_t len);
uint16_t nat_crc16_update(uint16_t crc, const uint8_t* data, size_t len);

// ---- Framing ---------------------------------------------------------------
// Bytes preceding the payload: AA BB VER TYPE SUB TS(8) LEN(2) = 15.
#define NAT_FRAME_HEADER_LEN 15
// Header + trailing CRC16.
#define NAT_FRAME_OVERHEAD (NAT_FRAME_HEADER_LEN + 2)

// Encode `rec` into `out` (capacity `out_cap`). Returns frame length in bytes,
// or 0 if the buffer is too small.
size_t nat_frame_encode(const NatRecord* rec, uint8_t* out, size_t out_cap);

// ---- Incremental host->device frame parser ---------------------------------
// Feed received bytes one at a time; returns true and fills `out` when a full,
// CRC-valid frame has been assembled. Used for TIMESYNC / PING from the Pi.
typedef struct {
  uint8_t  state;
  uint8_t  type;
  uint8_t  sub;
  uint64_t ts_us;
  uint16_t len;
  uint16_t idx;
  uint16_t crc_rx;
  uint8_t  buf[NAT_REC_MAX_PAYLOAD];
} NatParser;

void nat_parser_reset(NatParser* p);
bool nat_parser_push(NatParser* p, uint8_t b, NatRecord* out);
