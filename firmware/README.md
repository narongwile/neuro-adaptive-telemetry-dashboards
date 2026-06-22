# NAT Gateway Firmware — ESP32-S3 DEV2025

**Neuro-Adaptive Telemetry System · Black Pearl Racing · Formula EV**

Dual-core ESP32-S3 (N16R8) firmware that fuses **vehicle CAN-Bus telemetry**
(VCU / Inverter / BMS / safety loop) with **BLE biosignals** (Muse EEG headband +
Coospo H808S heart-rate strap), time-stamps everything on a single clock domain,
and streams it to a **Raspberry Pi 5** over **native USB-CDC** for deep-learning
inference and dashboard rendering.

```
  ┌─────────────── Layer 1 · Sensors ───────────────┐
  │  CAN  : VCU(APPS1/2,speed,brake) · Inverter(rpm, │
  │         temp,DC V/I) · BMS(SOC,V,I) · Safety     │
  │         (AMS_OK,IMD_OK,BSPD_OK,HV_ON)            │
  │  BLE  : Muse EEG (TP9/AF7/AF8/TP10, ~256 Hz/ch)  │
  │         Coospo H808S HR (BPM + RR intervals)     │
  └──────────────────────┬──────────────────────────┘
                          │
  ┌──────── Layer 2 · DAQ & Fusion (THIS FIRMWARE) ──┐
  │  Core 0  NimBLE host + BLE mgr   +  TWAI/CAN RX   │
  │            │ time-stamp (µs) on arrival           │
  │            ▼                                       │
  │     ╔══════════════════════════════════╗          │
  │     ║  Central queue in 8 MB PSRAM      ║          │
  │     ╚══════════════════════════════════╝          │
  │            │                                       │
  │  Core 1  dequeue → serialize (NAT super-frame)     │
  │            → USB-CDC  ───────────────────────────► │
  └──────────────────────┬──────────────────────────┘
                          │  /dev/ttyACM0  (binary)
  ┌──────── Layer 3 · Raspberry Pi 5 (16 GB) ────────┐
  │  nat_reader.py → CRC check → decode CAN/EEG/HR    │
  │  → align by ts_us → Deep-Learning model → MQTT    │
  └──────────────────────┬──────────────────────────┘
                          ▼   Layer 4 · Dashboards (this repo's frontend)
```

## Why this design

| Requirement | Implementation |
|---|---|
| Dual-core split | Core 0 = ingest (NimBLE + CAN RX), Core 1 = serialize + USB TX |
| Large buffer in PSRAM | One central `xQueueCreateStatic` whose storage **and** control block are `heap_caps_malloc(MALLOC_CAP_SPIRAM)` (`createPsramQueue`, `main.cpp`) |
| Never block ingest | `natEnqueue()` uses a 0-tick `xQueueSend`; a full queue bumps `q_drop`, never stalls CAN/BLE |
| µs time-sync for DL | Every record is stamped with `esp_timer_get_time()` **at arrival**, one clock for all sensors. Pi maps to wall-clock via `epoch_us` in STATUS |
| High-speed transport | Native USB-CDC (`ARDUINO_USB_MODE=1`, `CDC_ON_BOOT=1`), records batched 32-at-a-time per USB write |
| CAN efficiency | Hardware accept-all + cheap software whitelist (TWAI has only one HW filter; the telemetry IDs are disjoint) |
| EMI resilience (CAN) | `TWAI_ALERT_BUS_OFF` → `twai_initiate_recovery()` → auto `twai_start()` on recovery |
| EMI resilience (BLE) | Watchdog task auto-reconnects Muse/Coospo in the background; max TX power; scan stops once both linked to cut 2.4 GHz airtime near the inverter |

## Layout

```
firmware/
├── platformio.ini            # N16R8 board, PSRAM(OPI), USB-CDC, NimBLE
├── partitions_16MB.csv       # dual-OTA 3 MB app slots
├── include/
│   ├── nat_config.h          # pins, CAN IDs, BLE UUIDs, task tuning
│   └── nat_shared.h          # central queue + stats + natEnqueue()
├── lib/
│   ├── nat_protocol/         # super-frame + CRC16 (pure C++, host-testable)
│   ├── nat_canbus/           # TWAI ingest + bus-off recovery
│   └── nat_ble/              # NimBLE central: Muse EEG + Coospo HR
├── src/main.cpp              # globals, PSRAM queue, TX + status tasks, setup
└── tools/
    ├── nat_reader.py         # Pi-5 reference parser (pyserial) + Muse decode
    ├── nat_pipeline.py       # Pi-5 pipeline: parse → align → model → MQTT (--simulate)
    ├── test_protocol.cpp     # host round-trip / CRC / corruption test
    └── test_protocol.py      # cross-checks Pi parser vs firmware frames
```

## Pin-out (ESP32-S3 DEV2025)

| Signal | GPIO |
|---|---|
| CAN TX → transceiver | **IO14** |
| CAN RX ← transceiver | **IO13** |
| USB-CDC → Raspberry Pi 5 | native USB Type-C |

## NAT super-frame (wire format)

One self-describing, individually time-stamped frame per record (little-endian):

```
AA BB | VER | TYPE | SUB | TS_US(u64) | LEN(u16) | PAYLOAD[LEN] | CRC16(u16)
```

* `CRC16` = CRC-16/CCITT-FALSE over every byte after the `AA BB` sync.
* Per-record framing (vs. one fixed bundle) keeps ingest lossless under bursty
  load and gives the Pi finer time alignment — the legacy "Super-Frame" is just
  consecutive records sharing a time window.

| TYPE | Meaning | Payload |
|---|---|---|
| `0x01` CAN | raw CAN frame | id(u32), dlc, flags, data[8] |
| `0x02` EEG | raw Muse packet | 20 B (sub = channel 0..3); decode on Pi |
| `0x03` HR | heart rate | bpm(u16), contact, rr_count, rr[6] (1/1024 s) |
| `0x10` STATUS | 1 Hz health beacon | counters, link state, free PSRAM, epoch |
| `0x11` LOG | ASCII diagnostics | text |
| `0x80` TIMESYNC | *Pi→ESP* set epoch | unix µs (u64) |
| `0x81` PING | *Pi→ESP* liveness | — |

## Build & flash

```bash
cd firmware
pio run -e nat_gateway            # binary streaming build
pio run -e nat_gateway -t upload
# Human-readable diagnostics instead of binary:
pio run -e nat_gateway_debug -t upload && pio device monitor
```

## Raspberry Pi 5 side

```bash
pip install pyserial
python3 tools/nat_reader.py /dev/ttyACM0
```

`nat_reader.py` re-syncs, validates CRC, decodes CAN/EEG/HR/STATUS and exposes
`decode_muse_eeg()` for 12-bit unpacking. It is the seam where the existing
backend plugs in: CAN → `vehicle_telemetry`, EEG → `muse_driver`, HR → vitals/HRV,
then align by `ts_us` → deep-learning model → MQTT → dashboard.

`nat_pipeline.py` is the full reference pipeline built on top of it —
**parse → align → features → model → MQTT** — runnable without hardware:

```bash
python3 tools/nat_pipeline.py --simulate          # synthetic stream, no deps
python3 tools/nat_pipeline.py --port /dev/ttyACM0 --mqtt localhost
```

It time-aligns every modality on the gateway `ts_us` clock, extracts EEG band
powers / HRV / vehicle state, and runs a CNN-BiLSTM (PyTorch) with an
interpretable heuristic fallback. Optional deps (numpy / torch / paho-mqtt)
degrade gracefully.

## Host-side tests (no hardware required)

```bash
cd firmware/tools
g++ -std=c++11 -Wall -Wextra -I ../lib/nat_protocol \
    test_protocol.cpp ../lib/nat_protocol/nat_protocol.cpp -o /tmp/test_protocol
/tmp/test_protocol        # round-trip + CRC + corruption rejection
python3 test_protocol.py  # proves the Pi parser matches firmware bytes
```

## Reuse from sibling repos

* **BP_Bridge-node** `lib/CAN32_util` — TWAI init / bus-off recovery patterns
  adapted into `nat_canbus`.
* **BP_Bridge-node** `lib/syncTime_util` — millis/offset time-sync approach,
  applied here with `esp_timer` micro-stamps + host `epoch_us`.
* **BP_mobile** `esp32_sketch` — server time-offset handshake, mirrored by the
  `TIMESYNC` control frame.
