// ============================================================================
//  NAT Gateway  -  main.cpp
//  Neuro-Adaptive Telemetry System | Black Pearl Racing | Formula EV
// ============================================================================
//  ESP32-S3 (N16R8) dual-core telemetry gateway.
//
//   Core 0 (ingest)     : NimBLE host + BLE manager (Muse/Coospo) + CAN RX
//   Core 1 (transport)  : drain central PSRAM queue -> serialize -> USB-CDC
//
//  Every record is stamped with the ESP32 monotonic micro-clock the instant it
//  arrives, giving the Pi a single coherent time base for car + biosignal data.
// ============================================================================
#include <Arduino.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>

#include "nat_config.h"
#include "nat_protocol.h"
#include "nat_shared.h"
#include "nat_canbus.h"
#include "nat_ble.h"

// ---------------------------------------------------------------------------
//  Shared globals (declared extern in nat_shared.h)
// ---------------------------------------------------------------------------
QueueHandle_t     g_telemetryQ   = nullptr;
NatLiveStats      g_stats;
volatile uint64_t g_epochOffsetUs = 0;   // unix_us - esp_timer_us; 0 = unsynced

// ---------------------------------------------------------------------------
//  natEnqueue  -  time-stamp + push onto the central PSRAM queue (non-blocking)
// ---------------------------------------------------------------------------
bool natEnqueue(uint8_t type, uint8_t sub, const void* data, uint16_t len) {
  if (!g_telemetryQ) return false;
  NatRecord r;
  r.ts_us = (uint64_t)esp_timer_get_time();
  r.type  = type;
  r.sub   = sub;
  if (len > NAT_REC_MAX_PAYLOAD) len = NAT_REC_MAX_PAYLOAD;
  r.len = len;
  if (len && data) memcpy(r.data, data, len);

  if (xQueueSend(g_telemetryQ, &r, 0) != pdTRUE) {
    g_stats.q_drop++;
    return false;
  }
  UBaseType_t used = uxQueueMessagesWaiting(g_telemetryQ);
  if (used > g_stats.q_peak) g_stats.q_peak = (uint16_t)used;
  return true;
}

// ---------------------------------------------------------------------------
//  Central queue allocated in 8 MB OCTAL PSRAM
// ---------------------------------------------------------------------------
//  The queue control block and storage both live in PSRAM. This is safe because
//  the queue is only touched from tasks (never from a hard ISR while the flash
//  cache is disabled): the TWAI driver owns its own internal ISR/FIFO and the
//  NimBLE callbacks run in the host *task*.
static QueueHandle_t createPsramQueue(size_t depth, size_t itemSize) {
  uint8_t*       storage = (uint8_t*)heap_caps_malloc(depth * itemSize,
                                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  StaticQueue_t* qcb     = (StaticQueue_t*)heap_caps_malloc(sizeof(StaticQueue_t),
                                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (storage && qcb) return xQueueCreateStatic(depth, itemSize, storage, qcb);

  // PSRAM unavailable: fall back to a smaller internal-RAM queue.
  if (storage) heap_caps_free(storage);
  if (qcb)     heap_caps_free(qcb);
  return xQueueCreate(256, itemSize);
}

// ---------------------------------------------------------------------------
//  Host -> device control frames (TIMESYNC / PING)
// ---------------------------------------------------------------------------
static void handleHostCommand(const NatRecord* cmd) {
  if (cmd->type == NAT_MSG_TIMESYNC && cmd->len >= 8) {
    uint64_t unix_us = 0;
    for (int i = 0; i < 8; ++i) unix_us |= ((uint64_t)cmd->data[i]) << (8 * i);
    g_epochOffsetUs = unix_us - (uint64_t)esp_timer_get_time();
  }
  // NAT_MSG_PING needs no action: the next STATUS beacon proves liveness.
}

#if NAT_DEBUG_TEXT
static void printRecordText(const NatRecord* r) {
  switch (r->type) {
    case NAT_MSG_CAN: {
      const NatCanPayload* c = (const NatCanPayload*)r->data;
      Serial.printf("[%llu] CAN id=0x%03X dlc=%u\n",
                    (unsigned long long)r->ts_us, c->id, c->dlc);
      break;
    }
    case NAT_MSG_HR: {
      const NatHrPayload* h = (const NatHrPayload*)r->data;
      Serial.printf("[%llu] HR  bpm=%u rr=%u\n",
                    (unsigned long long)r->ts_us, h->bpm, h->rr_count);
      break;
    }
    case NAT_MSG_EEG:
      Serial.printf("[%llu] EEG ch=%u len=%u\n",
                    (unsigned long long)r->ts_us, r->sub, r->len);
      break;
    case NAT_MSG_STATUS: {
      const NatStatusPayload* s = (const NatStatusPayload*)r->data;
      Serial.printf("[STATUS] can=%u/%u eeg=%u hr=%u qpeak=%u qdrop=%u "
                    "muse=%u hr_link=%u can_state=%u psram=%u\n",
                    s->can_rx, s->can_drop, s->eeg_rx, s->hr_rx, s->q_peak,
                    s->q_drop, s->ble_muse, s->ble_hr, s->can_state, s->free_psram);
      break;
    }
    default:
      break;
  }
}
#endif

// ---------------------------------------------------------------------------
//  Core 1: transport task  -  drain queue, batch-encode, USB-CDC out
// ---------------------------------------------------------------------------
static void txTask(void* /*arg*/) {
  static uint8_t batch[NAT_TX_BATCH * (NAT_FRAME_OVERHEAD + NAT_REC_MAX_PAYLOAD)];
  static NatParser parser;
  nat_parser_reset(&parser);

  for (;;) {
    NatRecord rec;
    if (xQueueReceive(g_telemetryQ, &rec, pdMS_TO_TICKS(20)) == pdTRUE) {
#if NAT_DEBUG_TEXT
      printRecordText(&rec);
#else
      size_t   off   = 0;
      uint16_t count = 0;
      do {
        size_t n = nat_frame_encode(&rec, &batch[off], sizeof(batch) - off);
        if (n == 0) break;          // batch buffer full
        off += n;
        count++;
      } while (count < NAT_TX_BATCH &&
               xQueueReceive(g_telemetryQ, &rec, 0) == pdTRUE);
      if (off) Serial.write(batch, off);
#endif
    }

    // Service inbound control bytes from the Pi (non-blocking).
    int avail = Serial.available();
    while (avail-- > 0) {
      NatRecord cmd;
      if (nat_parser_push(&parser, (uint8_t)Serial.read(), &cmd))
        handleHostCommand(&cmd);
    }
  }
}

// ---------------------------------------------------------------------------
//  1 Hz health beacon
// ---------------------------------------------------------------------------
static void statusTask(void* /*arg*/) {
  for (;;) {
    NatStatusPayload s;
    memset(&s, 0, sizeof(s));
    s.can_rx      = g_stats.can_rx;
    s.can_drop    = g_stats.can_drop;
    s.eeg_rx      = g_stats.eeg_rx;
    s.hr_rx       = g_stats.hr_rx;
    s.q_drop      = g_stats.q_drop;
    s.q_used      = (uint16_t)uxQueueMessagesWaiting(g_telemetryQ);
    s.q_peak      = g_stats.q_peak;
    s.can_state   = g_stats.can_state;
    s.ble_muse    = g_stats.ble_muse;
    s.ble_hr      = g_stats.ble_hr;
    s.can_recover = (uint8_t)g_stats.can_recover;
    s.free_psram  = (uint32_t)ESP.getFreePsram();
    s.free_heap   = (uint32_t)ESP.getFreeHeap();
    s.epoch_us    = g_epochOffsetUs;        // host: wall_us = ts_us + epoch_us
    natEnqueue(NAT_MSG_STATUS, 0, &s, sizeof(s));
    vTaskDelay(pdMS_TO_TICKS(NAT_STATUS_PERIOD_MS));
  }
}

// ---------------------------------------------------------------------------
static void logLine(const char* msg) {
  natEnqueue(NAT_MSG_LOG, 0, msg, (uint16_t)strlen(msg));
}

void setup() {
  Serial.begin(115200);                     // native USB-CDC (baud is ignored)
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 1500) delay(10);

  bool psram = psramFound();
  g_telemetryQ = createPsramQueue(NAT_QUEUE_DEPTH, sizeof(NatRecord));

  bool canOk = natCan_begin();
  natBle_begin();

  // Core 0 (ingest): CAN RX + BLE manager (NimBLE host is already on core 0).
  xTaskCreatePinnedToCore(natCan_rxTask, "can_rx", NAT_TASK_CANRX_STACK,
                          nullptr, NAT_TASK_CANRX_PRIO, nullptr, NAT_CORE_INGEST);
  xTaskCreatePinnedToCore(natBle_managerTask, "ble_mgr", NAT_TASK_BLEMGR_STACK,
                          nullptr, NAT_TASK_BLEMGR_PRIO, nullptr, NAT_CORE_INGEST);

  // Core 1 (transport): serialize + USB-CDC TX, plus the status beacon.
  xTaskCreatePinnedToCore(txTask, "tx", NAT_TASK_TX_STACK,
                          nullptr, NAT_TASK_TX_PRIO, nullptr, NAT_CORE_TRANSPORT);
  xTaskCreatePinnedToCore(statusTask, "status", NAT_TASK_STATUS_STACK,
                          nullptr, NAT_TASK_STATUS_PRIO, nullptr, NAT_CORE_TRANSPORT);

  char boot[96];
  snprintf(boot, sizeof(boot),
           "NAT gateway v%s up | PSRAM:%s CAN:%s queue:%u",
           NAT_FW_VERSION, psram ? "ok" : "MISSING", canOk ? "ok" : "FAIL",
           (unsigned)NAT_QUEUE_DEPTH);
  logLine(boot);
}

void loop() {
  // All work runs in the pinned FreeRTOS tasks above.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
