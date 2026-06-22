// ============================================================================
//  nat_ble.cpp  -  NimBLE central: Muse EEG + Coospo H808S HR
// ============================================================================
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <functional>
#include <string.h>

#include "nat_ble.h"
#include "nat_config.h"
#include "nat_shared.h"

// ---------------------------------------------------------------------------
//  Per-device connection slots
// ---------------------------------------------------------------------------
static NimBLEClient* s_museClient = nullptr;
static NimBLEClient* s_hrClient   = nullptr;
static NimBLERemoteCharacteristic* s_museCtrl = nullptr;  // for keep-alive

static volatile bool s_museConnected = false;
static volatile bool s_hrConnected   = false;

// Hand-off from scan callback (host task) -> manager task.
static volatile bool s_musePending = false;
static volatile bool s_hrPending   = false;
static NimBLEAddress s_museAddr;
static NimBLEAddress s_hrAddr;

// ---------------------------------------------------------------------------
//  Notification handlers
// ---------------------------------------------------------------------------
// SIG Heart Rate Measurement (0x2A37): flags + HR(+ energy)(+ RR intervals).
static void hrNotifyCB(NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
  if (len < 2) return;
  uint8_t flags = d[0];
  size_t idx = 1;
  NatHrPayload hr;
  memset(&hr, 0, sizeof(hr));

  if (flags & 0x01) {                  // 16-bit HR value
    if (len < idx + 2) return;
    hr.bpm = (uint16_t)d[idx] | ((uint16_t)d[idx + 1] << 8);
    idx += 2;
  } else {                             // 8-bit HR value
    hr.bpm = d[idx++];
  }
  // bit1 = contact status, bit2 = contact supported
  hr.contact = (((flags >> 1) & 0x03) == 0x03) ? 1 : 0;
  if (flags & 0x08) idx += 2;          // skip energy-expended field
  if (flags & 0x10) {                  // RR intervals present (1/1024 s units)
    uint8_t n = 0;
    while (idx + 1 < len && n < 6) {
      hr.rr[n++] = (uint16_t)d[idx] | ((uint16_t)d[idx + 1] << 8);
      idx += 2;
    }
    hr.rr_count = n;
  }
  natEnqueue(NAT_MSG_HR, 0, &hr, sizeof(hr));
  g_stats.hr_rx++;
}

// Muse EEG channels: forward the raw 20-byte packet verbatim, tagged with the
// channel index in `sub`. Decoding (12-bit unpacking, band powers) is the Pi's
// job - the gateway stays dumb and fast.
typedef std::function<void(NimBLERemoteCharacteristic*, uint8_t*, size_t, bool)> NatNotifyFn;
static NatNotifyFn makeEegCB(uint8_t channel) {
  return [channel](NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
    uint16_t n = (len > NAT_REC_MAX_PAYLOAD) ? NAT_REC_MAX_PAYLOAD : (uint16_t)len;
    natEnqueue(NAT_MSG_EEG, channel, d, n);
    g_stats.eeg_rx++;
  };
}

// ---------------------------------------------------------------------------
//  Client (dis)connect callbacks  -  flip the slot flag so the watchdog rescans
// ---------------------------------------------------------------------------
class MuseClientCB : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*) override {
    s_museConnected = false;
    g_stats.ble_muse = 0;
    s_museCtrl = nullptr;
  }
};
class HrClientCB : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*) override {
    s_hrConnected = false;
    g_stats.ble_hr = 0;
  }
};
static MuseClientCB s_museCb;
static HrClientCB   s_hrCb;

// ---------------------------------------------------------------------------
//  Scan callback  -  only records targets; connecting happens in the manager
// ---------------------------------------------------------------------------
class ScanCB : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* dev) override {
    if (!s_hrConnected && !s_hrPending) {
      bool byUuid = dev->isAdvertisingService(NimBLEUUID(NAT_HR_SERVICE_UUID));
      bool byName = dev->haveName() &&
                    strstr(dev->getName().c_str(), NAT_HR_NAME_HINT) != nullptr;
      if (byUuid || byName) {
        s_hrAddr = dev->getAddress();
        s_hrPending = true;
      }
    }
    if (!s_museConnected && !s_musePending) {
      bool byUuid = dev->isAdvertisingService(NimBLEUUID(NAT_MUSE_SERVICE_UUID));
      bool byName = dev->haveName() &&
                    strstr(dev->getName().c_str(), NAT_MUSE_NAME_HINT) != nullptr;
      if (byUuid || byName) {
        s_museAddr = dev->getAddress();
        s_musePending = true;
      }
    }
    // Both accounted for -> stop scanning (save 2.4 GHz airtime near inverter).
    if ((s_museConnected || s_musePending) && (s_hrConnected || s_hrPending))
      NimBLEDevice::getScan()->stop();
  }
};
static ScanCB s_scanCb;

// ---------------------------------------------------------------------------
//  Muse control command:  [len+1][ascii...][0x0A]
// ---------------------------------------------------------------------------
static void museCmd(NimBLERemoteCharacteristic* ctrl, const char* cmd) {
  if (!ctrl) return;
  uint8_t buf[20];
  uint8_t n = (uint8_t)strlen(cmd);
  if (n > 16) n = 16;
  buf[0] = (uint8_t)(n + 1);          // length includes trailing newline
  memcpy(&buf[1], cmd, n);
  buf[n + 1] = 0x0A;
  ctrl->writeValue(buf, n + 2, false);
}

// ---------------------------------------------------------------------------
//  Connect helpers (run in the manager task, scan stopped)
// ---------------------------------------------------------------------------
static bool connectMuse() {
  if (!s_museClient) {
    s_museClient = NimBLEDevice::createClient();
    s_museClient->setClientCallbacks(&s_museCb, false);
  }
  if (!s_museClient->connect(s_museAddr)) return false;

  NimBLERemoteService* svc = s_museClient->getService(NimBLEUUID(NAT_MUSE_SERVICE_UUID));
  if (!svc) { s_museClient->disconnect(); return false; }

  s_museCtrl = svc->getCharacteristic(NimBLEUUID(NAT_MUSE_CTRL_UUID));

  const char* eegUuids[4] = {
      NAT_MUSE_EEG_TP9_UUID, NAT_MUSE_EEG_AF7_UUID,
      NAT_MUSE_EEG_AF8_UUID, NAT_MUSE_EEG_TP10_UUID};
  uint8_t subscribed = 0;
  for (uint8_t ch = 0; ch < 4; ++ch) {
    NimBLERemoteCharacteristic* chr = svc->getCharacteristic(NimBLEUUID(eegUuids[ch]));
    if (chr && chr->canNotify() && chr->subscribe(true, makeEegCB(ch)))
      subscribed++;
  }
  if (subscribed == 0) { s_museClient->disconnect(); return false; }

  // Start streaming: halt -> preset 21 (4-ch EEG) -> status -> resume.
  museCmd(s_museCtrl, "h");   delay(40);
  museCmd(s_museCtrl, "p21"); delay(40);
  museCmd(s_museCtrl, "s");   delay(40);
  museCmd(s_museCtrl, "d");

  s_museConnected = true;
  g_stats.ble_muse = 1;
  return true;
}

static bool connectHr() {
  if (!s_hrClient) {
    s_hrClient = NimBLEDevice::createClient();
    s_hrClient->setClientCallbacks(&s_hrCb, false);
  }
  if (!s_hrClient->connect(s_hrAddr)) return false;

  NimBLERemoteService* svc = s_hrClient->getService(NimBLEUUID(NAT_HR_SERVICE_UUID));
  if (!svc) { s_hrClient->disconnect(); return false; }

  NimBLERemoteCharacteristic* chr = svc->getCharacteristic(NimBLEUUID(NAT_HR_MEAS_UUID));
  if (!chr || !chr->canNotify() || !chr->subscribe(true, hrNotifyCB)) {
    s_hrClient->disconnect();
    return false;
  }
  s_hrConnected = true;
  g_stats.ble_hr = 1;
  return true;
}

// ---------------------------------------------------------------------------
bool natBle_begin() {
  NimBLEDevice::init(NAT_DEVICE_NAME);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);   // max TX power for EMI margin
  NimBLEDevice::setMTU(247);                // larger ATT MTU for EEG bursts

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&s_scanCb, false);
  scan->setActiveScan(true);                // request scan responses (names)
  scan->setInterval(45);
  scan->setWindow(15);
  return true;
}

// ---------------------------------------------------------------------------
void natBle_managerTask(void* /*arg*/) {
  uint32_t lastKeepalive = 0;

  for (;;) {
    NimBLEScan* scan = NimBLEDevice::getScan();

    // ---- Service pending connections (scan must be stopped first) ----------
    if (s_musePending || s_hrPending) {
      if (scan->isScanning()) scan->stop();
      if (s_musePending) { s_musePending = false; connectMuse(); }
      if (s_hrPending)   { s_hrPending   = false; connectHr();  }
    }

    // ---- Keep scanning until both links are up; then go quiet --------------
    bool needScan = (!s_museConnected || !s_hrConnected);
    if (needScan && !scan->isScanning()) {
      scan->clearResults();
      scan->start(0, nullptr, false);       // 0 = scan until stopped
    } else if (!needScan && scan->isScanning()) {
      scan->stop();
    }

    // ---- Muse keep-alive: re-issue "resume" so EEG never stalls ------------
    uint32_t now = millis();
    if (s_museConnected && s_museCtrl &&
        (now - lastKeepalive) >= NAT_MUSE_KEEPALIVE_MS) {
      lastKeepalive = now;
      museCmd(s_museCtrl, "d");
    }

    vTaskDelay(pdMS_TO_TICKS(NAT_BLE_WATCHDOG_MS));
  }
}
