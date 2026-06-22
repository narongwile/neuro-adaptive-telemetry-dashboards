// ============================================================================
//  nat_canbus.cpp  -  TWAI ingest + bus-off recovery
// ============================================================================
#include <Arduino.h>
#include <driver/twai.h>

#include "nat_canbus.h"
#include "nat_config.h"
#include "nat_shared.h"

// ---- Software acceptance whitelist ----------------------------------------
// TWAI's single hardware filter cannot express several disjoint IDs without
// also passing junk, so we accept-all in hardware and filter cheaply here.
#if NAT_CAN_FILTER_ENABLE
static const uint32_t kWhitelist[] = {
  NAT_CANID_VCU_STATUS,  NAT_CANID_VCU_DYNAMICS,
  NAT_CANID_INVERTER_1,  NAT_CANID_INVERTER_2,
  NAT_CANID_BMS_SUMMARY, NAT_CANID_SAFETY_LOOP,
};
static inline bool idAllowed(uint32_t id) {
  for (size_t i = 0; i < sizeof(kWhitelist) / sizeof(kWhitelist[0]); ++i)
    if (kWhitelist[i] == id) return true;
  return false;
}
#else
static inline bool idAllowed(uint32_t) { return true; }
#endif

// ---------------------------------------------------------------------------
bool natCan_begin() {
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)NAT_CAN_TX_PIN,
                                  (gpio_num_t)NAT_CAN_RX_PIN,
                                  TWAI_MODE_NORMAL);
  g_config.rx_queue_len = NAT_CAN_RX_QUEUE_LEN;
  g_config.tx_queue_len = NAT_CAN_TX_QUEUE_LEN;

  twai_timing_config_t t_config = NAT_CAN_TIMING;
  // Accept-all in hardware; the whitelist above does the real selection.
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;

  // Watch for bus-off and recovery so we can self-heal under inverter EMI.
  twai_reconfigure_alerts(TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED |
                              TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_ERR_PASS,
                          nullptr);
  g_stats.can_state = TWAI_STATE_RUNNING;
  return true;
}

// ---------------------------------------------------------------------------
void natCan_rxTask(void* /*arg*/) {
  twai_message_t msg;
  NatCanPayload pl;
  uint32_t lastStatePoll = 0;

  for (;;) {
    // Block briefly for the next frame; the timeout also bounds alert latency.
    esp_err_t rc = twai_receive(&msg, pdMS_TO_TICKS(10));
    if (rc == ESP_OK) {
      if (idAllowed(msg.identifier)) {
        pl.id    = msg.identifier;
        pl.dlc   = msg.data_length_code;
        pl.flags = (msg.extd ? NAT_CAN_FLAG_EXT : 0) |
                   (msg.rtr  ? NAT_CAN_FLAG_RTR : 0);
        memset(pl.data, 0, sizeof(pl.data));
        uint8_t n = msg.data_length_code > 8 ? 8 : msg.data_length_code;
        memcpy(pl.data, msg.data, n);
        // sub carries the CAN flags so the host need not re-derive them.
        if (natEnqueue(NAT_MSG_CAN, pl.flags, &pl, sizeof(NatCanPayload)))
          g_stats.can_rx++;
      } else {
        g_stats.can_drop++;   // filtered out by whitelist
      }
    }

    // ---- EMI resilience: service bus-off / recovery alerts -----------------
    uint32_t alerts = 0;
    if (twai_read_alerts(&alerts, 0) == ESP_OK && alerts) {
      if (alerts & TWAI_ALERT_BUS_OFF) {
        twai_initiate_recovery();          // begin 128*11-bit recovery sequence
        g_stats.can_recover++;
      }
      if (alerts & TWAI_ALERT_BUS_RECOVERED) {
        twai_start();                      // back online after recovery
      }
      // RX_QUEUE_FULL / ERR_PASS are surfaced via can_state below.
    }

    // Refresh the published bus state at ~50 Hz (cheap, non-blocking).
    uint32_t now = millis();
    if (now - lastStatePoll >= 20) {
      lastStatePoll = now;
      twai_status_info_t st;
      if (twai_get_status_info(&st) == ESP_OK)
        g_stats.can_state = (uint8_t)st.state;
    }
  }
}
