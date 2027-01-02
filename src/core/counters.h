#pragma once
// Device-wide event counters, reported in the "health" telemetry message.
// Add a counter = add one X(name) line. It is automatically serialised.
#include <Arduino.h>

#define DEVICE_COUNTERS(X) \
  X(modem_power_cycles) X(modem_hard_resets) X(modem_soft_resets) X(radio_cycles) \
  X(pdp_reattach) X(reg_failures) X(rat_fallbacks) X(rat_restores) \
  X(at_timeouts) X(at_errors) \
  X(mqtt_connects) X(mqtt_connect_fail) X(mqtt_conn_lost) X(mqtt_pub_ok) X(mqtt_pub_fail) \
  X(mqtt_rx) X(broker_failovers) \
  X(q_stored) X(q_replayed) X(q_dropped) X(q_prio_dropped) X(msg_dropped) \
  X(gnss_fixes) X(gnss_fix_lost) X(gnss_stale) X(gnss_jumps) X(gnss_held) X(gnss_restarts) X(agnss_ok) X(agnss_fail) X(lbs_ok) X(lbs_fail) X(wifi_scans) X(wifi_fail) X(geo_ok) X(geo_notfound) X(geo_fail) \
  X(obd_requests) X(obd_timeouts) X(obd_neg_resp) X(obd_reinit) \
  X(can_rx) X(can_tx) X(can_tx_fail) X(can_bus_off) \
  X(ota_ok) X(ota_fail) X(cmds) X(cmd_refused) X(task_stalls) X(watchdog_reports) \
  X(e2ee_sealed) X(e2ee_withheld) X(e2ee_keyx) X(e2ee_pair_ok) X(e2ee_pair_fail) \
  X(e2ee_bundle_ok) X(e2ee_bundle_rej) X(e2ee_cmd_ok) X(e2ee_cmd_rej) \
  X(alert_raised) X(alert_drop) \
  X(diag_sent) X(diag_fail) X(diag_refused) X(immob_changes) \
  X(sms_rx) X(sms_bad) X(sms_kept) X(call_rx) X(call_rejected) X(call_unsealed) \
  X(sms_tx) X(sms_tx_fail) X(sms_limited) X(sms_cmd) X(sms_cmd_refused) X(ussd_tx) \
  X(local_sessions) X(local_auth_fail) X(local_drop) X(local_cmds) X(local_wifi_on) X(local_hist) X(local_fw) X(wifinet_joins)

struct Counters {
#define X(n) uint32_t n;
  DEVICE_COUNTERS(X)
#undef X
};

extern Counters g_cnt;

#define CNT_INC(field) __atomic_fetch_add(&g_cnt.field, 1, __ATOMIC_RELAXED)
#define CNT_ADD(field, v) __atomic_fetch_add(&g_cnt.field, (v), __ATOMIC_RELAXED)

// Iterate: forEachCounter([](const char* name, uint32_t v){ ... });
template <typename F>
void forEachCounter(F f) {
#define X(n) f(#n, g_cnt.n);
  DEVICE_COUNTERS(X)
#undef X
}
