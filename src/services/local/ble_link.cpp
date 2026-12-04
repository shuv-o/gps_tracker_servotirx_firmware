// Bluetooth LE transport of the local link - see ble_link.h.
#include "services/local/ble_link.h"

#include <NimBLEDevice.h>

#include "core/clock.h"
#include "core/config.h"
#include "core/log.h"
#include "services/e2ee/e2ee.h"
#include "services/local/local_link.h"
#include "services/local/local_proto.h"
#include "services/power.h"

namespace blelink {

static const char* TAG = "BLE";
static const char* SVC_UUID = "949c0001-a745-4cae-91d7-1cfa7597562f";
static const char* RX_UUID = "949c0002-a745-4cae-91d7-1cfa7597562f";
static const char* TX_UUID = "949c0003-a745-4cae-91d7-1cfa7597562f";
static constexpr uint32_t SEND_WAIT_MS = 3000;  // longest wait for free NimBLE buffers

static bool s_up = false;
static NimBLEServer* s_srv = nullptr;
static NimBLECharacteristic* s_tx = nullptr;
static volatile bool s_conn = false;
static volatile uint16_t s_connHandle = 0xFFFF;
static volatile uint16_t s_mtu = 23;
static bool s_adv = false;
static uint64_t s_slot = UINT64_MAX;  // slot the current tag/address belong to
static uint64_t s_epoch = 0;
static std::string s_grp;
static uint32_t s_intervalMs = 0;
static uint32_t s_conns = 0, s_sendFail = 0;

class SrvCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, ble_gap_conn_desc* d) override {
    s_connHandle = d->conn_handle;
    s_mtu = 23;
    s_conn = true;
    s_adv = false;  // the controller stops advertising on connect
    s_conns++;
    local::transportUp(local::Transport::Ble);
  }
  void onDisconnect(NimBLEServer*, ble_gap_conn_desc*) override {
    s_conn = false;
    s_connHandle = 0xFFFF;
    local::transportDown(local::Transport::Ble);
    s_slot = UINT64_MAX;  // tick(): new address + tag, advertise again
  }
  void onMTUChange(uint16_t mtu, ble_gap_conn_desc*) override { s_mtu = mtu; }
};

class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    NimBLEAttValue v = c->getValue();
    local::rx(local::Transport::Ble, v.data(), v.length());
  }
};

static SrvCb s_srvCb;
static RxCb s_rxCb;

bool begin() {
  if (s_up) return true;
  if (!cfg().ble_en) {
    LOGI(TAG, "local link over BLE disabled (ble_en=0)");
    return false;
  }
  NimBLEDevice::init("");  // no name: nothing identifying in the air
  NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_RANDOM);
  NimBLEDevice::setMTU(247);
  NimBLEDevice::setPower(ESP_PWR_LVL_P3);
  s_srv = NimBLEDevice::createServer();
  s_srv->setCallbacks(&s_srvCb, false);
  s_srv->advertiseOnDisconnect(false);  // tick() restarts with a fresh address
  NimBLEService* svc = s_srv->createService(SVC_UUID);
  NimBLECharacteristic* rx = svc->createCharacteristic(RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(&s_rxCb);
  s_tx = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY);
  svc->start();
  s_up = true;
  LOGI(TAG, "local link BLE ready");
  return true;
}

static void stopAdv() {
  if (s_adv) NimBLEDevice::getAdvertising()->stop();
  s_adv = false;
}

static bool startAdv(const local::Pins& p, uint64_t slot) {
  uint8_t key[32], tag[8];
  if (!local::advKey(p, key)) return false;
  local::advTag(key, slot, tag);
  e2ee::crypto::wipe(key, sizeof key);
  // fresh random static address (two top bits set; NimBLE stores it little endian)
  uint8_t addr[6];
  e2ee::crypto::randomBytes(addr, sizeof addr);
  addr[5] |= 0xC0;
  int rc = ble_hs_id_set_rnd(addr);
  if (rc) LOGW(TAG, "random address rc=%d", rc);

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData ad, sr;
  ad.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  ad.setCompleteServices(NimBLEUUID(SVC_UUID));
  uint8_t md[11] = {0xFF, 0xFF, 0x01};
  memcpy(md + 3, tag, 8);
  sr.setManufacturerData(std::string((const char*)md, sizeof md));
  adv->setAdvertisementData(ad);
  adv->setScanResponseData(sr);
  adv->setScanResponse(true);
  uint32_t ms = (uint32_t)cfg().ble_adv_ms * (power::parked() ? 2 : 1);
  if (ms > 10240) ms = 10240;
  uint16_t units = (uint16_t)(ms * 1000 / 625);
  adv->setMinInterval(units);
  adv->setMaxInterval(units + units / 8);
  s_adv = adv->start();
  s_intervalMs = ms;
  if (!s_adv) LOGW(TAG, "advertising start failed");
  return s_adv;
}

void tick() {
  if (!s_up || s_conn) return;
  local::Pins p;
  if (!e2ee::localPins(p) || !p.paired) {  // unpaired: nobody could authenticate
    stopAdv();
    s_slot = UINT64_MAX;
    return;
  }
  uint64_t slot = local::advSlot(clockx::now());
  uint32_t want = (uint32_t)cfg().ble_adv_ms * (power::parked() ? 2 : 1);
  if (want > 10240) want = 10240;
  if (s_adv && slot == s_slot && p.epoch == s_epoch && p.grp == s_grp && want == s_intervalMs) return;
  stopAdv();
  if (startAdv(p, slot)) {
    s_slot = slot;
    s_epoch = p.epoch;
    s_grp = p.grp;
  }
}

bool send(const uint8_t* p, size_t n) {
  if (!s_up || !s_conn || !s_tx) return false;
  uint16_t handle = s_tx->getHandle();
  size_t chunk = s_mtu > 3 ? s_mtu - 3 : 20;
  while (n) {
    size_t k = n < chunk ? n : chunk;
    uint32_t t0 = millis();
    for (;;) {
      if (!s_conn) return false;
      struct os_mbuf* om = ble_hs_mbuf_from_flat(p, (uint16_t)k);
      int rc = om ? ble_gattc_notify_custom(s_connHandle, handle, om) : BLE_HS_ENOMEM;  // consumes om
      if (rc == 0) break;
      if ((rc != BLE_HS_ENOMEM && rc != BLE_HS_EBUSY) || millis() - t0 > SEND_WAIT_MS) {
        s_sendFail++;
        LOGW(TAG, "notify failed rc=%d", rc);
        return false;
      }
      vTaskDelay(pdMS_TO_TICKS(5));  // flow control: wait for the controller to drain
    }
    p += k;
    n -= k;
  }
  return true;
}

void disconnect() {
  if (s_up && s_conn && s_srv) s_srv->disconnect(s_connHandle);
}

bool connected() { return s_conn; }

void print(Print& out) {
  if (!s_up) {
    out.println("ble:      off (ble_en=0 or not started)");
    return;
  }
  out.printf("ble:      %s, adv %s every %lu ms, mtu %u, connections %lu, send failures %lu\n",
             s_conn ? "connected" : "idle", s_adv ? "on" : "off", (unsigned long)s_intervalMs, (unsigned)s_mtu,
             (unsigned long)s_conns, (unsigned long)s_sendFail);
}

}  // namespace blelink
