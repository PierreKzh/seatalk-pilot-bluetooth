#include "ble_link.h"

#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string.h>

static_assert(kBleMaxClients <= CONFIG_BT_NIMBLE_MAX_CONNECTIONS, "NimBLE limits the number of connections");

namespace {

constexpr const char* kServiceUuid = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr const char* kRxUuid = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr const char* kTxUuid = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

NimBLEServer* g_server = nullptr;
NimBLECharacteristic* g_tx = nullptr;

// Written by the NimBLE task, read by loop().
QueueHandle_t g_rx_queue = nullptr;          // BleMsg
QueueHandle_t g_disconnect_queue = nullptr;  // uint16_t

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, ble_gap_conn_desc*) override {
    // Keep advertising while there is room for another device.
    if (s->getConnectedCount() < kBleMaxClients) NimBLEDevice::startAdvertising();
  }
  void onDisconnect(NimBLEServer*, ble_gap_conn_desc* desc) override {
    const uint16_t h = desc->conn_handle;
    xQueueSend(g_disconnect_queue, &h, 0);
    NimBLEDevice::startAdvertising();
  }
};

class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, ble_gap_conn_desc* desc) override {
    NimBLEAttValue v = c->getValue();
    BleMsg m;
    m.conn = desc->conn_handle;
    m.len = static_cast<uint8_t>(v.length() < sizeof m.data ? v.length() : sizeof m.data);
    memcpy(m.data, v.data(), m.len);
    xQueueSend(g_rx_queue, &m, 0);  // queue full: write lost
  }
};

ServerCb g_server_cb;
RxCb g_rx_cb;

}  // namespace

void bleBegin(const char* name, uint32_t passkey) {
  g_rx_queue = xQueueCreate(16, sizeof(BleMsg));
  g_disconnect_queue = xQueueCreate(8, sizeof(uint16_t));

  NimBLEDevice::init(name);
  NimBLEDevice::setMTU(247);
  // Pairing with a fixed PIN: the ESP32 "displays" the code, the phone types it in.
  NimBLEDevice::setSecurityAuth(true, true, true);  // bonding, MITM, secure connections
  NimBLEDevice::setSecurityPasskey(passkey);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);

  g_server = NimBLEDevice::createServer();
  g_server->setCallbacks(&g_server_cb);
  NimBLEService* svc = g_server->createService(kServiceUuid);
  g_tx = svc->createCharacteristic(kTxUuid, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic* rx = svc->createCharacteristic(
      kRxUuid, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::WRITE_ENC |
                   NIMBLE_PROPERTY::WRITE_AUTHEN);
  rx->setCallbacks(&g_rx_cb);
  svc->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(kServiceUuid);
  adv->setScanResponse(true);
  NimBLEDevice::startAdvertising();
}

void bleSetPasskey(uint32_t passkey) {
  NimBLEDevice::setSecurityPasskey(passkey);
  NimBLEDevice::deleteAllBonds();
}

uint8_t bleClientCount() { return g_server ? static_cast<uint8_t>(g_server->getConnectedCount()) : 0; }

void bleSendLine(const char* line) {
  if (g_server == nullptr || g_tx == nullptr) return;
  if (g_tx->getSubscribedCount() == 0) return;
  // Smallest MTU among connected devices (one notification goes to all of them).
  uint16_t mtu = 247;
  for (uint16_t h : g_server->getPeerDevices()) {
    const uint16_t m = g_server->getPeerMTU(h);
    if (m >= 23 && m < mtu) mtu = m;
  }
  char buf[260];
  const size_t n = strnlen(line, sizeof buf - 2);
  memcpy(buf, line, n);
  buf[n] = '\n';
  const size_t total = n + 1;
  const size_t chunk = mtu - 3;
  for (size_t off = 0; off < total; off += chunk) {
    const size_t len = (total - off < chunk) ? total - off : chunk;
    g_tx->setValue(reinterpret_cast<const uint8_t*>(buf + off), len);
    g_tx->notify();
  }
}

bool bleReadMsg(BleMsg& m) { return g_rx_queue && xQueueReceive(g_rx_queue, &m, 0) == pdTRUE; }

int bleTakeDisconnect() {
  uint16_t h;
  if (g_disconnect_queue && xQueueReceive(g_disconnect_queue, &h, 0) == pdTRUE) return h;
  return -1;
}
