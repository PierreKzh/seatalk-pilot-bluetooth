#pragma once
// BLE "Nordic UART Service" (NUS) link: a wireless serial terminal for the phone.
//
// Works with generic apps: "Serial Bluetooth Terminal" (Android), "nRF Connect",
// "Bluefruit Connect" (Android and iPhone).
//   service 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
//   RX (phone -> ESP32, write)          6E400002-...  : REQUIRES pairing with the PIN
//   TX (ESP32 -> phone, notification)   6E400003-...  : text lines ending with \n
//
// Security: anyone in range can READ the lines, but only a phone paired with the PIN can
// WRITE (and so send commands to the pilot).
// Up to 3 devices connected at once: they all receive the same lines; their commands go
// through the same rules (one key at a time for everybody).

#include <stdint.h>

static constexpr uint8_t kBleMaxClients = 3;

struct BleMsg {
  uint16_t conn;      // handle of the sending connection
  uint8_t len;
  uint8_t data[100];  // one write from the phone (truncated beyond)
};

void bleBegin(const char* name, uint32_t passkey);
uint8_t bleClientCount();
void bleSetPasskey(uint32_t passkey);  // new PIN for future pairings; deletes existing bonds
void bleSendLine(const char* line);  // to every subscribed device; appends \n, splits by MTU
bool bleReadMsg(BleMsg& m);          // one received write, in arrival order
int bleTakeDisconnect();             // handle of a closed connection, or -1
