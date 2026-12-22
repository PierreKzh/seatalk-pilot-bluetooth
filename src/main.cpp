// SeaTalk 1 interface for ESP32: bus reading + autopilot key transmission.
//
// Transmit: TX pin -> 1 k -> Q2 base, Q2 collector -> DATA. TX pin high = DATA pulled low.
// At rest the TX pin is an output at 0 (Q2 off). Safety rules: see seatalk_tx.h.
//  - STK_ARM_REQUIRED=0 (default): permanently armed, like a real ST head;
//    STK_ARM_REQUIRED=1: disarmed at boot, "!ARM" arms for 10 min, "!DISARM" disarms;
//  - Standby ("!STBY" or the physical button) is ALWAYS accepted, even when disarmed;
//  - every transmitted bit is read back in the middle of the bit: on the first mismatch the
//    line is released and the frame dropped (collision / late edge -> retry after 10-50 ms,
//    up to 10 tries for Standby and 5 for the other keys);
//  - a Standby that the pilot does not apply is sent again, up to 3 times.
//
// Receive chain:
//   edge on RX pin --(interrupt, IRAM)--> ring buffer {time µs, level}
//   loop() --> SoftUartDecoder (9-bit characters) --> DatagramParser --> text output
//
// Output (USB 115200 baud, and BLE "Nordic UART" when built with STK_BLE=1):
//   P AUTO 41 19 -2 1 -     pilot status after each 84: mode, course x2, heading, rudder, armed,
//                           alarms ("-" or tokens such as DRIVE_STOPPED,TXT_STARTUP)
//   R <ms> 84* 66 A0 ...    raw bytes, new line at each 9th bit (marked "*")
//   R <ms> -- 66 A0 ...     bytes received without a command byte before them (orphans)
//        ... {FE}           framing error at that point
//   D <ms> 84 PILOT ...     decoded 83 / 84 / 86 / 9A / 9C ... (fields with "?" are not validated)
//   X <ms> truncated ...    interrupted datagram
//   S ...                   statistics
//   E ...                   time between edges (command 'e', for diagnostics)
//   # ...                   messages (TX sent / CONFIRMED / ALERT / refused / aborted / resend,
//                           ALARM <tokens> / ALARM cleared ...)
//
// Commands (USB or BLE): r d p s e h (single letter, no Enter)
// Transmit: "!" + word + Enter: !AUTO !STBY !+1 !-1 !+10 !-10 !TACKPORT !TACKSTBD !STATUS
//           !ARM !DISARM; "!PIN" (USB only)

#include <Arduino.h>

#include "esp_timer.h"
#include "seatalk_alarms.h"
#include "seatalk_decode.h"
#include "seatalk_parser.h"
#include "seatalk_tx.h"
#include "soft_uart_decoder.h"
#include "esp_random.h"
#include <Preferences.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

#ifndef STK_RX_PIN
#define STK_RX_PIN 21
#endif
#ifndef STK_RX_INVERTED
#define STK_RX_INVERTED 0
#endif
#ifndef STK_BLE
#define STK_BLE 1
#endif
#ifndef STK_BLE_NAME
#define STK_BLE_NAME "SeaTalk-Pilot"
#endif
#ifndef STK_BLE_PASSKEY
#define STK_BLE_PASSKEY 123456  // CHANGE THIS PIN (6 digits), see platformio.ini
#endif
#ifndef STK_TX_PIN
#define STK_TX_PIN 32
#endif
#ifndef STK_TX_ENABLED
#define STK_TX_ENABLED 1
#endif
#ifndef STK_TX_SENDER_X
#define STK_TX_SENDER_X 4  // we present ourselves as the ST6002 (X=4, validated by capture)
#endif
#ifndef STK_ARM_REQUIRED
#define STK_ARM_REQUIRED 0
#endif
#ifndef STK_BUTTON_PIN
#define STK_BUTTON_PIN 27  // button to GND, internal pull-up
#endif
#ifndef STK_LED_PIN
#define STK_LED_PIN 33  // GPIO -> 330 ohm -> LED -> GND
#endif

static_assert(STK_BLE_PASSKEY >= 0 && STK_BLE_PASSKEY <= 999999LL,
              "STK_BLE_PASSKEY (ble_passkey in local.ini) must have at most 6 digits: BLE limit");
static_assert(STK_RX_PIN < 32, "reading GPIO_IN_REG directly requires a pin < 32");

#if STK_BLE
#include "ble_link.h"
#endif

using namespace seatalk;

// ---------------------------------------------------------------------------
// Interrupt: edge timestamping
// ---------------------------------------------------------------------------

struct EdgeEvent {
  uint32_t t_us;
  uint8_t level;
};

static constexpr uint32_t kEdgeBufSize = 2048;  // power of 2; ~0.5 s of continuous traffic
static EdgeEvent s_edges[kEdgeBufSize];
static uint32_t s_head = 0;  // written by the interrupt
static uint32_t s_tail = 0;  // written by loop()
static volatile uint32_t s_overflows = 0;

static void IRAM_ATTR onRxEdge() {
  const uint32_t t = static_cast<uint32_t>(esp_timer_get_time());
  const uint8_t level = static_cast<uint8_t>((REG_READ(GPIO_IN_REG) >> STK_RX_PIN) & 1u) ^ (STK_RX_INVERTED ? 1u : 0u);
  const uint32_t head = __atomic_load_n(&s_head, __ATOMIC_RELAXED);
  const uint32_t next = (head + 1) & (kEdgeBufSize - 1);
  if (next == __atomic_load_n(&s_tail, __ATOMIC_ACQUIRE)) {
    s_overflows = s_overflows + 1;
    return;
  }
  s_edges[head].t_us = t;
  s_edges[head].level = level;
  __atomic_store_n(&s_head, next, __ATOMIC_RELEASE);
}

static uint8_t lineLevel() {
  return static_cast<uint8_t>(digitalRead(STK_RX_PIN) ^ (STK_RX_INVERTED ? 1 : 0));
}

// ---------------------------------------------------------------------------
// Text output
// ---------------------------------------------------------------------------

static void out(const char* line) {
  Serial.println(line);
#if STK_BLE
  bleSendLine(line);
#endif
}

struct Options {
  bool raw = true;          // R lines
  bool decoded = true;      // D / X lines
  bool pilot_only = false;  // R lines limited to 84, 86 and 95 datagrams
} g_opt;

// Raw line: a command byte (9th bit = 1) starts a new line.
class RawLine {
 public:
  void addChar(const RxChar& c) {
    if (c.cmd || !active_) {
      flush();
      active_ = true;
      first_ = c.data;
      first_is_cmd_ = c.cmd;
      count_ = 0;
      pos_ = 0;
      put("R %lu ", static_cast<unsigned long>(millis()));
      if (!c.cmd) put("%s", "-- ");
    }
    put(count_ == 0 ? "%02X%s" : " %02X%s", c.data, c.cmd ? "*" : "");
    count_++;
    last_ms_ = millis();
    if (count_ >= 24) {
      put("%s", " ...");
      flush();
    }
  }
  void addFramingError() {
    if (!active_) {
      active_ = true;
      first_is_cmd_ = false;
      pos_ = 0;
      put("R %lu", static_cast<unsigned long>(millis()));
    }
    put("%s", " {FE}");
    flush();
  }
  void flushIfIdle() {
    if (active_ && millis() - last_ms_ > 20) flush();
  }
  void flush() {
    if (!active_) return;
    active_ = false;
    if (!g_opt.raw) return;
    if (g_opt.pilot_only && !(first_is_cmd_ && (first_ == 0x83 || first_ == 0x84 || first_ == 0x86 || first_ == 0x95 || first_ == 0x9A))) return;
    out(buf_);
  }

 private:
  template <typename... A>
  void put(const char* fmt, A... a) {
    if (pos_ + 1 >= sizeof buf_) return;
    const int r = snprintf(buf_ + pos_, sizeof buf_ - pos_, fmt, a...);
    if (r > 0) pos_ = min(pos_ + static_cast<size_t>(r), sizeof buf_ - 1);
  }

  char buf_[160];
  size_t pos_ = 0;
  bool active_ = false;
  uint8_t first_ = 0;
  bool first_is_cmd_ = false;
  uint8_t count_ = 0;
  uint32_t last_ms_ = 0;
};

// ---------------------------------------------------------------------------
// Wiring decoder -> parser -> output
// ---------------------------------------------------------------------------

static KeyGuard g_guard;
static AlarmTracker g_alarms;

// "# ALARM <tokens> (83=.. M=.. SS=..)" or "# ALARM cleared", sent when the set of alarms changes.
static void reportAlarms() {
  if (!g_alarms.takeChanged()) return;
  char line[120];
  if (!g_alarms.active()) {
    out("# ALARM cleared");
    return;
  }
  char tokens[80];
  g_alarms.format(tokens, sizeof tokens);
  snprintf(line, sizeof line, "# ALARM %s (83=%02X M=%02X SS=%02X)", tokens, g_alarms.fault(), g_alarms.mBits(),
           g_alarms.ssBits());
  out(line);
}

// LED: short flash per valid datagram, long flash on framing error,
// steady while the button is held (wiring test).
static uint32_t g_led_until_ms = 0;
static void ledPulse(uint32_t ms) {
  const uint32_t until = millis() + ms;
  if (static_cast<int32_t>(until - g_led_until_ms) > 0) g_led_until_ms = until;
}

class App : public CharSink, public DatagramSink {
 public:
  App() : decoder_(*this, 4800), parser_(*this) {}

  SoftUartDecoder& decoder() { return decoder_; }
  DatagramParser& parser() { return parser_; }
  RawLine& raw() { return raw_; }

  void onChar(const RxChar& c) override {
    raw_.addChar(c);
    parser_.push(c.data, c.cmd, c.t_us);
  }

  void onFramingError(uint32_t) override {
    raw_.addFramingError();
    parser_.abort();
    ledPulse(300);
  }

  void onDatagram(const Datagram& d) override {
    ledPulse(30);
    Fault83 f;
    bool alarms_seen = false;
    if (decode83(d, f)) {
      g_alarms.on83(f.code, millis());
      alarms_seen = true;
    }
    char head_text[20];
    if (decode9A(d, head_text, sizeof head_text)) {
      g_alarms.onText(head_text, millis());
      alarms_seen = true;
    }
    if (d.len >= 1 && d.b[0] == 0x84) {  // 95s (setup page) do not count
      Pilot84 p;
      if (decode84(d, p)) {
        PilotState st;
        st.valid = true;
        st.t_ms = millis();
        st.is_auto = pilotIsAuto(p.mode_z);
        st.course_x2 = p.course_x2;
        g_guard.onPilot(st);
        g_alarms.on84(p.m_byte, p.ss, millis());
        alarms_seen = true;
        // Status line for the app (always sent, regardless of the r/d/p options):
        // P <AUTO|STANDBY> <course in half degrees> <heading, whole degrees rounded half up like the ST heads> <rudder> <armed 0/1> <alarms>
        // <alarms> = "-" or comma separated tokens (see seatalk_alarms.h).
        char al[80];
        g_alarms.format(al, sizeof al);
        char pl[140];
        snprintf(pl, sizeof pl, "P %s %u %u %d %d %s", st.is_auto ? "AUTO" : "STANDBY", p.course_x2, static_cast<unsigned>((p.heading_x2 + 1) / 2) % 360,
                 p.rudder, g_guard.armed(millis()) ? 1 : 0, al);
        raw_.flush();
        out(pl);
      }
    }
    if (alarms_seen) {
      raw_.flush();
      reportAlarms();
    }
    if (!g_opt.decoded) return;
    char text[200];
    if (formatDecoded(d, text, sizeof text) == 0) return;  // not a decoded datagram type
    char line[220];
    snprintf(line, sizeof line, "D %lu %s", static_cast<unsigned long>(millis()), text);
    raw_.flush();  // the R line of the same datagram goes first
    out(line);
  }

  void onTruncated(const Datagram& d, uint8_t expected) override {
    if (!g_opt.decoded) return;
    char hex[80];
    formatHex(d, hex, sizeof hex);
    char line[140];
    snprintf(line, sizeof line, "X %lu truncated (%u/%u bytes): %s", static_cast<unsigned long>(millis()), d.len,
             expected, hex);
    out(line);
  }

 private:
  SoftUartDecoder decoder_;
  DatagramParser parser_;
  RawLine raw_;
};

static App g_app;

// ---------------------------------------------------------------------------
// Transmission
// ---------------------------------------------------------------------------

static uint32_t g_last_edge_us = 0;  // last edge seen by loop() (clamped to 1 s in the past)

static inline uint8_t busNow() {
  return static_cast<uint8_t>(((REG_READ(GPIO_IN_REG) >> STK_RX_PIN) & 1u) ^ (STK_RX_INVERTED ? 1u : 0u));
}
static inline uint32_t nowUs() { return static_cast<uint32_t>(esp_timer_get_time()); }
static inline void waitUntil(uint32_t t) {
  while (static_cast<int32_t>(nowUs() - t) < 0) {
  }
}
static inline void txPull(bool pull_low) { digitalWrite(STK_TX_PIN, pull_low ? HIGH : LOW); }

enum class TxResult : uint8_t { Ok, BusBusy, Collision, NoDrive, Late };

// An edge sent more than 40 µs late (BLE interrupt, mostly on the single-core C3) may be
// misread by the course computer: the frame is cut and retried.
static constexpr uint32_t kMaxLateUs = 40;
static uint32_t g_tx_max_late_us = 0;  // worst lateness of the last frame (diagnostics)

static constexpr uint32_t kIdleBeforeTxUs = 3000;  // > one character (2.3 ms)

// Sends a datagram bit by bit, reading each bit back in its middle (3 samples: 40, 50, 60 %).
// Sent 1 but bus read 0 -> another device is talking: Collision.
// Sent 0 but bus read 1 -> we cannot pull the line (Q2 or its wiring): NoDrive.
// In both cases the line is released immediately.
static TxResult sendFrame(const uint8_t* b, uint8_t n, uint8_t& fail_byte, uint8_t& fail_bit) {
  // Edges not processed yet = recent activity.
  if (__atomic_load_n(&s_head, __ATOMIC_ACQUIRE) != s_tail) return TxResult::BusBusy;
  const uint32_t start = nowUs();
  if (!busNow() || static_cast<int32_t>(start - g_last_edge_us) < static_cast<int32_t>(kIdleBeforeTxUs))
    return TxResult::BusBusy;

  const uint32_t t0 = start + 10;
  g_tx_max_late_us = 0;
  for (uint8_t c = 0; c < n; ++c) {
    const uint16_t lv = frameLevels(b[c], c == 0);
    for (uint8_t i = 0; i < 11; ++i) {
      const uint32_t nb = static_cast<uint32_t>(c) * 11u + i;
      const uint32_t ts = t0 + static_cast<uint32_t>((static_cast<uint64_t>(nb) * 1000000ULL) / 4800ULL);
      const uint8_t want = (lv >> i) & 1u;
      waitUntil(ts);
      if (nb == 0 && !busNow()) {  // someone started just before us
        txPull(false);
        return TxResult::BusBusy;
      }
      txPull(want == 0);
      const uint32_t late = nowUs() - ts;
      if (late > g_tx_max_late_us) g_tx_max_late_us = late;
      if (late > kMaxLateUs) {
        txPull(false);
        fail_byte = c;
        fail_bit = i;
        return TxResult::Late;
      }
      uint8_t bad = 0;
      waitUntil(ts + 83);
      bad += busNow() != want;
      waitUntil(ts + 104);
      bad += busNow() != want;
      waitUntil(ts + 125);
      bad += busNow() != want;
      if (bad >= 2) {
        txPull(false);
        fail_byte = c;
        fail_bit = i;
        return want ? TxResult::Collision : TxResult::NoDrive;
      }
    }
  }
  txPull(false);
  waitUntil(t0 + static_cast<uint32_t>((static_cast<uint64_t>(n) * 11ULL * 1000000ULL) / 4800ULL));
  return TxResult::Ok;
}

struct TxRequest {
  bool active = false;
  PilotKey key = PilotKey::Standby;
  uint8_t collisions = 0;
  uint32_t next_us = 0;
  uint32_t first_ms = 0;
} g_tx;

// Standby resends left for the current Standby request (see KeyGuard::kStandbyResends).
static uint8_t g_standby_resends = 0;

static void requestKey(PilotKey k, const char* origin) {
  char line[140];
#if !STK_TX_ENABLED
  snprintf(line, sizeof line, "# TX refused (%s): transmission disabled at build time", pilotKeyName(k));
  out(line);
  return;
#endif
  const Verdict v = g_guard.check(k, millis());
  if (v != Verdict::Ok) {
    snprintf(line, sizeof line, "# TX refused (%s, %s): %s", pilotKeyName(k), origin, verdictText(v));
    out(line);
    return;
  }
  if (g_tx.active && k != PilotKey::Standby) {
    snprintf(line, sizeof line, "# TX refused (%s): %s already being sent", pilotKeyName(k), pilotKeyName(g_tx.key));
    out(line);
    return;
  }
  if (k == PilotKey::Standby && strcmp(origin, "resend") != 0) g_standby_resends = 0;  // new request
  g_tx.active = true;  // Standby replaces a pending send
  g_tx.key = k;
  g_tx.collisions = 0;
  g_tx.next_us = nowUs();
  g_tx.first_ms = millis();
  snprintf(line, sizeof line, "# TX request %s (%s)", pilotKeyName(k), origin);
  out(line);
}

static void processTx() {
  if (!g_tx.active) return;
  if (static_cast<int32_t>(nowUs() - g_tx.next_us) < 0) return;
  char line[160];
  // The rules are checked again at send time (the state may have changed).
  const Verdict v = g_guard.check(g_tx.key, millis());
  if (v != Verdict::Ok) {
    snprintf(line, sizeof line, "# TX aborted (%s): %s", pilotKeyName(g_tx.key), verdictText(v));
    out(line);
    g_tx.active = false;
    return;
  }
  if (millis() - g_tx.first_ms > 1500) {
    snprintf(line, sizeof line, "# TX aborted (%s): bus never free for 1.5 s", pilotKeyName(g_tx.key));
    out(line);
    g_tx.active = false;
    return;
  }
  uint8_t b[4];
  buildKey86(STK_TX_SENDER_X, g_tx.key, b);
  uint8_t fb = 0, fbit = 0;
  const TxResult r = sendFrame(b, 4, fb, fbit);
  switch (r) {
    case TxResult::Ok:
      g_guard.onSent(g_tx.key, millis());
      ledPulse(400);
      if (isTackKey(g_tx.key)) {
        snprintf(line, sizeof line,
                 "# TX sent %02X %02X %02X %02X (%s), echo OK, max lateness %luus, expected a %d to %d deg turn to %s",
                 b[0], b[1], b[2], b[3], pilotKeyName(g_tx.key), (unsigned long)g_tx_max_late_us, KeyGuard::kTackMinDeg,
                 KeyGuard::kTackMaxDeg, tackSign(g_tx.key) < 0 ? "port" : "starboard");
      } else if (g_tx.key == PilotKey::Auto || g_tx.key == PilotKey::Standby) {
        snprintf(line, sizeof line, "# TX sent %02X %02X %02X %02X (%s), echo OK, max lateness %luus, waiting for 84...", b[0], b[1],
                 b[2], b[3], pilotKeyName(g_tx.key), (unsigned long)g_tx_max_late_us);
      } else {
        const uint16_t e = g_guard.expectedCourseX2();
        snprintf(line, sizeof line, "# TX sent %02X %02X %02X %02X (%s), echo OK, max lateness %luus, expected course %u.%u",
                 b[0], b[1], b[2], b[3], pilotKeyName(g_tx.key), (unsigned long)g_tx_max_late_us, e / 2,
                 (e & 1) ? 5 : 0);
      }
      out(line);
      g_tx.active = false;
      break;
    case TxResult::BusBusy:
      g_tx.next_us = nowUs() + 2000 + (esp_random() % 3000);
      break;
    case TxResult::Late:
    case TxResult::Collision: {
      // Standby must get through: more tries (a cut frame is ignored by the course
      // computer, so resending never applies the key twice).
      const uint8_t max_tries = (g_tx.key == PilotKey::Standby) ? 10 : 5;
      g_tx.collisions++;
      snprintf(line, sizeof line, "# TX %s (%s) byte %u bit %u, try %u/%u",
               r == TxResult::Late ? "late edge" : "collision", pilotKeyName(g_tx.key), fb, fbit,
               g_tx.collisions, max_tries);
      out(line);
      if (g_tx.collisions >= max_tries) {
        out("# TX aborted: too many failed tries");
        g_tx.active = false;
      } else {
        g_tx.next_us = nowUs() + 10000 + (esp_random() % 40001);  // 10 to 50 ms
      }
      break;
    }
    case TxResult::NoDrive:
      snprintf(line, sizeof line,
               "# TX aborted (%s): no echo, the line does not go low (byte %u bit %u). Check Q2 and its wiring.",
               pilotKeyName(g_tx.key), fb, fbit);
      out(line);
      g_tx.active = false;
      break;
  }
}

static void processConfirm() {
  const ConfirmState cs = g_guard.poll(millis());
  if (cs == ConfirmState::Idle || cs == ConfirmState::Pending) return;
  const PilotState& p = g_guard.pilot();
  char line[160];
  if (cs != ConfirmState::Ok && g_guard.lastKey() == PilotKey::Standby) {
    // Standby not applied: resend it (harmless if the pilot is already in Standby).
    if (g_standby_resends < KeyGuard::kStandbyResends) {
      g_standby_resends++;
      snprintf(line, sizeof line, "# TX resend STANDBY (%u/%u): pilot still %s", g_standby_resends,
               KeyGuard::kStandbyResends, p.is_auto ? "in AUTO" : "silent (no 84)");
      out(line);
      requestKey(PilotKey::Standby, "resend");
      return;
    }
    snprintf(line, sizeof line, "# TX ALERT STANDBY not applied after %u resends: PILOT STILL IN AUTO. Take the helm!",
             KeyGuard::kStandbyResends);
    out(line);
    ledPulse(4000);
    return;
  }
  if (cs == ConfirmState::Ok) {
    snprintf(line, sizeof line, "# TX CONFIRMED %s: mode=%s course=%u.%u", pilotKeyName(g_guard.lastKey()),
             p.is_auto ? "AUTO" : "STANDBY", p.course_x2 / 2, (p.course_x2 & 1) ? 5 : 0);
  } else if (cs == ConfirmState::Mismatch && isTackKey(g_guard.lastKey())) {
    const uint16_t s0 = g_guard.startCourseX2();
    snprintf(line, sizeof line,
             "# TX ALERT %s without the expected effect: mode=%s course=%u.%u (from %u.%u, expected %d to %d deg to %s). Check the pilot!",
             pilotKeyName(g_guard.lastKey()), p.is_auto ? "AUTO" : "STANDBY", p.course_x2 / 2, (p.course_x2 & 1) ? 5 : 0,
             s0 / 2, (s0 & 1) ? 5 : 0, KeyGuard::kTackMinDeg, KeyGuard::kTackMaxDeg,
             tackSign(g_guard.lastKey()) < 0 ? "port" : "starboard");
    ledPulse(2000);
  } else if (cs == ConfirmState::Mismatch) {
    const uint16_t e = g_guard.expectedCourseX2();
    snprintf(line, sizeof line,
             "# TX ALERT %s without the expected effect: mode=%s course=%u.%u (expected %s%u.%u). Check the pilot!",
             pilotKeyName(g_guard.lastKey()), p.is_auto ? "AUTO" : "STANDBY", p.course_x2 / 2,
             (p.course_x2 & 1) ? 5 : 0, keyCourseDelta(g_guard.lastKey()) ? "" : "mode change, ",
             e / 2, (e & 1) ? 5 : 0);
    ledPulse(2000);
  } else {
    snprintf(line, sizeof line, "# TX ALERT %s: no 84 received since sending. Check the pilot!",
             pilotKeyName(g_guard.lastKey()));
    ledPulse(2000);
  }
  out(line);
}

static void printTxState() {
  const PilotState& p = g_guard.pilot();
  const uint32_t now = millis();
  char line[180];
  snprintf(line, sizeof line, "# STATUS tx=%s armed=%s (%lus) X=%d | pilot: %s mode=%s course=%u.%u (84 %lums ago)",
           STK_TX_ENABLED ? "built" : "ABSENT", g_guard.alwaysArmed() ? "ALWAYS" : (g_guard.armed(now) ? "YES" : "no"),
           (unsigned long)(g_guard.armRemainingMs(now) / 1000), STK_TX_SENDER_X, p.valid ? "known" : "UNKNOWN",
           p.is_auto ? "AUTO" : "STANDBY", p.course_x2 / 2, (p.course_x2 & 1) ? 5 : 0,
           (unsigned long)(p.valid ? now - p.t_ms : 0));
  out(line);
}

// ---------------------------------------------------------------------------
// BLE PIN: the build-time default (local.ini) can be replaced at run time with "!PIN 482915",
// accepted over USB only and stored in flash (NVS). It survives reboots and firmware updates,
// so a prebuilt binary can be given its own PIN without recompiling.
// ---------------------------------------------------------------------------

static uint32_t g_ble_pin = STK_BLE_PASSKEY;
static bool g_ble_pin_stored = false;

static void loadBlePin() {
  Preferences p;
  if (!p.begin("stk", true)) return;  // namespace not created yet: keep the default
  const uint32_t v = p.getUInt("pin", 0);
  p.end();
  if (v >= 100000 && v <= 999999) {
    g_ble_pin = v;
    g_ble_pin_stored = true;
  }
}

static void handlePinCommand(const char* arg, bool from_usb) {
  if (!from_usb) {
    out("# !PIN is only accepted over USB");
    return;
  }
  char line[120];
  if (*arg == 0) {
    snprintf(line, sizeof line, "# BLE PIN = %06lu (%s)", (unsigned long)g_ble_pin,
             g_ble_pin_stored ? "stored with !PIN" : "build default");
    out(line);
    return;
  }
  const size_t n = strlen(arg);
  bool digits = n == 6;
  for (size_t i = 0; digits && i < n; ++i) digits = isdigit(static_cast<unsigned char>(arg[i]));
  const unsigned long v = digits ? strtoul(arg, nullptr, 10) : 0;
  if (!digits || v < 100000 || v == 123456) {
    out("# usage: !PIN 482915 (6 digits, not starting with 0, not 123456)");
    return;
  }
  Preferences p;
  p.begin("stk", false);
  p.putUInt("pin", static_cast<uint32_t>(v));
  p.end();
  g_ble_pin = static_cast<uint32_t>(v);
  g_ble_pin_stored = true;
#if STK_BLE
  bleSetPasskey(g_ble_pin);  // also forgets every paired phone
#endif
  out("# BLE PIN changed and saved. Paired phones were forgotten: remove the board from the phone's");
  out("# Bluetooth settings, then pair again with the new PIN.");
}

static void handleTxCommand(const char* cmd, bool from_usb) {
  if (!strncmp(cmd, "PIN", 3)) {
    handlePinCommand(cmd + 3, from_usb);
  } else if (g_guard.alwaysArmed() && (!strcmp(cmd, "ARM") || !strcmp(cmd, "DISARM"))) {
    out("# transmission permanently armed (STK_ARM_REQUIRED=0): !ARM / !DISARM have no effect");
  } else if (!strcmp(cmd, "ARM")) {
    g_guard.arm(millis());
    out("# TX ARMED for 10 min. Keep a hand on the helm; Standby: !STBY, the button, or the ST head.");
  } else if (!strcmp(cmd, "DISARM")) {
    g_guard.disarm();
    out("# TX disarmed (Standby still available)");
  } else if (!strcmp(cmd, "STBY") || !strcmp(cmd, "STANDBY")) {
    requestKey(PilotKey::Standby, "command");
  } else if (!strcmp(cmd, "AUTO")) {
    requestKey(PilotKey::Auto, "command");
  } else if (!strcmp(cmd, "+1")) {
    requestKey(PilotKey::Plus1, "command");
  } else if (!strcmp(cmd, "-1")) {
    requestKey(PilotKey::Minus1, "command");
  } else if (!strcmp(cmd, "TACKPORT")) {
    requestKey(PilotKey::TackPort, "command");
  } else if (!strcmp(cmd, "TACKSTBD")) {
    requestKey(PilotKey::TackStbd, "command");
  } else if (!strcmp(cmd, "+10")) {
    requestKey(PilotKey::Plus10, "command");
  } else if (!strcmp(cmd, "-10")) {
    requestKey(PilotKey::Minus10, "command");
  } else if (!strcmp(cmd, "STATUS")) {
    printTxState();
  } else {
    char line[80];
    snprintf(line, sizeof line, "# unknown command: !%s", cmd);
    out(line);
  }
}

// ---------------------------------------------------------------------------
// Diagnostics: dump of times between edges (command 'e')
// ---------------------------------------------------------------------------

static int g_dump_remaining = 0;
static uint32_t g_dump_prev_t = 0;
static char g_dump_line[200];
static size_t g_dump_pos = 0;

static void dumpEdge(const EdgeEvent& e) {
  if (g_dump_remaining <= 0) return;
  if (g_dump_pos == 0) g_dump_pos = snprintf(g_dump_line, sizeof g_dump_line, "E");
  // Time the line stayed at the PREVIOUS level (i.e. !e.level).
  const uint32_t d = e.t_us - g_dump_prev_t;
  g_dump_prev_t = e.t_us;
  g_dump_pos += snprintf(g_dump_line + g_dump_pos, sizeof g_dump_line - g_dump_pos, " %c%lu", e.level ? 'l' : 'h',
                         static_cast<unsigned long>(d > 999999 ? 999999 : d));
  if (--g_dump_remaining == 0 || g_dump_pos > sizeof g_dump_line - 12) {
    out(g_dump_line);
    g_dump_pos = 0;
  }
}

// ---------------------------------------------------------------------------
// Statistics and commands
// ---------------------------------------------------------------------------

static void printStats() {
  const DecoderStats& ds = g_app.decoder().stats();
  const ParserStats& ps = g_app.parser().stats();
  char line[240];
  snprintf(line, sizeof line,
           "S chars=%lu framing_err=%lu spurious_start=%lu redundant_edges=%lu noisy_bits=%lu "
           "overflows=%lu datagrams=%lu truncated=%lu orphans=%lu line=%u button_gpio=%d",
           (unsigned long)ds.chars, (unsigned long)ds.framing_errors, (unsigned long)ds.spurious_starts,
           (unsigned long)ds.redundant_edges, (unsigned long)ds.noisy_bits, (unsigned long)s_overflows,
           (unsigned long)ps.datagrams, (unsigned long)ps.truncated, (unsigned long)ps.orphan_bytes, lineLevel(), digitalRead(STK_BUTTON_PIN));
  out(line);
}

static void printHelp() {
  out(STK_ARM_REQUIRED ? "# SeaTalk 1 interface - read + transmit (DISARMED at boot, Standby always available)"
                       : "# SeaTalk 1 interface - read + transmit (permanently armed)");
  char line[140];
  snprintf(line, sizeof line, "# RX=GPIO%d inverted=%d TX=GPIO%d (X=%d) button=GPIO%d LED=GPIO%d ble=%d",
           STK_RX_PIN, STK_RX_INVERTED, STK_TX_PIN, STK_TX_SENDER_X, STK_BUTTON_PIN, STK_LED_PIN, STK_BLE);
  out(line);
  out("# r: raw bytes on/off  d: decoding on/off  p: 83/84/86/95/9A filter on/off");
  out("# s: statistics  e: dump the next 200 edges (h=high l=low, in us)  h: help");
  out("# transmit: !AUTO !STBY !+1 !-1 !+10 !-10 !TACKPORT !TACKSTBD !STATUS !ARM !DISARM (then Enter); button = Standby");
  out("# BLE PIN (USB only): !PIN shows it, !PIN 482915 sets it");
  out("# Lines: P status, R raw (* = 9th bit), D decoded (? = not validated), X truncated, S stats");
  out("# Alarms: \"# ALARM <tokens>\" on change, also the last field of the P line (- = none)");
}

// One input line per source (USB, BLE) so they never get mixed.
struct LineInput {
  char buf[16];
  int len = -1;  // -1: no "!" command in progress
  uint32_t start_ms = 0;
  bool usb = false;  // commands reserved to USB (!PIN)
};
static LineInput g_in_usb;
#if STK_BLE
// One input line per connected BLE device.
struct BleInput {
  bool used = false;
  uint16_t conn = 0;
  LineInput in;
};
static BleInput g_in_ble[kBleMaxClients];
static LineInput* bleInputFor(uint16_t conn) {
  for (auto& b : g_in_ble)
    if (b.used && b.conn == conn) return &b.in;
  for (auto& b : g_in_ble)
    if (!b.used) {
      b.used = true;
      b.conn = conn;
      b.in = LineInput();
      return &b.in;
    }
  return nullptr;
}
#endif

static void handleCommand(int ch);

// Single letter -> immediate command; "!" -> collect until Enter.
static void handleInput(LineInput& in, int ch) {
  if (in.len >= 0 && millis() - in.start_ms > 10000) in.len = -1;  // input abandoned
  if (in.len < 0) {
    if (ch == '!') {
      in.len = 0;
      in.start_ms = millis();
    } else if (ch != '\r' && ch != '\n' && ch != ' ') {
      handleCommand(ch);
    }
    return;
  }
  if (ch == '\r' || ch == '\n') {
    if (in.len > 0) {
      in.buf[in.len] = 0;
      handleTxCommand(in.buf, in.usb);
    }
    in.len = -1;
    return;
  }
  if (ch == ' ') return;
  if (in.len >= static_cast<int>(sizeof in.buf) - 1) {
    out("# command too long, ignored");
    in.len = -1;
    return;
  }
  in.buf[in.len++] = static_cast<char>(toupper(ch));
}

static void handleCommand(int ch) {
  char line[60];
  switch (ch) {
    case 'r':
      g_opt.raw = !g_opt.raw;
      snprintf(line, sizeof line, "# raw %s", g_opt.raw ? "ON" : "OFF");
      out(line);
      break;
    case 'd':
      g_opt.decoded = !g_opt.decoded;
      snprintf(line, sizeof line, "# decoding %s", g_opt.decoded ? "ON" : "OFF");
      out(line);
      break;
    case 'p':
      g_opt.pilot_only = !g_opt.pilot_only;
      snprintf(line, sizeof line, "# 83/84/86/95/9A filter %s", g_opt.pilot_only ? "ON" : "OFF");
      out(line);
      break;
    case 's':
      printStats();
      break;
    case 'e':
      g_dump_remaining = 200;
      g_dump_pos = 0;
      g_dump_prev_t = static_cast<uint32_t>(esp_timer_get_time());
      out("# dumping 200 edges...");
      break;
    case 'h':
    case '?':
      printHelp();
      break;
    default:
      break;
  }
}

// ---------------------------------------------------------------------------

void setup() {
  // Q2 off: output at 0 (the 10 k base->GND also holds it off during boot).
  digitalWrite(STK_TX_PIN, LOW);
  pinMode(STK_TX_PIN, OUTPUT);
  digitalWrite(STK_TX_PIN, LOW);
  g_guard.setAlwaysArmed(STK_ARM_REQUIRED == 0);
  pinMode(STK_BUTTON_PIN, INPUT_PULLUP);
  pinMode(STK_LED_PIN, OUTPUT);
  digitalWrite(STK_LED_PIN, LOW);
  // LED test at boot: 3 blinks.
  for (int i = 0; i < 3; ++i) {
    digitalWrite(STK_LED_PIN, HIGH);
    delay(200);
    digitalWrite(STK_LED_PIN, LOW);
    delay(200);
  }

  g_in_usb.usb = true;
  Serial.begin(115200);
#if STK_BLE
  loadBlePin();
  bleBegin(STK_BLE_NAME, g_ble_pin);
#endif
  delay(200);

  // No internal pull-up/pull-down: the NPN stage (R3) sets the level.
  pinMode(STK_RX_PIN, INPUT);
  // attachInterrupt is called from loopTask: on dual-core chips the interrupt runs on core 1
  // and the Bluetooth stack on core 0.
  attachInterrupt(digitalPinToInterrupt(STK_RX_PIN), onRxEdge, CHANGE);

  printHelp();
#if STK_BLE
  if (g_ble_pin == 123456) out("# WARNING: default BLE PIN 123456 in use. Set yours over USB: !PIN 482915");
#endif
  char line[80];
  snprintf(line, sizeof line, "# line level at boot = %u (expected 1 = idle)", lineLevel());
  out(line);
}

void loop() {
  static uint32_t last_overflows = 0;
  static uint32_t last_stats_ms = 0;

  // 1) read the time BEFORE draining the buffer (see SoftUartDecoder::poll)
  const uint32_t now = static_cast<uint32_t>(esp_timer_get_time());

  // 2) pass the edges to the decoder
  const uint32_t head = __atomic_load_n(&s_head, __ATOMIC_ACQUIRE);
  uint32_t tail = s_tail;
  while (tail != head) {
    const EdgeEvent e = s_edges[tail];
    tail = (tail + 1) & (kEdgeBufSize - 1);
    g_app.decoder().onEdge(e.t_us, e.level);
    g_last_edge_us = e.t_us;
    dumpEdge(e);
  }
  __atomic_store_n(&s_tail, tail, __ATOMIC_RELEASE);

  // After an overflow some edges are missing: resynchronise.
  if (s_overflows != last_overflows) {
    last_overflows = s_overflows;
    g_app.decoder().reset();
    g_app.parser().abort();
    out("# edge buffer OVERFLOW: resynchronising");
  }

  // 3) close a character that ended without an edge, flush an idle raw line
  g_app.decoder().poll(now);
  g_alarms.tick(millis());  // an 83 no longer repeated = fault gone
  reportAlarms();
  g_app.raw().flushIfIdle();
  if (static_cast<int32_t>(now - g_last_edge_us) > 1000000) g_last_edge_us = now - 1000000;  // avoids wraparound

  // 4) commands
  while (Serial.available()) handleInput(g_in_usb, Serial.read());
#if STK_BLE
  for (BleMsg m; bleReadMsg(m);) {
    LineInput* in = bleInputFor(m.conn);
    if (in == nullptr) continue;
    for (uint8_t i = 0; i < m.len; ++i) handleInput(*in, m.data[i]);
  }
  for (int h; (h = bleTakeDisconnect()) >= 0;) {
    for (auto& b : g_in_ble)
      if (b.used && b.conn == h) b.used = false;
    char line[80];
    // "Arming required" mode: a lost phone (out of range, app closed) disarms.
    if (!g_guard.alwaysArmed() && g_guard.armed(millis())) {
      g_guard.disarm();
      snprintf(line, sizeof line, "# BLE device %d disconnected: transmission DISARMED for safety", h);
    } else {
      snprintf(line, sizeof line, "# BLE device %d disconnected (%u left)", h, bleClientCount());
    }
    out(line);
  }
#endif

  // 5) button (30 ms debounce): sends Standby; the LED stays on while it is held.
  static bool btn_pressed = false;
  static uint32_t btn_change_ms = 0;
  const bool raw_pressed = digitalRead(STK_BUTTON_PIN) == LOW;
  if (raw_pressed != btn_pressed && millis() - btn_change_ms >= 30) {
    btn_pressed = raw_pressed;
    btn_change_ms = millis();
    out(btn_pressed ? "# button PRESSED -> Standby" : "# button released");
    if (btn_pressed) requestKey(PilotKey::Standby, "button");
  }

  // 6) transmission and confirmation
  processTx();
  processConfirm();
  digitalWrite(STK_LED_PIN, (btn_pressed || static_cast<int32_t>(g_led_until_ms - millis()) > 0) ? HIGH : LOW);

  if (millis() - last_stats_ms >= 60000) {
    last_stats_ms = millis();
    printStats();
  }

  delay(1);
}
