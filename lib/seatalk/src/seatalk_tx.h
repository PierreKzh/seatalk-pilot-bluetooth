#pragma once
// Autopilot key transmission: the hardware-independent part, unit tested on the PC.
//
// This module touches no pin. It provides:
//  - building the 86 X1 YY yy datagram;
//  - the bus levels of the 11 bits of a character;
//  - KeyGuard: the safety rules that allow or refuse a key, and the confirmation through
//    the locked course read in the following 84.
//
// Rules:
//  - Standby is ALWAYS allowed (no arming, no recent 84, no delay required);
//  - other keys require: arming (permanent if setAlwaysArmed), an 84 received less than 2 s ago;
//  - Auto only from STANDBY; ±1 / ±10 only in AUTO;
//  - one key at a time: at least 1 s between two keys, and the previous one must be
//    confirmed (or have failed) before the next;
//  - at most 30° of course change per command, EXCEPT the two Auto Tack keys (AUTO only): the
//    pilot turns by ITS OWN tack angle (seen: 70° on a SmartPilot/ST2000, 90° on an X10), so the
//    confirmation accepts any change from kTackMinDeg to kTackMaxDeg in the right direction;
//  - after sending, the next 84 must show the expected effect (course moved by exactly ±N,
//    or mode change), otherwise an alert is raised.
//  - Standby only: an 84 still showing AUTO at least kStandbyEvidenceMs after sending ends the
//    confirmation at once (Mismatch), so that the firmware can resend Standby without waiting
//    for the full timeout. Seen 2026-12-22: one Standby, echoed correctly on the bus, was
//    ignored by the pilot (no reply 84); the next one worked. Resending Standby is harmless.

#include <stdint.h>

namespace seatalk {

enum class PilotKey : uint8_t {
  Auto = 0x01,
  Standby = 0x02,
  Minus1 = 0x05,
  Minus10 = 0x06,
  Plus1 = 0x07,
  Plus10 = 0x08,
  // Auto Tack, as sent by the head when -1/-10 (port) or +1/+10 (starboard) are pressed
  // together. Captured 2026-12-22: 86 41 21 DE -> course -70°, 86 41 22 DD -> +70°.
  TackPort = 0x21,
  TackStbd = 0x22,
};

bool isTackKey(PilotKey k);
int tackSign(PilotKey k);  // -1 port, +1 starboard, 0 for other keys

// Expected course change in degrees (0 for Auto / Standby / Auto Tack).
int keyCourseDelta(PilotKey k);
const char* pilotKeyName(PilotKey k);

// out[0..3] = 86 X1 YY yy (the first byte carries the 9th bit).
void buildKey86(uint8_t sender_x, PilotKey k, uint8_t out[4]);

// Bus levels of the 11 bits of a character: bit i of the result = level during bit i
// (0 = start at 0, 1..8 = data LSB first, 9 = command, 10 = stop at 1).
uint16_t frameLevels(uint8_t data, bool cmd);

// Pilot state taken from the last 84 (95s are not used for transmission).
struct PilotState {
  bool valid = false;
  uint32_t t_ms = 0;        // when the 84 was received
  bool is_auto = false;
  uint16_t course_x2 = 0;   // locked course in half degrees, 0..719
};

enum class Verdict : uint8_t {
  Ok,
  NotArmed,
  NoRecent84,
  NotAuto,        // ±1/±10 outside AUTO
  AlreadyAuto,    // Auto while the pilot is already in AUTO
  TooSoon,        // less than 1 s since the previous key
  Unconfirmed,    // the previous key is still waiting for its confirmation
  OverLimit,      // change > limit
};
const char* verdictText(Verdict v);

enum class ConfirmState : uint8_t { Idle, Pending, Ok, Mismatch, Timeout };

class KeyGuard {
 public:
  static constexpr uint32_t kMax84AgeMs = 2000;
  static constexpr uint32_t kMinGapMs = 1000;
  static constexpr uint32_t kConfirmTimeoutMs = 2500;
  // The pilot answers a key with an 84 within ~60 ms; an 84 still in AUTO this long after a
  // Standby means the key was not taken (an earlier 84 may have been in flight).
  static constexpr uint32_t kStandbyEvidenceMs = 300;
  static constexpr uint8_t kStandbyResends = 3;  // used by the firmware (src/main.cpp)
  static constexpr int kMaxDeltaDeg = 30;   // ±1 / ±10
  static constexpr int kTackMinDeg = 40;    // Auto Tack: accepted course change, in the
  static constexpr int kTackMaxDeg = 130;   // direction of the tack
  static constexpr uint32_t kArmDurationMs = 10UL * 60UL * 1000UL;

  // Permanently armed (like a real ST head): arm/disarm have no effect.
  void setAlwaysArmed(bool v) { always_armed_ = v; }
  bool alwaysArmed() const { return always_armed_; }
  void arm(uint32_t now_ms);
  void disarm() { armed_ = false; }
  bool armed(uint32_t now_ms) const;
  uint32_t armRemainingMs(uint32_t now_ms) const;

  // The pilot just sent an 84.
  void onPilot(const PilotState& s);
  const PilotState& pilot() const { return pilot_; }

  Verdict check(PilotKey k, uint32_t now_ms) const;

  // The key went out on the bus (echo correct): wait for its confirmation.
  void onSent(PilotKey k, uint32_t now_ms);

  // Call regularly. Returns Ok / Mismatch / Timeout ONCE when the confirmation
  // completes, Pending while waiting, Idle otherwise.
  ConfirmState poll(uint32_t now_ms);

  // Values for the messages.
  PilotKey lastKey() const { return last_key_; }
  uint16_t expectedCourseX2() const { return expect_course_x2_; }
  uint16_t startCourseX2() const { return start_course_x2_; }  // course when the key was sent

 private:
  bool recent84(uint32_t now_ms) const;
  bool matches(const PilotState& s) const;

  bool always_armed_ = false;
  bool armed_ = false;
  uint32_t armed_at_ms_ = 0;
  PilotState pilot_;

  bool sent_any_ = false;
  uint32_t last_sent_ms_ = 0;
  PilotKey last_key_ = PilotKey::Standby;

  bool pending_ = false;
  uint16_t expect_course_x2_ = 0;
  uint16_t start_course_x2_ = 0;
  bool seen_after_send_ = false;   // an 84 arrived after sending
  bool matched_ = false;
  bool standby_failed_ = false;    // Standby: an 84 still in AUTO after kStandbyEvidenceMs
};

}  // namespace seatalk
