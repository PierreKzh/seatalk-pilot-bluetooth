#pragma once
// Pilot alarm tracking, from two sources:
//   - the 83 fault datagram (repeated about once per second while the fault lasts);
//   - the alarm bits of the 84: M (byte 5) and SS (byte 7).
//
// Meaning of the bits per Knauf (NOT VALIDATED unless stated):
//   83 code 08          DRIVE_STOPPED   VALIDATED: the head showed "DRIVE STOPPED"
//   83 code 01          AUTO_REL_ERROR?
//   M  & 0x04           OFF_COURSE?
//   M  & 0x08           WIND_SHIFT?
//   SS & 0x08           NO_DATA         VALIDATED: Track pressed without navigation data
//   SS & 0x10           LARGE_XTE?
//   SS & 0x80           AUTO_REL?       seen set together with DRIVE_STOPPED
//   SS & 0x01, 0x02     display flags, not alarms: ignored
//   83 code 80          CALIBRATION_REQUIRED  seen with the head text "CALIBRN REQUIRD" (X5)
//   9A text             TXT_<WORD>      the words the head is showing (e.g. TXT_STARTUP), kept
//                                       kTextTimeoutMs after the last repeat
// Any other set bit is reported raw ("M_20?", "SS_40?", "FAULT_05?") so that it can be
// identified from a capture instead of being silently dropped.
//
// A source that stops arriving for kTimeoutMs no longer counts: an 83 that is no longer
// repeated means the fault is gone; a missing 84 means there is no pilot data at all.

#include <stddef.h>
#include <stdint.h>

namespace seatalk {

class AlarmTracker {
 public:
  static constexpr uint32_t kTimeoutMs = 3000;
  static constexpr uint32_t kTextTimeoutMs = 5000;  // a 9A text may be sent only once or twice
  static constexpr int kMaxTexts = 2;               // e.g. "CALIBRN" / "REQUIRD" alternating

  void on84(uint8_t m_byte, uint8_t ss, uint32_t now_ms);
  void on83(uint8_t code, uint32_t now_ms);
  void onText(const char* word, uint32_t now_ms);  // one 9A text, already decoded and trimmed
  void tick(uint32_t now_ms);  // applies the timeouts

  bool active() const { return key_ != 0; }
  // Comma separated tokens, e.g. "DRIVE_STOPPED,AUTO_REL?", or "-" when there is no alarm.
  // Never contains spaces (it is a field of the P line). Returns the length.
  size_t format(char* out, size_t n) const;
  // True once after the set of active alarms changed.
  bool takeChanged();

  uint8_t fault() const { return fault_on_ ? fault_ : 0; }
  uint8_t mBits() const { return p84_on_ ? m_ : 0; }
  uint8_t ssBits() const { return p84_on_ ? static_cast<uint8_t>(ss_ & ~kSsNotAlarm) : 0; }

 private:
  static constexpr uint8_t kSsNotAlarm = 0x03;
  void update();

  uint8_t fault_ = 0;
  bool fault_on_ = false;
  uint32_t fault_ms_ = 0;
  uint8_t m_ = 0;
  uint8_t ss_ = 0;
  bool p84_on_ = false;
  uint32_t p84_ms_ = 0;
  struct Text {
    char w[12];
    uint32_t ms;
    bool on;
  } texts_[kMaxTexts] = {};
  uint32_t key_ = 0;
  bool changed_ = false;
};

}  // namespace seatalk
