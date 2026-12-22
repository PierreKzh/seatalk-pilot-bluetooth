#include "seatalk_tx.h"

namespace seatalk {

static_assert(KeyGuard::kMaxDeltaDeg >= 10, "the ±10 keys must stay under the limit");

static_assert(KeyGuard::kTackMinDeg > KeyGuard::kMaxDeltaDeg && KeyGuard::kTackMaxDeg < 180,
              "tack range: above the ±10 keys, below a U-turn");

bool isTackKey(PilotKey k) { return k == PilotKey::TackPort || k == PilotKey::TackStbd; }

int tackSign(PilotKey k) {
  if (k == PilotKey::TackPort) return -1;
  if (k == PilotKey::TackStbd) return 1;
  return 0;
}

int keyCourseDelta(PilotKey k) {
  switch (k) {
    case PilotKey::Plus1: return 1;
    case PilotKey::Minus1: return -1;
    case PilotKey::Plus10: return 10;
    case PilotKey::Minus10: return -10;
    default: return 0;
  }
}

const char* pilotKeyName(PilotKey k) {
  switch (k) {
    case PilotKey::Auto: return "AUTO";
    case PilotKey::Standby: return "STANDBY";
    case PilotKey::Minus1: return "-1";
    case PilotKey::Minus10: return "-10";
    case PilotKey::Plus1: return "+1";
    case PilotKey::Plus10: return "+10";
    case PilotKey::TackPort: return "TACK PORT";
    case PilotKey::TackStbd: return "TACK STBD";
  }
  return "?";
}

void buildKey86(uint8_t sender_x, PilotKey k, uint8_t out[4]) {
  const uint8_t code = static_cast<uint8_t>(k);
  out[0] = 0x86;
  out[1] = static_cast<uint8_t>(((sender_x & 0x0F) << 4) | 0x01);
  out[2] = code;
  out[3] = static_cast<uint8_t>(0xFF - code);
}

uint16_t frameLevels(uint8_t data, bool cmd) {
  return static_cast<uint16_t>((static_cast<uint16_t>(data) << 1) | (cmd ? (1u << 9) : 0u) | (1u << 10));
}

const char* verdictText(Verdict v) {
  switch (v) {
    case Verdict::Ok: return "ok";
    case Verdict::NotArmed: return "transmission not armed (send !ARM)";
    case Verdict::NoRecent84: return "no 84 received for 2 s: pilot state unknown";
    case Verdict::NotAuto: return "pilot not in AUTO";
    case Verdict::AlreadyAuto: return "pilot already in AUTO";
    case Verdict::TooSoon: return "less than 1 s since the previous key";
    case Verdict::Unconfirmed: return "previous key not confirmed yet";
    case Verdict::OverLimit: return "change above the limit";
  }
  return "?";
}

void KeyGuard::arm(uint32_t now_ms) {
  armed_ = true;
  armed_at_ms_ = now_ms;
}

bool KeyGuard::armed(uint32_t now_ms) const {
  return always_armed_ || (armed_ && now_ms - armed_at_ms_ < kArmDurationMs);
}

uint32_t KeyGuard::armRemainingMs(uint32_t now_ms) const {
  if (always_armed_ || !armed(now_ms)) return 0;
  return kArmDurationMs - (now_ms - armed_at_ms_);
}

bool KeyGuard::recent84(uint32_t now_ms) const { return pilot_.valid && now_ms - pilot_.t_ms < kMax84AgeMs; }

Verdict KeyGuard::check(PilotKey k, uint32_t now_ms) const {
  if (k == PilotKey::Standby) return Verdict::Ok;  // always available
  if (!armed(now_ms)) return Verdict::NotArmed;
  if (!recent84(now_ms)) return Verdict::NoRecent84;
  if (pending_) return Verdict::Unconfirmed;
  if (sent_any_ && now_ms - last_sent_ms_ < kMinGapMs) return Verdict::TooSoon;
  if (k == PilotKey::Auto) return pilot_.is_auto ? Verdict::AlreadyAuto : Verdict::Ok;
  if (!pilot_.is_auto) return Verdict::NotAuto;
  const int d = keyCourseDelta(k);
  if (d > kMaxDeltaDeg || d < -kMaxDeltaDeg) return Verdict::OverLimit;
  return Verdict::Ok;
}

bool KeyGuard::matches(const PilotState& s) const {
  switch (last_key_) {
    case PilotKey::Standby: return !s.is_auto;
    case PilotKey::Auto: return s.is_auto;
    default:
      if (isTackKey(last_key_)) {
        if (!s.is_auto) return false;
        // signed change in half degrees, in (-360, 360]
        int diff = (static_cast<int>(s.course_x2) - static_cast<int>(start_course_x2_) + 720) % 720;
        if (diff > 360) diff -= 720;
        diff *= tackSign(last_key_);
        return diff >= kTackMinDeg * 2 && diff <= kTackMaxDeg * 2;
      }
      return s.is_auto && s.course_x2 == expect_course_x2_;
  }
}

void KeyGuard::onSent(PilotKey k, uint32_t now_ms) {
  sent_any_ = true;
  last_sent_ms_ = now_ms;
  last_key_ = k;
  pending_ = true;
  seen_after_send_ = false;
  matched_ = false;
  standby_failed_ = false;
  start_course_x2_ = pilot_.course_x2;
  const int d2 = keyCourseDelta(k) * 2;
  expect_course_x2_ = static_cast<uint16_t>(((static_cast<int>(pilot_.course_x2) + d2) % 720 + 720) % 720);
}

void KeyGuard::onPilot(const PilotState& s) {
  pilot_ = s;
  if (!pending_) return;
  if (static_cast<int32_t>(s.t_ms - last_sent_ms_) < 0) return;  // older than the send
  seen_after_send_ = true;
  if (matches(s)) {
    matched_ = true;
  } else if (last_key_ == PilotKey::Standby && s.t_ms - last_sent_ms_ >= kStandbyEvidenceMs) {
    standby_failed_ = true;
  }
}

ConfirmState KeyGuard::poll(uint32_t now_ms) {
  if (!pending_) return ConfirmState::Idle;
  if (matched_) {
    pending_ = false;
    return ConfirmState::Ok;
  }
  if (standby_failed_) {
    pending_ = false;
    return ConfirmState::Mismatch;
  }
  if (now_ms - last_sent_ms_ < kConfirmTimeoutMs) return ConfirmState::Pending;
  pending_ = false;
  return seen_after_send_ ? ConfirmState::Mismatch : ConfirmState::Timeout;
}

}  // namespace seatalk
