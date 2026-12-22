#include "soft_uart_decoder.h"

namespace seatalk {

namespace {
constexpr uint8_t kStopBit = 10;
constexpr uint8_t kCmdBit = 9;
}  // namespace

SoftUartDecoder::SoftUartDecoder(CharSink& sink, uint32_t baud) : sink_(sink), baud_(baud) {
  // Integration window of bit i (start, 8 data, command): [i + 1/4, i + 3/4] bit, in µs from t0.
  // Stop bit: truncated window [10.25, 10.5] T, because the character is closed at 10.5 T.
  // That window is too narrow for a sender running 3 % slow (line back high around 10.3-10.4 T),
  // so the stop bit is accepted if the line is high at 10.5 T OR mostly high in its window.
  for (uint8_t i = 0; i < kFrameBits; ++i) {
    win_start_[i] = static_cast<uint16_t>((4ull * i + 1) * 1000000ull / (4ull * baud_));
    win_end_[i] = static_cast<uint16_t>((4ull * i + 3) * 1000000ull / (4ull * baud_));
  }
  stop_middle_us_ = static_cast<uint16_t>(21ull * 1000000ull / (2ull * baud_));
  win_end_[kStopBit] = stop_middle_us_;
  reset();
}

bool SoftUartDecoder::pastStopMiddle(uint32_t dt_us) const {
  // dt >= 10.5 bits  <=>  dt * baud * 2 >= 21 * 1e6
  return static_cast<uint64_t>(dt_us) * baud_ * 2u >= 21ull * 1000000u;
}

bool SoftUartDecoder::beforeHalfBit(uint32_t dt_us) const {
  return static_cast<uint64_t>(dt_us) * baud_ * 2u < 1000000u;
}

void SoftUartDecoder::startChar(uint32_t t_us) {
  state_ = State::InChar;
  t0_ = t_us;
  seg_start_ = 0;
  level_ = 0;
  for (auto& h : high_us_) h = 0;
}

void SoftUartDecoder::accumulate(uint32_t to_us) {
  if (level_) {
    for (uint8_t i = 0; i < kFrameBits; ++i) {
      const uint32_t a = seg_start_ > win_start_[i] ? seg_start_ : win_start_[i];
      const uint32_t b = to_us < win_end_[i] ? to_us : win_end_[i];
      if (b > a) high_us_[i] = static_cast<uint16_t>(high_us_[i] + (b - a));
    }
  }
  seg_start_ = to_us;
}

void SoftUartDecoder::finish() {
  accumulate(stop_middle_us_);  // no edge since seg_start_: the line stayed at level_
  uint16_t bits = 0;
  for (uint8_t i = 0; i < kStopBit; ++i) {
    const uint32_t w = static_cast<uint32_t>(win_end_[i] - win_start_[i]);
    const uint32_t h = high_us_[i];
    if (2 * h > w) bits |= static_cast<uint16_t>(1u << i);
    // "Noisy" bit: less than 3/4 of the window at the chosen level.
    const uint32_t majority = (2 * h > w) ? h : w - h;
    if (4 * majority < 3 * w) stats_.noisy_bits++;
  }
  const uint32_t stop_w = static_cast<uint32_t>(win_end_[kStopBit] - win_start_[kStopBit]);
  const bool start_ok = (bits & 1u) == 0;
  const bool stop_ok = level_ || 2u * high_us_[kStopBit] > stop_w;
  if (!start_ok || !stop_ok) {
    stats_.framing_errors++;
    // Line low: wait for it to return to idle before looking for a new start bit.
    state_ = level_ ? State::Idle : State::WaitHigh;
    sink_.onFramingError(t0_);
    return;
  }
  RxChar c;
  c.t_us = t0_;
  c.data = static_cast<uint8_t>((bits >> 1) & 0xFFu);
  c.cmd = ((bits >> kCmdBit) & 1u) != 0;
  // The next start bit is only searched for on the next falling edge: if the line is low
  // here (glitch at 10.5 T), the following rising edge is simply ignored.
  stats_.chars++;
  state_ = State::Idle;
  sink_.onChar(c);
}

void SoftUartDecoder::onEdge(uint32_t t_us, uint8_t level) {
  level = level ? 1 : 0;

  if (state_ == State::InChar) {
    const uint32_t dt = t_us - t0_;
    if (pastStopMiddle(dt)) {
      finish();  // -> Idle (line high) or WaitHigh (line low); this edge is handled below
    } else {
      if (level == level_) {
        stats_.redundant_edges++;
        return;
      }
      if (level == 1 && beforeHalfBit(dt)) {
        // Back high less than T/2 after the falling edge: a glitch, not a start bit.
        stats_.spurious_starts++;
        state_ = State::Idle;
        level_ = 1;
        return;
      }
      accumulate(dt);
      level_ = level;
      return;
    }
  }

  if (state_ == State::WaitHigh) {
    if (level) {
      state_ = State::Idle;
      level_ = 1;
    }
    return;
  }

  // Idle
  if (level == 0) {
    startChar(t_us);
  } else {
    stats_.redundant_edges++;
  }
}

void SoftUartDecoder::poll(uint32_t now_us) {
  if (state_ != State::InChar) return;
  const int32_t dt = static_cast<int32_t>(now_us - t0_);
  if (dt < 0) return;  // the character started after now_us (edge already passed in)
  if (pastStopMiddle(static_cast<uint32_t>(dt))) finish();
}

void SoftUartDecoder::reset() {
  state_ = State::Idle;
  level_ = 1;
  seg_start_ = 0;
  for (auto& h : high_us_) h = 0;
}

}  // namespace seatalk
