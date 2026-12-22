#pragma once
// Software 11-bit UART decoder (start + 8 data bits LSB first + 9th "command" bit + stop)
// working from timestamped edges.
//
// The code is platform independent: on the ESP32 a GPIO interrupt records (time, level)
// at each edge and the main loop feeds those edges to the decoder. On the PC, the unit
// tests feed it synthetic edges.
//
// How it works: the falling edge of the start bit sets t0. For each bit i from 0 to 9 we
// measure how long the line stays high in the central half of the bit, [i+1/4, i+3/4]·T.
// The bit is 1 if the line is high for more than half of that window. Consequences:
//  - interrupt jitter (a few µs on the ESP32) does not matter; a timing offset of up to
//    ±T/4 (±52 µs) has no effect;
//  - a glitch shorter than ~T/4 is ignored, even in the middle of a bit;
//  - the stop bit is good if the line is high at 10.5 T or mostly high over
//    [10.25, 10.5] T. The character is closed at 10.5 T, either by the falling edge of
//    the next character or by poll();
//  - the sender may be off the nominal rate by ±3 % (checked by the tests).

#include <stdint.h>

namespace seatalk {

struct RxChar {
  uint32_t t_us;  // time of the start bit's falling edge
  uint8_t data;   // 8 data bits
  bool cmd;       // 9th bit (1 = first byte of a datagram)
};

class CharSink {
 public:
  virtual ~CharSink() = default;
  virtual void onChar(const RxChar& c) = 0;
  // Stop bit read as 0 (line stayed low): character lost.
  virtual void onFramingError(uint32_t t_us) = 0;
};

struct DecoderStats {
  uint32_t chars = 0;
  uint32_t framing_errors = 0;
  uint32_t spurious_starts = 0;   // low pulse < T/2 while idle (glitch)
  uint32_t redundant_edges = 0;   // edge that does not change the level (bounce or missed edge)
  uint32_t noisy_bits = 0;        // bits decided with less than 3/4 of the window at one level
};

class SoftUartDecoder {
 public:
  explicit SoftUartDecoder(CharSink& sink, uint32_t baud = 4800);

  // level: LOGICAL level after the edge (1 = idle / bus at +12 V).
  // Edges must arrive in chronological order.
  void onEdge(uint32_t t_us, uint8_t level);

  // Call regularly: closes a character that ends without an edge (e.g. last bits at 1,
  // then the bus idles). Before this call, every edge earlier than now_us must have been
  // passed in; later edges may already have been passed too (signed comparisons, handles
  // micros() wraparound).
  void poll(uint32_t now_us);

  void reset();
  const DecoderStats& stats() const { return stats_; }

 private:
  enum class State : uint8_t { Idle, InChar, WaitHigh };

  static constexpr uint8_t kFrameBits = 11;  // start + 8 data + command + stop

  bool pastStopMiddle(uint32_t dt_us) const;
  bool beforeHalfBit(uint32_t dt_us) const;
  void startChar(uint32_t t_us);
  void accumulate(uint32_t to_us);  // the line is at level_ between seg_start_ and to_us
  void finish();

  CharSink& sink_;
  uint32_t baud_;
  State state_ = State::Idle;
  uint32_t t0_ = 0;
  uint32_t seg_start_ = 0;  // time (relative to t0) of the last edge
  uint8_t level_ = 1;       // current line level
  uint16_t stop_middle_us_;
  uint16_t win_start_[kFrameBits];
  uint16_t win_end_[kFrameBits];
  uint16_t high_us_[kFrameBits];
  DecoderStats stats_;
};

}  // namespace seatalk
