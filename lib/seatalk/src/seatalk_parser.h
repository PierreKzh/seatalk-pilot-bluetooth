#pragma once
// Splits the stream of 9-bit characters into SeaTalk 1 datagrams.
//  - a byte with the 9th bit set always opens a new datagram;
//  - the 2nd byte (attribute) gives the length: 3 + (attribute & 0x0F);
//  - an interrupted datagram (unexpected command byte or framing error) is reported as
//    truncated; data bytes seen outside a datagram are counted as orphans and ignored.

#include <stdint.h>

namespace seatalk {

struct Datagram {
  static constexpr uint8_t kMaxLen = 18;  // 3 + 0x0F
  uint32_t t_us = 0;                      // time of the 1st byte
  uint8_t len = 0;
  uint8_t b[kMaxLen] = {};
};

class DatagramSink {
 public:
  virtual ~DatagramSink() = default;
  virtual void onDatagram(const Datagram& d) = 0;
  // expected = expected length, 0 if the attribute byte has not been received yet.
  virtual void onTruncated(const Datagram& partial, uint8_t expected) = 0;
};

struct ParserStats {
  uint32_t datagrams = 0;
  uint32_t truncated = 0;
  uint32_t orphan_bytes = 0;
};

class DatagramParser {
 public:
  explicit DatagramParser(DatagramSink& sink) : sink_(sink) {}

  void push(uint8_t byte, bool cmd, uint32_t t_us);
  // Drops the datagram in progress (call on framing error / buffer overflow).
  void abort();

  const ParserStats& stats() const { return stats_; }

 private:
  DatagramSink& sink_;
  Datagram cur_;
  uint8_t expected_ = 0;
  ParserStats stats_;
};

}  // namespace seatalk
