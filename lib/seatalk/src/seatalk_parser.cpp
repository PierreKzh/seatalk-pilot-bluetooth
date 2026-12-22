#include "seatalk_parser.h"

namespace seatalk {

void DatagramParser::push(uint8_t byte, bool cmd, uint32_t t_us) {
  if (cmd) {
    abort();  // a datagram still open is truncated
    cur_.t_us = t_us;
    cur_.b[0] = byte;
    cur_.len = 1;
    expected_ = 0;
    return;
  }
  if (cur_.len == 0) {
    stats_.orphan_bytes++;
    return;
  }
  cur_.b[cur_.len++] = byte;
  if (cur_.len == 2) expected_ = static_cast<uint8_t>(3u + (byte & 0x0Fu));  // <= 18 == kMaxLen
  if (cur_.len == expected_) {
    stats_.datagrams++;
    sink_.onDatagram(cur_);
    cur_.len = 0;
    expected_ = 0;
  }
}

void DatagramParser::abort() {
  if (cur_.len == 0) return;
  stats_.truncated++;
  sink_.onTruncated(cur_, expected_);
  cur_.len = 0;
  expected_ = 0;
}

}  // namespace seatalk
