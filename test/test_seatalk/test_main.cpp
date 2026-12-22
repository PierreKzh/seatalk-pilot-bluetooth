// Unit tests on the PC: pio test -e native
// The first 84/86 frames below are SYNTHETIC, built from the Knauf reference.
// The "test_real_*" tests use frames captured on a real bus (course computer + ST6002 head).

#include <unity.h>

#include <stdint.h>
#include <string.h>

#include <algorithm>
#include <cstdlib>
#include <vector>

#include "seatalk_alarms.h"
#include "seatalk_decode.h"
#include "seatalk_parser.h"
#include "soft_uart_decoder.h"
#include "seatalk_tx.h"

using namespace seatalk;

// ---------------------------------------------------------------------------
// Helpers: edge generation and result collection
// ---------------------------------------------------------------------------

struct Edge {
  uint32_t t;
  uint8_t level;
};

struct Word9 {
  uint8_t data;
  bool cmd;
};

// Converts a sequence of 9-bit characters into timestamped edges.
// gap_bits: idle time between two characters (0 = back to back).
static std::vector<Edge> synth(const std::vector<Word9>& words, double baud, uint32_t t_start,
                               double gap_bits = 0.0, int jitter_us = 0, unsigned seed = 1) {
  std::vector<Edge> edges;
  const double T = 1e6 / baud;
  double t = t_start;
  uint8_t level = 1;
  srand(seed);
  for (const auto& w : words) {
    // bits: start(0), d0..d7, cmd, stop(1)
    uint16_t bits = static_cast<uint16_t>((w.data << 1) | (w.cmd ? (1u << 9) : 0) | (1u << 10));
    for (int i = 0; i < 11; ++i) {
      const uint8_t b = (bits >> i) & 1;
      if (b != level) {
        int j = jitter_us ? (rand() % (2 * jitter_us + 1)) - jitter_us : 0;
        uint32_t te = static_cast<uint32_t>(static_cast<int64_t>(t + i * T) + j);
        if (!edges.empty() && static_cast<int32_t>(te - edges.back().t) <= 0) te = edges.back().t + 1;
        edges.push_back({te, b});
        level = b;
      }
    }
    t += (11.0 + gap_bits) * T;
  }
  return edges;
}

struct Collector : CharSink {
  std::vector<RxChar> chars;
  int framing = 0;
  void onChar(const RxChar& c) override { chars.push_back(c); }
  void onFramingError(uint32_t) override { framing++; }
};

// Mimics the ESP32 loop: every 1 ms, read "now", pass the edges that already arrived
// (including a few LATER than now, as in the real loop), then poll(now).
static void run(SoftUartDecoder& dec, const std::vector<Edge>& edges, uint32_t t_start, uint32_t duration_us) {
  size_t i = 0;
  for (uint32_t elapsed = 0; elapsed <= duration_us; elapsed += 1000) {
    const uint32_t now = t_start + elapsed;
    while (i < edges.size() && static_cast<int32_t>(edges[i].t - (now + 300)) <= 0) {
      dec.onEdge(edges[i].t, edges[i].level);
      ++i;
    }
    dec.poll(now);
  }
}

static std::vector<Word9> allWords() {
  std::vector<Word9> w;
  for (int v = 0; v < 512; ++v) w.push_back({static_cast<uint8_t>(v & 0xFF), (v & 0x100) != 0});
  return w;
}

static void checkWords(const std::vector<Word9>& expect, const Collector& c) {
  TEST_ASSERT_EQUAL_UINT32(expect.size(), c.chars.size());
  for (size_t i = 0; i < expect.size(); ++i) {
    TEST_ASSERT_EQUAL_HEX8(expect[i].data, c.chars[i].data);
    TEST_ASSERT_EQUAL(expect[i].cmd, c.chars[i].cmd);
  }
  TEST_ASSERT_EQUAL_INT(0, c.framing);
}

static uint32_t durationFor(size_t nwords, double gap_bits = 0.0) {
  return static_cast<uint32_t>((nwords * (11.0 + gap_bits) + 30) * 1e6 / 4800);
}

// ---------------------------------------------------------------------------
// Bit decoder
// ---------------------------------------------------------------------------

void test_uart_single_command_byte() {
  Collector c;
  SoftUartDecoder dec(c);
  std::vector<Word9> w = {{0x84, true}};
  run(dec, synth(w, 4800, 1000, 5), 0, 20000);
  checkWords(w, c);
}

void test_uart_all_512_values_back_to_back() {
  Collector c;
  SoftUartDecoder dec(c);
  auto w = allWords();
  run(dec, synth(w, 4800, 1000, 0.0), 0, durationFor(w.size()));
  checkWords(w, c);
}

void test_uart_all_values_with_jitter_40us() {
  Collector c;
  SoftUartDecoder dec(c);
  auto w = allWords();
  run(dec, synth(w, 4800, 1000, 0.3, 40, 7), 0, durationFor(w.size(), 0.3));
  checkWords(w, c);
}

void test_uart_baud_tolerance_plus_minus_3pct() {
  for (double baud : {4800 * 1.03, 4800 * 0.97}) {
    Collector c;
    SoftUartDecoder dec(c);
    auto w = allWords();
    run(dec, synth(w, baud, 1000, 0.0, 10, 3), 0, durationFor(w.size()) + 100000);
    checkWords(w, c);
  }
}

void test_uart_survives_micros_wraparound() {
  Collector c;
  SoftUartDecoder dec(c);
  auto w = allWords();
  const uint32_t start = 0xFFFFFFFFu - 50000u;
  run(dec, synth(w, 4800, start + 1000, 0.0), start, durationFor(w.size()));
  checkWords(w, c);
}

void test_uart_glitch_inside_bit_is_ignored() {
  Collector c;
  SoftUartDecoder dec(c);
  std::vector<Word9> w = {{0x00, false}};  // line low from bit 0 to bit 9
  auto e = synth(w, 4800, 1000);
  // 5 µs high pulse in the middle of bit 4.
  std::vector<Edge> g;
  g.push_back(e[0]);
  const uint32_t mid = 1000 + static_cast<uint32_t>(4.5 * 1e6 / 4800);
  g.push_back({mid, 1});
  g.push_back({mid + 5, 0});
  for (size_t i = 1; i < e.size(); ++i) g.push_back(e[i]);
  run(dec, g, 0, 10000);
  checkWords(w, c);
}

// 40 µs glitch in the middle of each bit (1..10), positive on 0x000 and negative on 0x1FF.
void test_uart_40us_glitch_at_every_bit_middle() {
  const double T = 1e6 / 4800;
  for (int pos = 1; pos <= 10; ++pos) {
    for (int ones = 0; ones <= 1; ++ones) {
      if (pos == 10 && !ones) continue;  // the stop bit is always 1
      Word9 w = {static_cast<uint8_t>(ones ? 0xFF : 0x00), ones == 1};
      auto e = synth({w}, 4800, 1000);
      const uint32_t mid = 1000 + static_cast<uint32_t>((pos + 0.5) * T) - 20;
      const uint8_t base = (pos == 10 || ones) ? 1 : 0;  // line level at bit pos
      e.push_back({mid, static_cast<uint8_t>(!base)});
      e.push_back({mid + 40, base});
      std::sort(e.begin(), e.end(), [](const Edge& a, const Edge& b) { return a.t < b.t; });
      Collector c;
      SoftUartDecoder dec(c);
      run(dec, e, 0, 10000);
      checkWords({w}, c);
      // 40 µs out of a 104 µs window: bit correct but flagged "noisy" (except the stop bit, not integrated).
      TEST_ASSERT_EQUAL_UINT32(pos == 10 ? 0 : 1, dec.stats().noisy_bits);
    }
  }
}

void test_uart_spurious_start_then_real_char() {
  Collector c;
  SoftUartDecoder dec(c);
  std::vector<Edge> e = {{1000, 0}, {1010, 1}};  // 10 µs low pulse while idle
  auto real = synth({{0x55, true}}, 4800, 3000);
  e.insert(e.end(), real.begin(), real.end());
  run(dec, e, 0, 10000);
  checkWords({{0x55, true}}, c);
  TEST_ASSERT_EQUAL_UINT32(1, dec.stats().spurious_starts);
}

void test_uart_break_gives_framing_error_then_recovers() {
  Collector c;
  SoftUartDecoder dec(c);
  // Line held low for ~20 bits, then a valid character.
  std::vector<Edge> e = {{1000, 0}, {1000 + 20 * 208, 1}};
  auto real = synth({{0x86, true}, {0x11, false}}, 4800, 10000);
  e.insert(e.end(), real.begin(), real.end());
  run(dec, e, 0, 20000);
  TEST_ASSERT_EQUAL_INT(1, c.framing);
  TEST_ASSERT_EQUAL_UINT32(2, c.chars.size());
  TEST_ASSERT_EQUAL_HEX8(0x86, c.chars[0].data);
  TEST_ASSERT_TRUE(c.chars[0].cmd);
  TEST_ASSERT_EQUAL_HEX8(0x11, c.chars[1].data);
  TEST_ASSERT_FALSE(c.chars[1].cmd);
}

// ---------------------------------------------------------------------------
// Datagram parser
// ---------------------------------------------------------------------------

struct DgCollector : DatagramSink {
  std::vector<Datagram> dgs;
  std::vector<Datagram> truncated;
  std::vector<uint8_t> truncated_expected;
  void onDatagram(const Datagram& d) override { dgs.push_back(d); }
  void onTruncated(const Datagram& d, uint8_t expected) override {
    truncated.push_back(d);
    truncated_expected.push_back(expected);
  }
};

static void pushFrame(DatagramParser& p, const std::vector<uint8_t>& bytes) {
  for (size_t i = 0; i < bytes.size(); ++i) p.push(bytes[i], i == 0, 0);
}

static Datagram makeDg(const std::vector<uint8_t>& bytes) {
  Datagram d;
  d.len = static_cast<uint8_t>(bytes.size());
  memcpy(d.b, bytes.data(), bytes.size());
  return d;
}

// 84: heading 244.5, course 250.0, AUTO, rudder -2.
static const std::vector<uint8_t> kFrame84 = {0x84, 0x66, 0xA0, 0x8C, 0x02, 0x00, 0xFE, 0x00, 0x00};
static const std::vector<uint8_t> kFrame86 = {0x86, 0x11, 0x07, 0xF8};

void test_parser_single_84() {
  DgCollector s;
  DatagramParser p(s);
  pushFrame(p, kFrame84);
  TEST_ASSERT_EQUAL_UINT32(1, s.dgs.size());
  TEST_ASSERT_EQUAL_UINT8(9, s.dgs[0].len);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(kFrame84.data(), s.dgs[0].b, 9);
}

void test_parser_back_to_back_frames() {
  DgCollector s;
  DatagramParser p(s);
  pushFrame(p, kFrame84);
  pushFrame(p, kFrame86);
  pushFrame(p, kFrame84);
  TEST_ASSERT_EQUAL_UINT32(3, s.dgs.size());
  TEST_ASSERT_EQUAL_UINT8(4, s.dgs[1].len);
  TEST_ASSERT_EQUAL_UINT32(0, s.truncated.size());
}

void test_parser_orphans_before_first_command_are_ignored() {
  DgCollector s;
  DatagramParser p(s);
  p.push(0x8C, false, 0);
  p.push(0x02, false, 0);
  pushFrame(p, kFrame86);
  TEST_ASSERT_EQUAL_UINT32(1, s.dgs.size());
  TEST_ASSERT_EQUAL_UINT32(2, p.stats().orphan_bytes);
}

void test_parser_truncated_by_new_command_byte() {
  DgCollector s;
  DatagramParser p(s);
  p.push(0x84, true, 0);
  p.push(0x66, false, 0);
  p.push(0xA0, false, 0);
  pushFrame(p, kFrame86);  // collision / loss: the 84 is cut
  TEST_ASSERT_EQUAL_UINT32(1, s.truncated.size());
  TEST_ASSERT_EQUAL_UINT8(3, s.truncated[0].len);
  TEST_ASSERT_EQUAL_UINT8(9, s.truncated_expected[0]);
  TEST_ASSERT_EQUAL_UINT32(1, s.dgs.size());
  TEST_ASSERT_EQUAL_HEX8(0x86, s.dgs[0].b[0]);
}

void test_parser_abort_on_framing_error() {
  DgCollector s;
  DatagramParser p(s);
  p.push(0x84, true, 0);
  p.abort();
  p.push(0x66, false, 0);  // becomes an orphan
  TEST_ASSERT_EQUAL_UINT32(1, s.truncated.size());
  TEST_ASSERT_EQUAL_UINT8(0, s.truncated_expected[0]);
  TEST_ASSERT_EQUAL_UINT32(1, p.stats().orphan_bytes);
  TEST_ASSERT_EQUAL_UINT32(0, s.dgs.size());
}

void test_parser_max_length_18() {
  DgCollector s;
  DatagramParser p(s);
  std::vector<uint8_t> f = {0x99, 0x0F};
  for (int i = 0; i < 16; ++i) f.push_back(static_cast<uint8_t>(i));
  pushFrame(p, f);
  TEST_ASSERT_EQUAL_UINT32(1, s.dgs.size());
  TEST_ASSERT_EQUAL_UINT8(18, s.dgs[0].len);
}

void test_chain_edges_to_datagrams() {
  // Full chain: edges -> 9-bit characters -> datagrams.
  struct Bridge : CharSink {
    DatagramParser& p;
    explicit Bridge(DatagramParser& pp) : p(pp) {}
    void onChar(const RxChar& c) override { p.push(c.data, c.cmd, c.t_us); }
    void onFramingError(uint32_t) override { p.abort(); }
  };
  DgCollector s;
  DatagramParser p(s);
  Bridge b(p);
  SoftUartDecoder dec(b);
  std::vector<Word9> w;
  for (size_t i = 0; i < kFrame84.size(); ++i) w.push_back({kFrame84[i], i == 0});
  for (size_t i = 0; i < kFrame86.size(); ++i) w.push_back({kFrame86[i], i == 0});
  run(dec, synth(w, 4800, 5000, 0.0, 25, 11), 0, durationFor(w.size()) + 5000);
  TEST_ASSERT_EQUAL_UINT32(2, s.dgs.size());
  TEST_ASSERT_EQUAL_HEX8_ARRAY(kFrame84.data(), s.dgs[0].b, 9);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(kFrame86.data(), s.dgs[1].b, 4);
}

// ---------------------------------------------------------------------------
// 84 / 86 decoding
// ---------------------------------------------------------------------------

void test_decode84_example() {
  Pilot84 p;
  TEST_ASSERT_TRUE(decode84(makeDg(kFrame84), p));
  TEST_ASSERT_EQUAL_UINT16(489, p.heading_x2);  // 244.5°
  TEST_ASSERT_EQUAL_UINT16(244, p.heading);
  TEST_ASSERT_EQUAL_UINT16(500, p.course_x2);  // 250.0°
  TEST_ASSERT_TRUE(pilotIsAuto(p.mode_z));
  TEST_ASSERT_EQUAL_STRING("AUTO", pilotModeName(p.mode_z));
  TEST_ASSERT_EQUAL_INT8(-2, p.rudder);
}

void test_decode84_modes() {
  TEST_ASSERT_EQUAL_STRING("STANDBY", pilotModeName(0x0));
  TEST_ASSERT_EQUAL_STRING("AUTO", pilotModeName(0x2));
  TEST_ASSERT_EQUAL_STRING("WIND", pilotModeName(0x6));
  TEST_ASSERT_EQUAL_STRING("TRACK", pilotModeName(0xA));
  TEST_ASSERT_FALSE(pilotIsAuto(0x0));
  TEST_ASSERT_FALSE(pilotIsAuto(0x4));  // wind bit without the auto bit: not treated as Auto
}

void test_decode84_heading_formulas_table() {
  // VW = 0 and course 0; U varies. Heading in half degrees: bit 3 of U = 1°, bit 2 = 0.5°.
  struct Case {
    uint8_t u;
    uint16_t x2;
  } cases[] = {
      {0x0, 0}, {0x1, 180}, {0x2, 360}, {0x3, 540}, {0x4, 1}, {0x8, 2}, {0xC, 3}, {0xF, 543},
  };
  for (const auto& cs : cases) {
    Pilot84 p;
    TEST_ASSERT_TRUE(decode84(makeDg({0x84, static_cast<uint8_t>((cs.u << 4) | 6), 0, 0, 0, 0, 0, 0, 0}), p));
    TEST_ASSERT_EQUAL_UINT16(cs.x2, p.heading_x2);
    TEST_ASSERT_EQUAL_UINT16(cs.x2 / 2, p.heading);
  }
}

// X10 with a working compass, 2026-12-22: in Standby the locked course equals the heading.
void test_real_x10_heading_half_degrees_equals_standby_course() {
  const std::vector<std::vector<uint8_t>> frames = {
      {0x84, 0x36, 0xEB, 0xAC, 0x40, 0x00, 0xFF, 0x02, 0x08},  // 356.0
      {0x84, 0x76, 0xEB, 0xAD, 0x40, 0x00, 0xFF, 0x02, 0x08},  // 356.5
      {0x84, 0xB6, 0xEB, 0xAE, 0x40, 0x00, 0xFF, 0x02, 0x08},  // 357.0
      {0x84, 0xF6, 0xEB, 0xAF, 0x40, 0x00, 0xFF, 0x02, 0x08},  // 357.5
      {0x84, 0x36, 0xEC, 0xB0, 0x40, 0x00, 0xFF, 0x02, 0x08},  // 358.0
  };
  for (const auto& f : frames) {
    Pilot84 p;
    TEST_ASSERT_TRUE(decode84(makeDg(f), p));
    TEST_ASSERT_FALSE(pilotIsAuto(p.mode_z));
    TEST_ASSERT_EQUAL_UINT16(p.course_x2, p.heading_x2);
    TEST_ASSERT_EQUAL_INT8(-1, p.rudder);
  }
  char buf[200];
  formatDecoded(makeDg(frames[3]), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("84 PILOT mode=STANDBY course=357.5 heading=357.5 rudder=-1 | Z=40 M=00 SS=02 TT=08 U=F VW=EB", buf);
}

void test_decode84_course_half_degree_and_quadrant() {
  Pilot84 p;
  // VW = 0xC0 -> 3*90; XY = 0x0B -> 5.5; course 275.5
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x06, 0xC0, 0x0B, 0x00, 0x00, 0x14, 0x00, 0x00}), p));
  TEST_ASSERT_EQUAL_UINT16(551, p.course_x2);
  TEST_ASSERT_EQUAL_INT8(20, p.rudder);  // starboard
  TEST_ASSERT_EQUAL_STRING("STANDBY", pilotModeName(p.mode_z));
}

void test_decode84_rejects_bad_length_or_attribute() {
  Pilot84 p;
  TEST_ASSERT_FALSE(decode84(makeDg({0x84, 0x66, 0xA0}), p));
  TEST_ASSERT_FALSE(decode84(makeDg({0x84, 0x65, 0xA0, 0x8C, 0x02, 0x00, 0xFE, 0x00, 0x00}), p));
}

void test_decode86_plus_one() {
  Key86 k;
  TEST_ASSERT_TRUE(decode86(makeDg(kFrame86), k));
  TEST_ASSERT_EQUAL_UINT8(1, k.sender_x);
  TEST_ASSERT_EQUAL_HEX8(0x07, k.code);
  TEST_ASSERT_TRUE(k.complement_ok);
  TEST_ASSERT_EQUAL_STRING("+1", keyName(k.code));
}

void test_decode86_all_known_codes_and_bad_complement() {
  const uint8_t codes[] = {0x01, 0x02, 0x03, 0x05, 0x06, 0x07, 0x08};
  for (uint8_t c : codes) {
    Key86 k;
    TEST_ASSERT_TRUE(decode86(makeDg({0x86, 0x21, c, static_cast<uint8_t>(0xFF - c)}), k));
    TEST_ASSERT_TRUE(k.complement_ok);
    TEST_ASSERT_EQUAL_UINT8(2, k.sender_x);
    TEST_ASSERT_NOT_NULL(keyName(c));
  }
  Key86 k;
  TEST_ASSERT_TRUE(decode86(makeDg({0x86, 0x11, 0x07, 0xF7}), k));
  TEST_ASSERT_FALSE(k.complement_ok);
  TEST_ASSERT_NULL(keyName(0x09));
}

void test_format_hex_and_decoded() {
  char buf[200];
  formatHex(makeDg(kFrame86), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("86* 11 07 F8", buf);

  formatDecoded(makeDg(kFrame86), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("86 KEY X=1 code=07 (+1) complement=OK", buf);

  formatDecoded(makeDg(kFrame84), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING(
      "84 PILOT mode=AUTO course=250.0 heading=244.5 rudder=-2 | Z=02 M=00 SS=00 TT=00 U=6 VW=A0", buf);

  TEST_ASSERT_EQUAL_UINT32(0, formatDecoded(makeDg({0x00, 0x02, 0x00, 0x10, 0x00}), buf, sizeof buf));
  TEST_ASSERT_EQUAL_STRING("", buf);

  char tiny[6];
  formatHex(makeDg(kFrame84), tiny, sizeof tiny);  // must not overflow
  TEST_ASSERT_EQUAL_UINT32(5, strlen(tiny));
}

// ---------------------------------------------------------------------------
// REAL frames captured on the bus (course computer + ST6002 head, compass showing "No Data").
// Times in the comments refer to the original capture logs.
// ---------------------------------------------------------------------------

void test_real_84_standby_and_9C_agree() {
  // 19:01:00 / 19:00:57: same rudder (+6) and same heading (19) in the 84 and the 9C.
  Pilot84 p;
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x86, 0x89, 0x88, 0x40, 0x00, 0x06, 0x00, 0x08}), p));
  TEST_ASSERT_EQUAL_STRING("STANDBY", pilotModeName(p.mode_z));
  TEST_ASSERT_EQUAL_UINT16(496, p.course_x2);  // 248.0°
  TEST_ASSERT_EQUAL_INT8(6, p.rudder);
  TEST_ASSERT_EQUAL_UINT16(19, p.heading);
  TEST_ASSERT_EQUAL_HEX8(0x40, p.z_byte);  // high nibble at 4: unknown role
  Heading9C h;
  TEST_ASSERT_TRUE(decode9C(makeDg({0x9C, 0xC1, 0x09, 0x06}), h));
  TEST_ASSERT_EQUAL_INT8(p.rudder, h.rudder);
  TEST_ASSERT_EQUAL_UINT16(38, p.heading_x2);  // 19.0 in the 84 (U=8)
  TEST_ASSERT_EQUAL_UINT16(39, h.heading_x2);  // 19.5 in the 9C (U=C), a moment apart
}

void test_real_auto_engage_takes_current_heading() {
  // 19:32:10: Auto -> course = current heading (20.0).
  Pilot84 p;
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x06, 0x0A, 0x28, 0x42, 0x00, 0x09, 0x00, 0x08}), p));
  TEST_ASSERT_TRUE(pilotIsAuto(p.mode_z));
  TEST_ASSERT_EQUAL_UINT16(40, p.course_x2);
  TEST_ASSERT_EQUAL_UINT16(20, p.heading);
  TEST_ASSERT_EQUAL_UINT16(p.heading * 2, p.course_x2);
  // 19:32:15: Standby
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x06, 0x0A, 0x00, 0x40, 0x00, 0x09, 0x00, 0x08}), p));
  TEST_ASSERT_FALSE(pilotIsAuto(p.mode_z));
}

void test_real_plus_minus_keys_move_course() {
  // 19:35:36 -> 19:35:54: Auto 19.5; +1 -> 20.5; -1 -> 19.5; +10 -> 29.5; -10 -> 19.5
  struct Step {
    uint8_t key, xy;
    uint16_t course_x2;
  } steps[] = {{0x01, 0x27, 39}, {0x07, 0x29, 41}, {0x05, 0x27, 39}, {0x08, 0x3B, 59}, {0x06, 0x27, 39}};
  for (const auto& st : steps) {
    Key86 k;
    TEST_ASSERT_TRUE(decode86(makeDg({0x86, 0x41, st.key, static_cast<uint8_t>(0xFF - st.key)}), k));
    TEST_ASSERT_EQUAL_UINT8(4, k.sender_x);
    TEST_ASSERT_TRUE(k.complement_ok);
    TEST_ASSERT_TRUE(keyValidated(k.code));
    Pilot84 p;
    TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x86, 0x09, st.xy, 0x42, 0x00, 0x0A, 0x00, 0x08}), p));
    TEST_ASSERT_EQUAL_UINT16(st.course_x2, p.course_x2);
    TEST_ASSERT_EQUAL_UINT16(19, p.heading);
  }
}

void test_real_startup_codes_and_ident() {
  // 19:30:07: sent by the ST6002 at power-up, without any key press.
  Key86 k;
  TEST_ASSERT_TRUE(decode86(makeDg({0x86, 0x41, 0x2E, 0xD1}), k));
  TEST_ASSERT_TRUE(k.complement_ok);
  TEST_ASSERT_EQUAL_STRING("Disp held", keyName(0x2E));
  TEST_ASSERT_FALSE(keyValidated(0x2E));
  TEST_ASSERT_TRUE(decode86(makeDg({0x86, 0x41, 0x04, 0xFB}), k));
  TEST_ASSERT_EQUAL_STRING("Disp released", keyName(0x04));
  TEST_ASSERT_FALSE(keyValidated(0x04));
  TEST_ASSERT_NULL(keyName(0x30));
  Ident90 id;
  TEST_ASSERT_TRUE(decode90(makeDg({0x90, 0x00, 0x03}), id));
  TEST_ASSERT_EQUAL_HEX8(0x03, id.id);
  TEST_ASSERT_FALSE(decode90(makeDg({0x90, 0x01, 0x03}), id));
}

void test_real_format_lines() {
  char buf[200];
  formatDecoded(makeDg({0x84, 0x86, 0x09, 0x29, 0x42, 0x00, 0x09, 0x00, 0x08}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("84 PILOT mode=AUTO course=20.5 heading=19.0 rudder=+9 | Z=42 M=00 SS=00 TT=08 U=8 VW=09", buf);
  formatDecoded(makeDg({0x86, 0x41, 0x07, 0xF8}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("86 KEY X=4 (ST6002) code=07 (+1) complement=OK", buf);
  formatDecoded(makeDg({0x86, 0x41, 0x03, 0xFC}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("86 KEY X=4 (ST6002) code=03 (Track) complement=OK", buf);
  formatDecoded(makeDg({0x86, 0x41, 0x2E, 0xD1}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("86 KEY X=4 (ST6002) code=2E (Disp held?) complement=OK", buf);
  formatDecoded(makeDg({0x9C, 0xC1, 0x09, 0x08}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("9C HEADING heading=19.5 rudder=+8 | U=C VW=09", buf);
  formatDecoded(makeDg({0x90, 0x00, 0x05}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("90 IDENT? device=05", buf);
}

void test_real_95_and_87_on_disp_page() {
  // 19:49:48-51: Disp page shown -> 2E every second, reply 87 00 01, and 95 instead of 84.
  Pilot84 p;
  TEST_ASSERT_TRUE(decode84(makeDg({0x95, 0x86, 0x09, 0x00, 0x40, 0x00, 0x0B, 0x00, 0x08}), p));
  TEST_ASSERT_TRUE(p.setting_page);
  TEST_ASSERT_EQUAL_STRING("STANDBY", pilotModeName(p.mode_z));
  TEST_ASSERT_EQUAL_INT8(11, p.rudder);
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x86, 0x09, 0x00, 0x40, 0x00, 0x0B, 0x00, 0x08}), p));
  TEST_ASSERT_FALSE(p.setting_page);
  Response87 r;
  TEST_ASSERT_TRUE(decode87(makeDg({0x87, 0x00, 0x01}), r));
  TEST_ASSERT_EQUAL_HEX8(0x01, r.level);
  char buf[200];
  formatDecoded(makeDg({0x95, 0x86, 0x09, 0x00, 0x40, 0x00, 0x0B, 0x00, 0x08}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING(
      "95 PILOT(setup page?) mode=STANDBY course=0.0 heading=19.0 rudder=+11 | Z=40 M=00 SS=00 TT=08 U=8 VW=09", buf);
  formatDecoded(makeDg({0x87, 0x00, 0x01}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("87 RESPONSE level=01", buf);
}

void test_real_byte_stream_through_whole_chain() {
  // Real byte sequence (capture order) -> edges -> characters -> datagrams.
  struct Bridge : CharSink {
    DatagramParser& p;
    explicit Bridge(DatagramParser& pp) : p(pp) {}
    void onChar(const RxChar& c) override { p.push(c.data, c.cmd, c.t_us); }
    void onFramingError(uint32_t) override { p.abort(); }
  };
  const std::vector<std::vector<uint8_t>> frames = {
      {0x84, 0x86, 0x09, 0x27, 0x42, 0x00, 0x0A, 0x00, 0x08},
      {0x86, 0x41, 0x07, 0xF8},
      {0x84, 0x86, 0x09, 0x29, 0x42, 0x00, 0x09, 0x00, 0x08},
      {0x90, 0x00, 0x03},
      {0x9C, 0xC1, 0x09, 0x09},
  };
  std::vector<Word9> w;
  for (const auto& f : frames)
    for (size_t i = 0; i < f.size(); ++i) w.push_back({f[i], i == 0});
  DgCollector s;
  DatagramParser p(s);
  Bridge b(p);
  SoftUartDecoder dec(b);
  run(dec, synth(w, 4800, 2000, 0.5, 20, 5), 0, durationFor(w.size(), 0.5) + 5000);
  TEST_ASSERT_EQUAL_UINT32(frames.size(), s.dgs.size());
  for (size_t i = 0; i < frames.size(); ++i) {
    TEST_ASSERT_EQUAL_UINT8(frames[i].size(), s.dgs[i].len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(frames[i].data(), s.dgs[i].b, frames[i].size());
  }
}

// ---------------------------------------------------------------------------
// Transmission: datagram, bit levels, safety rules
// ---------------------------------------------------------------------------

void test_tx_build_key86_matches_captured_st6002() {
  // ST6002 frames seen in real captures: 86 41 YY yy
  const struct { PilotKey k; uint8_t code, cpl; } cases[] = {
      {PilotKey::Auto, 0x01, 0xFE},   {PilotKey::Standby, 0x02, 0xFD}, {PilotKey::Minus1, 0x05, 0xFA},
      {PilotKey::Minus10, 0x06, 0xF9}, {PilotKey::Plus1, 0x07, 0xF8},   {PilotKey::Plus10, 0x08, 0xF7}};
  for (const auto& c : cases) {
    uint8_t b[4];
    buildKey86(4, c.k, b);
    TEST_ASSERT_EQUAL_HEX8(0x86, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0x41, b[1]);
    TEST_ASSERT_EQUAL_HEX8(c.code, b[2]);
    TEST_ASSERT_EQUAL_HEX8(c.cpl, b[3]);
    Datagram d = makeDg({b[0], b[1], b[2], b[3]});
    Key86 k;
    TEST_ASSERT_TRUE(decode86(d, k));
    TEST_ASSERT_TRUE(k.complement_ok);
    TEST_ASSERT_TRUE(keyValidated(k.code));
  }
}

// The levels produced by frameLevels, sent at 4800 baud, must be read back identically by
// our own decoder, then recognised as an 86 by the parser.
void test_tx_frame_levels_decode_back() {
  struct Sink : DatagramSink {
    std::vector<Datagram> dg;
    void onDatagram(const Datagram& d) override { dg.push_back(d); }
    void onTruncated(const Datagram&, uint8_t) override {}
  } dsink;
  DatagramParser parser(dsink);
  struct Bridge : CharSink {
    DatagramParser* p;
    int framing = 0;
    void onChar(const RxChar& c) override { p->push(c.data, c.cmd, c.t_us); }
    void onFramingError(uint32_t) override { framing++; }
  } bridge;
  bridge.p = &parser;
  SoftUartDecoder dec(bridge, 4800);

  uint8_t b[4];
  buildKey86(4, PilotKey::Plus10, b);
  std::vector<Edge> edges;
  uint8_t level = 1;
  const uint32_t t_start = 5000;
  for (int c = 0; c < 4; ++c) {
    const uint16_t lv = frameLevels(b[c], c == 0);
    TEST_ASSERT_EQUAL(0, lv & 1);          // start
    TEST_ASSERT_EQUAL(1, (lv >> 10) & 1);  // stop
    for (int i = 0; i < 11; ++i) {
      const uint8_t bit = (lv >> i) & 1;
      // same deadline computation as the firmware: t0 + (n * 1e6) / 4800
      const uint32_t t = t_start + static_cast<uint32_t>((static_cast<uint64_t>(c * 11 + i) * 1000000ULL) / 4800ULL);
      if (bit != level) {
        edges.push_back({t, bit});
        level = bit;
      }
    }
  }
  run(dec, edges, t_start, durationFor(4));
  TEST_ASSERT_EQUAL_INT(0, bridge.framing);
  TEST_ASSERT_EQUAL_UINT32(1, dsink.dg.size());
  TEST_ASSERT_EQUAL_UINT8(4, dsink.dg[0].len);
  for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL_HEX8(b[i], dsink.dg[0].b[i]);
}

static PilotState pilotAt(uint32_t t_ms, bool is_auto, uint16_t course_x2) {
  PilotState s;
  s.valid = true;
  s.t_ms = t_ms;
  s.is_auto = is_auto;
  s.course_x2 = course_x2;
  return s;
}

void test_tx_guard_standby_always_allowed() {
  KeyGuard g;
  // neither armed nor any 84 received
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Standby, 1000));
  g.onSent(PilotKey::Standby, 1000);
  // even right after another key, and with a confirmation pending
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Standby, 1001));
}

void test_tx_guard_refuses_when_not_armed_or_no_84() {
  KeyGuard g;
  TEST_ASSERT_EQUAL(Verdict::NotArmed, g.check(PilotKey::Auto, 1000));
  TEST_ASSERT_EQUAL(Verdict::NotArmed, g.check(PilotKey::Plus1, 1000));
  g.arm(1000);
  TEST_ASSERT_EQUAL(Verdict::NoRecent84, g.check(PilotKey::Auto, 1000));
  g.onPilot(pilotAt(2000, false, 40));
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Auto, 3999));
  TEST_ASSERT_EQUAL(Verdict::NoRecent84, g.check(PilotKey::Auto, 4000));  // 84 is 2 s old
}

void test_tx_guard_arm_expires_after_10_min() {
  KeyGuard g;
  g.arm(1000);
  TEST_ASSERT_TRUE(g.armed(1000 + 599999));
  TEST_ASSERT_FALSE(g.armed(1000 + 600000));
  g.arm(5000);
  g.disarm();
  TEST_ASSERT_FALSE(g.armed(5001));
}

void test_tx_guard_always_armed_keeps_other_rules() {
  KeyGuard g;
  g.setAlwaysArmed(true);
  g.disarm();
  TEST_ASSERT_TRUE(g.armed(0));
  TEST_ASSERT_TRUE(g.armed(4000000000u));
  TEST_ASSERT_EQUAL(Verdict::NoRecent84, g.check(PilotKey::Auto, 1000));
  g.onPilot(pilotAt(1000, false, 40));
  TEST_ASSERT_EQUAL(Verdict::NotAuto, g.check(PilotKey::Plus1, 1100));
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Auto, 1100));
}

void test_tx_guard_mode_rules() {
  KeyGuard g;
  g.arm(0);
  g.onPilot(pilotAt(100, false, 40));  // STANDBY
  TEST_ASSERT_EQUAL(Verdict::NotAuto, g.check(PilotKey::Plus1, 200));
  TEST_ASSERT_EQUAL(Verdict::NotAuto, g.check(PilotKey::Minus10, 200));
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Auto, 200));
  g.onPilot(pilotAt(300, true, 40));  // AUTO
  TEST_ASSERT_EQUAL(Verdict::AlreadyAuto, g.check(PilotKey::Auto, 400));
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Plus1, 400));
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Minus10, 400));
}

void test_tx_guard_one_key_at_a_time_and_confirmation() {
  KeyGuard g;
  g.arm(0);
  g.onPilot(pilotAt(100, true, 39));  // AUTO, course 19.5
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Plus1, 200));
  g.onSent(PilotKey::Plus1, 200);
  TEST_ASSERT_EQUAL_UINT16(41, g.expectedCourseX2());
  TEST_ASSERT_EQUAL(Verdict::Unconfirmed, g.check(PilotKey::Plus1, 300));
  TEST_ASSERT_EQUAL(ConfirmState::Pending, g.poll(300));
  g.onPilot(pilotAt(250, true, 41));  // course 20.5: effect observed
  TEST_ASSERT_EQUAL(ConfirmState::Ok, g.poll(260));
  TEST_ASSERT_EQUAL(ConfirmState::Idle, g.poll(270));
  // confirmed, but less than 1 s since sending
  TEST_ASSERT_EQUAL(Verdict::TooSoon, g.check(PilotKey::Minus1, 1199));
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Minus1, 1200));
}

void test_tx_guard_mismatch_and_timeout() {
  KeyGuard g;
  g.arm(0);
  g.onPilot(pilotAt(100, true, 40));
  g.onSent(PilotKey::Plus10, 200);
  g.onPilot(pilotAt(150, true, 40));  // received BEFORE sending: ignored
  g.onPilot(pilotAt(1200, true, 42)); // +1 instead of +10: not the expected effect
  TEST_ASSERT_EQUAL(ConfirmState::Pending, g.poll(2699));
  TEST_ASSERT_EQUAL(ConfirmState::Mismatch, g.poll(2700));

  KeyGuard h;
  h.arm(0);
  h.onPilot(pilotAt(100, true, 40));
  h.onSent(PilotKey::Minus1, 200);
  TEST_ASSERT_EQUAL(ConfirmState::Timeout, h.poll(2700));  // no 84 any more
}

void test_tx_guard_course_wraps_around_360() {
  KeyGuard g;
  g.arm(0);
  g.onPilot(pilotAt(100, true, 718));  // 359°
  g.onSent(PilotKey::Plus1, 200);
  TEST_ASSERT_EQUAL_UINT16(0, g.expectedCourseX2());
  g.onPilot(pilotAt(300, true, 0));
  TEST_ASSERT_EQUAL(ConfirmState::Ok, g.poll(310));

  KeyGuard h;
  h.arm(0);
  h.onPilot(pilotAt(100, true, 10));  // 5°
  h.onSent(PilotKey::Minus10, 200);
  TEST_ASSERT_EQUAL_UINT16(710, h.expectedCourseX2());  // 355°
}

void test_tx_guard_standby_and_auto_confirm_by_mode() {
  KeyGuard g;
  g.arm(0);
  g.onPilot(pilotAt(100, true, 40));
  g.onSent(PilotKey::Standby, 200);
  g.onPilot(pilotAt(260, false, 40));
  TEST_ASSERT_EQUAL(ConfirmState::Ok, g.poll(270));
  g.onPilot(pilotAt(1300, false, 40));
  g.onSent(PilotKey::Auto, 1400);
  g.onPilot(pilotAt(1460, false, 40));  // still STANDBY
  TEST_ASSERT_EQUAL(ConfirmState::Pending, g.poll(1500));
  g.onPilot(pilotAt(2460, true, 38));   // AUTO on the current heading
  TEST_ASSERT_EQUAL(ConfirmState::Ok, g.poll(2470));
}

void test_tx_guard_limit_constant() {
  // 30° limit per command: no key exceeds it.
  const PilotKey keys[] = {PilotKey::Plus1, PilotKey::Minus1, PilotKey::Plus10, PilotKey::Minus10};
  for (PilotKey k : keys) {
    const int d = keyCourseDelta(k);
    TEST_ASSERT_TRUE(d <= KeyGuard::kMaxDeltaDeg && d >= -KeyGuard::kMaxDeltaDeg);
  }
}


// ---------------------------------------------------------------------------
// Alarms: frames captured on 2026-12-22, ST2000 in AUTO with no drive unit connected.
// The head alternated "DRIVE" / "STOPPED" while these were on the bus.
// ---------------------------------------------------------------------------

static const std::vector<uint8_t> kReal84AutoOk = {0x84, 0xB6, 0x2C, 0x3B, 0x42, 0x00, 0x09, 0x00, 0x08};
static const std::vector<uint8_t> kReal84DriveStopped = {0x84, 0xB6, 0x2C, 0x3B, 0x42, 0x00, 0x09, 0x80, 0x08};
static const std::vector<uint8_t> kReal83DriveStopped = {0x83, 0x07, 0x08, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00};

void test_real_83_drive_stopped_decodes() {
  Fault83 f;
  TEST_ASSERT_TRUE(decode83(makeDg(kReal83DriveStopped), f));
  TEST_ASSERT_EQUAL_HEX8(0x08, f.code);
  TEST_ASSERT_EQUAL_STRING("DRIVE_STOPPED", faultName(0x08));
  TEST_ASSERT_NULL(faultName(0x00));
  TEST_ASSERT_NULL(faultName(0x05));
  char buf[120];
  formatDecoded(makeDg(kReal83DriveStopped), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("83 FAULT code=08 (DRIVE_STOPPED)", buf);
  // wrong length or attribute: not an 83 fault
  TEST_ASSERT_FALSE(decode83(makeDg({0x83, 0x07, 0x08}), f));
  TEST_ASSERT_FALSE(decode83(makeDg({0x83, 0x06, 0x08, 0, 0, 0, 0, 0, 0}), f));
}

void test_real_alarm_sequence_drive_stopped() {
  AlarmTracker a;
  char buf[80];
  Pilot84 p;
  TEST_ASSERT_TRUE(decode84(makeDg(kReal84AutoOk), p));
  a.on84(p.m_byte, p.ss, 1000);
  TEST_ASSERT_FALSE(a.active());
  a.format(buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("-", buf);
  a.takeChanged();

  // ~30 s later: SS=80 in the 84, then the 83
  TEST_ASSERT_TRUE(decode84(makeDg(kReal84DriveStopped), p));
  a.on84(p.m_byte, p.ss, 31000);
  TEST_ASSERT_TRUE(a.takeChanged());
  a.format(buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("AUTO_REL?", buf);
  a.on83(0x08, 31060);
  TEST_ASSERT_TRUE(a.takeChanged());
  a.format(buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("DRIVE_STOPPED,AUTO_REL?", buf);
  TEST_ASSERT_EQUAL_HEX8(0x08, a.fault());
  TEST_ASSERT_EQUAL_HEX8(0x80, a.ssBits());

  // repeated every second: no new change
  for (uint32_t t = 32000; t < 40000; t += 1000) {
    a.on84(p.m_byte, p.ss, t);
    a.on83(0x08, t + 60);
    a.tick(t + 500);
  }
  TEST_ASSERT_FALSE(a.takeChanged());

  // back to Standby (assumed: SS cleared, 83 no longer sent) -> cleared after the timeout
  a.on84(0x00, 0x00, 40000);
  TEST_ASSERT_TRUE(a.takeChanged());
  a.format(buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("DRIVE_STOPPED", buf);
  a.tick(39060 + AlarmTracker::kTimeoutMs);
  TEST_ASSERT_FALSE(a.takeChanged());
  a.tick(39060 + AlarmTracker::kTimeoutMs + 1);
  TEST_ASSERT_TRUE(a.takeChanged());
  TEST_ASSERT_FALSE(a.active());
}

void test_alarm_83_code_00_clears_and_unknown_bits_are_raw() {
  AlarmTracker a;
  char buf[80];
  a.on83(0x08, 0);
  TEST_ASSERT_TRUE(a.active());
  a.on83(0x00, 500);  // Knauf: 00 = fault cleared
  TEST_ASSERT_FALSE(a.active());

  a.on83(0x05, 1000);
  a.on84(0x04 | 0x08 | 0x20, 0x01 | 0x02 | 0x08 | 0x10 | 0x40, 1000);
  a.format(buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("FAULT_05?,OFF_COURSE?,WIND_SHIFT?,M_20?,NO_DATA,LARGE_XTE?,SS_40?", buf);
  TEST_ASSERT_NULL(strchr(buf, ' '));  // must stay a single field of the P line

  // SS display flags 01/02 alone are not alarms
  AlarmTracker b;
  b.on84(0x00, 0x03, 0);
  TEST_ASSERT_FALSE(b.active());

  // no 84 for 3 s: its bits no longer count
  a.on83(0x00, 1500);
  a.tick(1000 + AlarmTracker::kTimeoutMs + 1);
  TEST_ASSERT_FALSE(a.active());

  // small buffers never overflow
  AlarmTracker c;
  c.on83(0x08, 0);
  char tiny[6];
  c.format(tiny, sizeof tiny);
  TEST_ASSERT_EQUAL_UINT(5, strlen(tiny));
}

// 2026-12-22, ST2000 head: Track in Auto without navigation data, then Auto Tack both ways.
void test_real_track_no_data_and_auto_tack() {
  Pilot84 p;
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x06, 0x00, 0x17, 0x4A, 0x00, 0x09, 0x00, 0x08}), p));
  TEST_ASSERT_EQUAL_STRING("TRACK", pilotModeName(p.mode_z));
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x06, 0x00, 0x17, 0x42, 0x00, 0x09, 0x08, 0x08}), p));
  TEST_ASSERT_EQUAL_STRING("AUTO", pilotModeName(p.mode_z));
  AlarmTracker a;
  a.on84(p.m_byte, p.ss, 0);
  char buf[80];
  a.format(buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("NO_DATA", buf);
  TEST_ASSERT_TRUE(keyValidated(0x03));

  // 86 41 21 DE (-1 and -10 together): course 0.5 -> 290.5; 86 41 22 DD: 1.5 -> 71.5
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x06, 0xC0, 0x29, 0x42, 0x00, 0x09, 0x00, 0x08}), p));
  TEST_ASSERT_EQUAL_UINT16(581, p.course_x2);
  TEST_ASSERT_TRUE(decode84(makeDg({0x84, 0x06, 0x00, 0x8F, 0x42, 0x00, 0x09, 0x00, 0x08}), p));
  TEST_ASSERT_EQUAL_UINT16(143, p.course_x2);
  formatDecoded(makeDg({0x86, 0x41, 0x21, 0xDE}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("86 KEY X=4 (ST6002) code=21 (Tack port -1-10) complement=OK", buf);
}

// Auto Tack: frames identical to the ones captured from the head, AUTO only, and confirmed by
// a course change of 40..130° in the right direction (captured: 70° on a SmartPilot/ST2000,
// 0.5 -> 290.5 and 1.5 -> 71.5; 90° on an X10, 357.5 -> 267.5 -> 357.5).
void test_tx_tack_keys() {
  uint8_t b[4];
  buildKey86(4, PilotKey::TackPort, b);
  TEST_ASSERT_EQUAL_HEX8(0x86, b[0]);
  TEST_ASSERT_EQUAL_HEX8(0x41, b[1]);
  TEST_ASSERT_EQUAL_HEX8(0x21, b[2]);
  TEST_ASSERT_EQUAL_HEX8(0xDE, b[3]);
  buildKey86(4, PilotKey::TackStbd, b);
  TEST_ASSERT_EQUAL_HEX8(0x22, b[2]);
  TEST_ASSERT_EQUAL_HEX8(0xDD, b[3]);
  TEST_ASSERT_TRUE(isTackKey(PilotKey::TackPort));
  TEST_ASSERT_FALSE(isTackKey(PilotKey::Plus10));
  TEST_ASSERT_EQUAL_INT(-1, tackSign(PilotKey::TackPort));
  TEST_ASSERT_EQUAL_INT(1, tackSign(PilotKey::TackStbd));
  TEST_ASSERT_EQUAL_INT(0, tackSign(PilotKey::Plus1));

  KeyGuard g;
  g.setAlwaysArmed(true);
  g.onPilot(pilotAt(100, false, 1));  // STANDBY: refused
  TEST_ASSERT_EQUAL(Verdict::NotAuto, g.check(PilotKey::TackPort, 200));
  TEST_ASSERT_EQUAL(Verdict::NotAuto, g.check(PilotKey::TackStbd, 200));
  g.onPilot(pilotAt(300, true, 1));  // AUTO, course 0.5
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::TackPort, 400));
  TEST_ASSERT_EQUAL(Verdict::NoRecent84, g.check(PilotKey::TackPort, 2400));
  g.onSent(PilotKey::TackPort, 400);
  TEST_ASSERT_EQUAL_UINT16(1, g.startCourseX2());
  TEST_ASSERT_EQUAL(Verdict::Unconfirmed, g.check(PilotKey::TackStbd, 500));
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Standby, 500));  // Standby always available
  g.onPilot(pilotAt(450, true, 581));  // 290.5: -70° through 0
  TEST_ASSERT_EQUAL(ConfirmState::Ok, g.poll(460));

  // X10: 90°
  g.onPilot(pilotAt(2000, true, 715));  // 357.5
  g.onSent(PilotKey::TackPort, 2000);
  g.onPilot(pilotAt(2011, true, 535));  // 267.5
  TEST_ASSERT_EQUAL(ConfirmState::Ok, g.poll(2020));
  g.onPilot(pilotAt(3100, true, 535));
  g.onSent(PilotKey::TackStbd, 3100);
  g.onPilot(pilotAt(3111, true, 715));  // back to 357.5, through 0 the other way
  TEST_ASSERT_EQUAL(ConfirmState::Ok, g.poll(3120));

  // wrong direction, too small, or dropped to Standby: alert
  g.onPilot(pilotAt(4200, true, 3));
  g.onSent(PilotKey::TackStbd, 4200);
  g.onPilot(pilotAt(4250, true, 23));  // only +10
  TEST_ASSERT_EQUAL(ConfirmState::Mismatch, g.poll(4200 + KeyGuard::kConfirmTimeoutMs));
  g.onPilot(pilotAt(7000, true, 200));  // 100.0
  g.onSent(PilotKey::TackStbd, 7000);
  g.onPilot(pilotAt(7050, true, 20));  // 10.0: -90°, wrong way
  TEST_ASSERT_EQUAL(ConfirmState::Mismatch, g.poll(7000 + KeyGuard::kConfirmTimeoutMs));
  g.onPilot(pilotAt(10000, true, 200));
  g.onSent(PilotKey::TackPort, 10000);
  g.onPilot(pilotAt(10050, false, 20));
  TEST_ASSERT_EQUAL(ConfirmState::Mismatch, g.poll(10000 + KeyGuard::kConfirmTimeoutMs));
}

// Standby ignored by the pilot (seen 2026-12-22): the confirmation ends as soon as an 84 still
// in AUTO arrives >= 300 ms after sending, so that the firmware resends at once.
void test_tx_standby_not_taken_is_detected_early() {
  KeyGuard g;
  g.setAlwaysArmed(true);
  g.onPilot(pilotAt(100, true, 137));
  g.onSent(PilotKey::Standby, 1000);
  g.onPilot(pilotAt(1050, true, 137));  // 84 already in flight: not evidence yet
  TEST_ASSERT_EQUAL(ConfirmState::Pending, g.poll(1100));
  g.onPilot(pilotAt(1600, true, 137));  // still AUTO 600 ms later: not taken
  TEST_ASSERT_EQUAL(ConfirmState::Mismatch, g.poll(1601));
  TEST_ASSERT_EQUAL(ConfirmState::Idle, g.poll(1602));
  TEST_ASSERT_EQUAL(Verdict::Ok, g.check(PilotKey::Standby, 1602));  // resend allowed at once
  // resent and taken
  g.onSent(PilotKey::Standby, 1700);
  g.onPilot(pilotAt(1750, false, 0));
  TEST_ASSERT_EQUAL(ConfirmState::Ok, g.poll(1760));
  // other keys keep the full timeout
  g.onPilot(pilotAt(3000, true, 10));
  g.onSent(PilotKey::Plus1, 3000);
  g.onPilot(pilotAt(3600, true, 10));
  TEST_ASSERT_EQUAL(ConfirmState::Pending, g.poll(3700));
  TEST_ASSERT_EQUAL(ConfirmState::Mismatch, g.poll(3000 + KeyGuard::kConfirmTimeoutMs));
}

// X5 at power-up, 2026-12-22: Auto refused, the head showed "STARTUP", then
// "CALIBRN" / "REQUIRD" alternating with 83 code 80.
void test_real_x5_head_text_and_calibration_required() {
  char txt[20];
  TEST_ASSERT_TRUE(decode9A(makeDg({0x9A, 0x08, 0x1A, 0x12, 0x13, 0x00, 0x11, 0x13, 0x14, 0x0F, 0x1A}), txt, sizeof txt));
  TEST_ASSERT_EQUAL_STRING("STARTUP", txt);
  TEST_ASSERT_TRUE(decode9A(makeDg({0x9A, 0x08, 0x1A, 0x02, 0x00, 0x0B, 0x08, 0x01, 0x11, 0x0D, 0x1A}), txt, sizeof txt));
  TEST_ASSERT_EQUAL_STRING("CALIBRN", txt);
  TEST_ASSERT_FALSE(decode9A(makeDg({0x9A, 0x08, 0x1A}), txt, sizeof txt));  // truncated
  char buf[120];
  formatDecoded(makeDg({0x9A, 0x08, 0x1A, 0x11, 0x04, 0x10, 0x14, 0x08, 0x11, 0x03, 0x1A}), buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("9A TEXT \"REQUIRD\"", buf);
  Fault83 f;
  TEST_ASSERT_TRUE(decode83(makeDg({0x83, 0x07, 0x80, 0x04, 0x00, 0x00, 0x00, 0x82, 0x00, 0x00}), f));
  TEST_ASSERT_EQUAL_STRING("CALIBRATION_REQUIRED", faultName(f.code));

  AlarmTracker a;
  a.onText("STARTUP", 1000);
  a.format(buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("TXT_STARTUP", buf);
  TEST_ASSERT_TRUE(a.takeChanged());
  a.tick(1000 + AlarmTracker::kTextTimeoutMs + 1);  // sent once: gone after 5 s
  TEST_ASSERT_TRUE(a.takeChanged());
  TEST_ASSERT_FALSE(a.active());

  // alternating words, repeated every second: one stable set, no new change
  a.on83(0x80, 20000);
  a.onText("CALIBRN", 20000);
  a.onText("REQUIRD", 21000);
  a.takeChanged();
  for (uint32_t t = 22000; t < 30000; t += 1000) {
    a.on83(0x80, t);
    a.onText((t / 1000) % 2 ? "REQUIRD" : "CALIBRN", t);
    a.tick(t + 10);
  }
  TEST_ASSERT_FALSE(a.takeChanged());
  a.format(buf, sizeof buf);
  TEST_ASSERT_EQUAL_STRING("CALIBRATION_REQUIRED,TXT_CALIBRN,TXT_REQUIRD", buf);
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_uart_single_command_byte);
  RUN_TEST(test_uart_all_512_values_back_to_back);
  RUN_TEST(test_uart_all_values_with_jitter_40us);
  RUN_TEST(test_uart_baud_tolerance_plus_minus_3pct);
  RUN_TEST(test_uart_survives_micros_wraparound);
  RUN_TEST(test_uart_glitch_inside_bit_is_ignored);
  RUN_TEST(test_uart_40us_glitch_at_every_bit_middle);
  RUN_TEST(test_uart_spurious_start_then_real_char);
  RUN_TEST(test_uart_break_gives_framing_error_then_recovers);
  RUN_TEST(test_parser_single_84);
  RUN_TEST(test_parser_back_to_back_frames);
  RUN_TEST(test_parser_orphans_before_first_command_are_ignored);
  RUN_TEST(test_parser_truncated_by_new_command_byte);
  RUN_TEST(test_parser_abort_on_framing_error);
  RUN_TEST(test_parser_max_length_18);
  RUN_TEST(test_chain_edges_to_datagrams);
  RUN_TEST(test_decode84_example);
  RUN_TEST(test_decode84_modes);
  RUN_TEST(test_decode84_heading_formulas_table);
  RUN_TEST(test_real_x10_heading_half_degrees_equals_standby_course);
  RUN_TEST(test_decode84_course_half_degree_and_quadrant);
  RUN_TEST(test_decode84_rejects_bad_length_or_attribute);
  RUN_TEST(test_decode86_plus_one);
  RUN_TEST(test_decode86_all_known_codes_and_bad_complement);
  RUN_TEST(test_format_hex_and_decoded);
  RUN_TEST(test_real_84_standby_and_9C_agree);
  RUN_TEST(test_real_83_drive_stopped_decodes);
  RUN_TEST(test_real_x5_head_text_and_calibration_required);
  RUN_TEST(test_real_track_no_data_and_auto_tack);
  RUN_TEST(test_real_alarm_sequence_drive_stopped);
  RUN_TEST(test_alarm_83_code_00_clears_and_unknown_bits_are_raw);
  RUN_TEST(test_real_auto_engage_takes_current_heading);
  RUN_TEST(test_real_plus_minus_keys_move_course);
  RUN_TEST(test_real_startup_codes_and_ident);
  RUN_TEST(test_real_format_lines);
  RUN_TEST(test_real_95_and_87_on_disp_page);
  RUN_TEST(test_real_byte_stream_through_whole_chain);
  RUN_TEST(test_tx_build_key86_matches_captured_st6002);
  RUN_TEST(test_tx_frame_levels_decode_back);
  RUN_TEST(test_tx_guard_standby_always_allowed);
  RUN_TEST(test_tx_guard_refuses_when_not_armed_or_no_84);
  RUN_TEST(test_tx_guard_arm_expires_after_10_min);
  RUN_TEST(test_tx_guard_always_armed_keeps_other_rules);
  RUN_TEST(test_tx_guard_mode_rules);
  RUN_TEST(test_tx_guard_one_key_at_a_time_and_confirmation);
  RUN_TEST(test_tx_guard_mismatch_and_timeout);
  RUN_TEST(test_tx_guard_course_wraps_around_360);
  RUN_TEST(test_tx_guard_standby_and_auto_confirm_by_mode);
  RUN_TEST(test_tx_guard_limit_constant);
  RUN_TEST(test_tx_tack_keys);
  RUN_TEST(test_tx_standby_not_taken_is_detected_early);
  return UNITY_END();
}
