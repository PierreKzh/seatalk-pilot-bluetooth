#include "seatalk_decode.h"

#include <stdio.h>

namespace seatalk {

namespace {

// snprintf that advances through the buffer and never overflows.
struct Writer {
  char* out;
  size_t n;
  size_t pos = 0;

  Writer(char* o, size_t cap) : out(o), n(cap) {
    if (n) out[0] = '\0';
  }

  template <typename... Args>
  void put(const char* fmt, Args... args) {
    if (pos + 1 >= n) return;
    const int r = snprintf(out + pos, n - pos, fmt, args...);
    if (r < 0) return;
    pos += static_cast<size_t>(r);
    if (pos >= n) pos = n - 1;
  }
  void put(const char* s) { put("%s", s); }
};

}  // namespace

static uint16_t headingX2(uint8_t u, uint8_t vw) {
  return static_cast<uint16_t>((u & 0x3) * 180 + (vw & 0x3F) * 4 + ((u >> 2) & 0x3));
}

bool decode84(const Datagram& d, Pilot84& p) {
  if (d.len != 9 || (d.b[0] != 0x84 && d.b[0] != 0x95) || (d.b[1] & 0x0F) != 0x06) return false;
  p.setting_page = d.b[0] == 0x95;
  const uint8_t u = d.b[1] >> 4;
  const uint8_t vw = d.b[2];
  p.u = u;
  p.vw = vw;
  p.heading_x2 = headingX2(u, vw);
  p.heading = static_cast<uint16_t>(p.heading_x2 / 2);
  p.course_x2 = static_cast<uint16_t>(((vw >> 6) & 0x3) * 180 + d.b[3]);
  p.z_byte = d.b[4];
  p.mode_z = d.b[4] & 0x0F;
  p.m_byte = d.b[5];
  p.rudder = static_cast<int8_t>(d.b[6]);
  p.ss = d.b[7];
  p.tt = d.b[8];
  return true;
}

bool decode86(const Datagram& d, Key86& k) {
  if (d.len != 4 || d.b[0] != 0x86 || (d.b[1] & 0x0F) != 0x01) return false;
  k.sender_x = d.b[1] >> 4;
  k.code = d.b[2];
  k.complement = d.b[3];
  k.complement_ok = static_cast<uint8_t>(d.b[2] + d.b[3]) == 0xFF;
  return true;
}

bool decode9C(const Datagram& d, Heading9C& h) {
  if (d.len != 4 || d.b[0] != 0x9C || (d.b[1] & 0x0F) != 0x01) return false;
  h.u = d.b[1] >> 4;
  h.vw = d.b[2];
  h.heading_x2 = headingX2(h.u, h.vw);
  h.heading = static_cast<uint16_t>(h.heading_x2 / 2);
  h.rudder = static_cast<int8_t>(d.b[3]);
  return true;
}

bool decode87(const Datagram& d, Response87& r) {
  if (d.len != 3 || d.b[0] != 0x87 || d.b[1] != 0x00) return false;
  r.level = d.b[2];
  return true;
}

bool decode90(const Datagram& d, Ident90& i) {
  if (d.len != 3 || d.b[0] != 0x90 || d.b[1] != 0x00) return false;
  i.id = d.b[2];
  return true;
}

bool decode83(const Datagram& d, Fault83& f) {
  if (d.len != 10 || d.b[0] != 0x83 || d.b[1] != 0x07) return false;
  f.code = d.b[2];
  return true;
}

bool decode9A(const Datagram& d, char* text, size_t n) {
  if (n == 0) return false;
  text[0] = '\0';
  if (d.len < 3 || d.b[0] != 0x9A || d.len != 3 + (d.b[1] & 0x0F)) return false;
  size_t pos = 0;
  for (uint8_t i = 2; i < d.len && pos + 1 < n; ++i) {
    const uint8_t c = d.b[i];
    text[pos++] = c < 26 ? static_cast<char>('A' + c) : (c == 0x1A ? ' ' : '?');
  }
  text[pos] = '\0';
  // trim
  size_t start = 0;
  while (text[start] == ' ') start++;
  size_t end = pos;
  while (end > start && text[end - 1] == ' ') end--;
  size_t k = 0;
  for (size_t i = start; i < end; ++i) text[k++] = text[i];
  text[k] = '\0';
  return true;
}

const char* faultName(uint8_t code) {
  switch (code) {
    case 0x80: return "CALIBRATION_REQUIRED";  // X5: head showed "CALIBRN" / "REQUIRD"
    case 0x08: return "DRIVE_STOPPED";    // VALIDATED (head showed "DRIVE STOPPED")
    case 0x01: return "AUTO_REL_ERROR?";  // Knauf only
    default: return nullptr;
  }
}

bool pilotIsAuto(uint8_t mode_z) { return (mode_z & 0x2) != 0; }

const char* pilotModeName(uint8_t z) {
  if (!(z & 0x2)) return "STANDBY";
  if (z & 0x8) return "TRACK";
  if (z & 0x4) return "WIND";
  return "AUTO";
}

const char* keyName(uint8_t code) {
  // Codes from the Knauf reference and from captures. 2E is repeated about once per second
  // while Disp is held (the pilot answers 87 and sends 95), 04 follows on release: names
  // kept with "?" until confirmed key by key.
  switch (code) {
    case 0x01: return "Auto";
    case 0x02: return "Standby";
    case 0x03: return "Track";
    case 0x04: return "Disp released";
    case 0x21: return "Tack port -1-10";
    case 0x22: return "Tack stbd +1+10";
    case 0x2E: return "Disp held";
    case 0x05: return "-1";
    case 0x06: return "-10";
    case 0x07: return "+1";
    case 0x08: return "+10";
    default: return nullptr;
  }
}

bool keyValidated(uint8_t code) {
  // Each code was captured from a real head and its effect seen in the following 84.
  // 03: Z went 42 -> 4A (Track), then back to Auto with SS=08 ("NO DATA" on the head).
  // 21 / 22: the head showed "AUTO TACK", locked course -70 / +70 degrees.
  switch (code) {
    case 0x01: case 0x02: case 0x03: case 0x05: case 0x06: case 0x07: case 0x08: case 0x21: case 0x22:
      return true;
    default:
      return false;
  }
}

const char* senderName(uint8_t x) {
  switch (x) {
    case 0x4: return "ST6002";  // seen in real captures
    default: return nullptr;
  }
}

size_t formatHex(const Datagram& d, char* out, size_t n) {
  Writer w(out, n);
  for (uint8_t i = 0; i < d.len; ++i) w.put(i == 0 ? "%02X*" : " %02X", d.b[i]);
  return w.pos;
}

size_t formatDecoded(const Datagram& d, char* out, size_t n) {
  Writer w(out, n);
  Pilot84 p;
  Key86 k;
  Heading9C h;
  Ident90 id;
  Response87 r;
  Fault83 f;
  char txt[20];
  if (decode9A(d, txt, sizeof txt)) {
    w.put("9A TEXT \"%s\"", txt);
    return w.pos;
  }
  if (decode83(d, f)) {
    const char* name = faultName(f.code);
    w.put("83 FAULT code=%02X (%s)", f.code, f.code == 0 ? "none" : (name ? name : "unknown"));
    return w.pos;
  }
  if (decode84(d, p)) {
    w.put("%s mode=%s course=%u.%u heading=%u.%u", p.setting_page ? "95 PILOT(setup page?)" : "84 PILOT",
          pilotModeName(p.mode_z), p.course_x2 / 2, (p.course_x2 & 1) ? 5 : 0, p.heading_x2 / 2,
          (p.heading_x2 & 1) ? 5 : 0);
    w.put(" rudder=%+d | Z=%02X M=%02X SS=%02X TT=%02X U=%X VW=%02X", static_cast<int>(p.rudder), p.z_byte,
          p.m_byte, p.ss, p.tt, p.u, p.vw);
    return w.pos;
  }
  if (decode86(d, k)) {
    const char* name = keyName(k.code);
    const char* sender = senderName(k.sender_x);
    w.put("86 KEY X=%u", k.sender_x);
    if (sender) w.put(" (%s)", sender);
    w.put(" code=%02X ", k.code);
    if (name) {
      w.put("(%s%s)", name, keyValidated(k.code) ? "" : "?");
    } else {
      w.put("(unknown)");
    }
    w.put(" complement=");
    if (k.complement_ok) {
      w.put("OK");
    } else {
      w.put("BAD(%02X)", k.complement);
    }
    return w.pos;
  }
  if (decode9C(d, h)) {
    w.put("9C HEADING heading=%u.%u rudder=%+d | U=%X VW=%02X", h.heading_x2 / 2, (h.heading_x2 & 1) ? 5 : 0,
          static_cast<int>(h.rudder), h.u, h.vw);
    return w.pos;
  }
  if (decode87(d, r)) {
    w.put("87 RESPONSE level=%02X", r.level);
    return w.pos;
  }
  if (decode90(d, id)) {
    w.put("90 IDENT? device=%02X", id.id);
    return w.pos;
  }
  return 0;
}

}  // namespace seatalk
