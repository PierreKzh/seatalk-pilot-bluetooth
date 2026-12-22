#include "seatalk_alarms.h"

#include <stdio.h>
#include <string.h>

#include "seatalk_decode.h"

namespace seatalk {

void AlarmTracker::on84(uint8_t m_byte, uint8_t ss, uint32_t now_ms) {
  m_ = m_byte;
  ss_ = ss;
  p84_on_ = true;
  p84_ms_ = now_ms;
  update();
}

void AlarmTracker::on83(uint8_t code, uint32_t now_ms) {
  fault_ = code;
  fault_on_ = true;
  fault_ms_ = now_ms;
  update();
}

void AlarmTracker::onText(const char* word, uint32_t now_ms) {
  if (!word || !word[0]) return;
  Text* slot = nullptr;
  for (auto& t : texts_)
    if (t.on && strncmp(t.w, word, sizeof t.w - 1) == 0) slot = &t;
  if (!slot) {
    for (auto& t : texts_)
      if (!t.on) {
        slot = &t;
        break;
      }
  }
  if (!slot) {  // replace the oldest
    slot = &texts_[0];
    for (auto& t : texts_)
      if (static_cast<int32_t>(t.ms - slot->ms) < 0) slot = &t;
  }
  if (!slot->on || strncmp(slot->w, word, sizeof slot->w - 1) != 0) {
    size_t i = 0;
    for (; word[i] && i + 1 < sizeof slot->w; ++i) {
      const char c = word[i];
      slot->w[i] = (c >= 'A' && c <= 'Z') ? c : '_';  // one token, no spaces
    }
    slot->w[i] = '\0';
  }
  slot->on = true;
  slot->ms = now_ms;
  update();
}

void AlarmTracker::tick(uint32_t now_ms) {
  for (auto& t : texts_)
    if (t.on && now_ms - t.ms > kTextTimeoutMs) t.on = false;
  if (fault_on_ && now_ms - fault_ms_ > kTimeoutMs) fault_on_ = false;
  if (p84_on_ && now_ms - p84_ms_ > kTimeoutMs) p84_on_ = false;
  update();
}

void AlarmTracker::update() {
  uint32_t key = (static_cast<uint32_t>(fault()) << 16) | (static_cast<uint32_t>(mBits()) << 8) | ssBits();
  for (const auto& t : texts_) {
    if (!t.on) continue;
    uint32_t h = 2166136261u;  // FNV-1a of the word
    for (const char* c = t.w; *c; ++c) h = (h ^ static_cast<uint8_t>(*c)) * 16777619u;
    key ^= h | 0x01000000u;
  }
  if (key != key_) {
    key_ = key;
    changed_ = true;
  }
}

bool AlarmTracker::takeChanged() {
  const bool c = changed_;
  changed_ = false;
  return c;
}

size_t AlarmTracker::format(char* out, size_t n) const {
  if (n == 0) return 0;
  size_t pos = 0;
  out[0] = '\0';
  const uint8_t f = fault();

  const char* tokens[12];
  char raw[3][12];
  int count = 0;
  if (f) {
    const char* name = faultName(f);
    if (name) {
      tokens[count++] = name;
    } else {
      snprintf(raw[0], sizeof raw[0], "FAULT_%02X?", f);
      tokens[count++] = raw[0];
    }
  }
  const uint8_t m = mBits();
  if (m & 0x04) tokens[count++] = "OFF_COURSE?";
  if (m & 0x08) tokens[count++] = "WIND_SHIFT?";
  if (m & ~0x0C) {
    snprintf(raw[1], sizeof raw[1], "M_%02X?", m & ~0x0C & 0xFF);
    tokens[count++] = raw[1];
  }
  const uint8_t ss = ssBits();
  if (ss & 0x08) tokens[count++] = "NO_DATA";
  if (ss & 0x10) tokens[count++] = "LARGE_XTE?";
  if (ss & 0x80) tokens[count++] = "AUTO_REL?";
  if (ss & ~0x98 & 0xFF) {
    snprintf(raw[2], sizeof raw[2], "SS_%02X?", ss & ~0x98 & 0xFF);
    tokens[count++] = raw[2];
  }

  char txt[kMaxTexts][16];
  for (int i = 0; i < kMaxTexts; ++i) {
    if (!texts_[i].on || count >= 12) continue;
    snprintf(txt[i], sizeof txt[i], "TXT_%s", texts_[i].w);
    tokens[count++] = txt[i];
  }

  if (count == 0) {
    snprintf(out, n, "-");
    return n > 1 ? 1 : 0;
  }
  for (int i = 0; i < count; ++i) {
    if (pos + 1 >= n) break;
    const int r = snprintf(out + pos, n - pos, i ? ",%s" : "%s", tokens[i]);
    if (r < 0) break;
    pos += static_cast<size_t>(r);
    if (pos >= n) pos = n - 1;
  }
  return pos;
}

}  // namespace seatalk
