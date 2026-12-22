#pragma once
// Decoding of autopilot datagrams (reference: Thomas Knauf, SeaTalk Technical Reference).
//
// Validation status against real bus captures (SmartPilot course computer + ST6002 head):
//   VALIDATED      84: mode (Z&2), locked course (half degrees), rudder; 86: X=4 for the
//                  ST6002, Auto/Standby/+1/-1/+10/-10 codes and their effect on the course.
//   VALIDATED      compass heading in half degrees (X10 with a compass, see Pilot84).
//   NOT VALIDATED  Track (03) as a command,
//                  2E and 04 codes (sent by the ST6002 at power-up); meaning of 90.
//   VALIDATED      83 code 08 = DRIVE STOPPED (see Fault83).
// In the text output, every field that is not validated is followed by "?".

#include <stddef.h>
#include <stdint.h>

#include "seatalk_parser.h"

namespace seatalk {

// 84 U6 VW XY 0Z 0M RR SS TT
// 95 U6 VW XY 0Z 0M RR SS TT: same layout, sent instead of 84 while a setup page is shown
// on the head (seen in captures; exact role per Knauf: NOT VALIDATED).
struct Pilot84 {
  bool setting_page;    // true if the datagram is a 95
  uint8_t u;            // high nibble of byte 1 (raw)
  uint8_t vw;           // byte 2 (raw)
  // Compass heading in HALF degrees: (U&3)*180 + (VW&0x3F)*4 + ((U>>2)&3)
  // The two high bits of U add half a degree each (bit 3 = 1°, bit 2 = 0.5°): Knauf's two
  // formulas (bit count, or bit 3 only) are roundings of this, and his "turning direction" bit
  // does not exist here.
  // VALIDATED 2026-12-22 on an X10 with a working compass: in Standby the pilot copies its
  // heading into the locked course, and heading_x2 == course_x2 in all 589 Standby frames
  // (U = 3, 7, B, F: 356.0, 356.5, 357.0, 357.5...).
  uint16_t heading_x2;
  uint16_t heading;     // whole degrees, rounded down (heading_x2 / 2)
  uint16_t course_x2;   // locked course in half degrees: ((VW>>6)&3)*180 + XY (VALIDATED)
  uint8_t z_byte;       // full byte 4: high nibble seen as 4 (unknown role)
  uint8_t mode_z;       // Z = z_byte & 0x0F: 0 standby, &2 auto (VALIDATED), &4 wind, &8 track
  uint8_t m_byte;       // full byte 5; M = m_byte & 0x0F: alarms per Knauf
  int8_t rudder;        // RR: signed rudder angle, positive = starboard (matches the 9C)
  uint8_t ss;
  uint8_t tt;
};

// 86 X1 YY yy
struct Key86 {
  uint8_t sender_x;     // X: sender (4 = ST6002, VALIDATED)
  uint8_t code;         // YY
  uint8_t complement;   // yy
  bool complement_ok;   // YY + yy == 0xFF
};

// 9C U1 VW RR: compass heading and rudder, sent by the course computer
struct Heading9C {
  uint8_t u;
  uint8_t vw;
  uint16_t heading_x2;  // half degrees, same formula as the 84 (VALIDATED)
  uint16_t heading;     // whole degrees, rounded down
  int8_t rudder;        // consistent with the 84 (VALIDATED by agreement)
};

// 87 00 0X: response level. VALIDATED: 87 00 01 while the head showed "RESPONSE 1" (Disp held).
struct Response87 {
  uint8_t level;
};

// 83 07 XX 00 00 00 00 80 00 00: course computer fault, repeated about once per second
// while the fault lasts. Per Knauf: XX = 00 no fault (after clearing, and once at power-up),
// 01 auto release error, 08 drive stopped.
// VALIDATED: XX = 08 seen while the head showed "DRIVE STOPPED" (pilot in AUTO with no drive
// unit connected), together with SS = 80 in the 84. Other codes: NOT VALIDATED.
struct Fault83 {
  uint8_t code;  // XX
};

// 9A 08 1A c1..c7 1A: text shown on the head, one byte per character, A=00 .. Z=19 and
// 1A = space. VALIDATED 2026-12-22 on an X5: "STARTUP" (when Auto was refused at power-up),
// then "CALIBRN" / "REQUIRD" alternating, exactly what the head displayed. Other codes
// (digits?) are not known yet and are shown as '?'.
bool decode9A(const Datagram& d, char* text, size_t n);  // trimmed, zero-terminated

// 90 00 XX: device identification per Knauf (NOT VALIDATED). Seen: XX = 03 and 05.
struct Ident90 {
  uint8_t id;
};

bool decode84(const Datagram& d, Pilot84& out);  // accepts 84 and 95
bool decode86(const Datagram& d, Key86& out);
bool decode9C(const Datagram& d, Heading9C& out);
bool decode87(const Datagram& d, Response87& out);
bool decode90(const Datagram& d, Ident90& out);
bool decode83(const Datagram& d, Fault83& out);

bool pilotIsAuto(uint8_t mode_z);           // Z & 2
const char* pilotModeName(uint8_t mode_z);  // STANDBY / AUTO / WIND / TRACK
const char* keyName(uint8_t code);          // nullptr if the code is unknown
bool keyValidated(uint8_t code);            // code seen in captures AND its effect observed
const char* senderName(uint8_t x);          // nullptr if the sender is unknown
// Alarm token of an 83 fault code ("DRIVE_STOPPED"; "?" suffix when not validated),
// nullptr for 00 (no fault) and unknown codes.
const char* faultName(uint8_t code);

// Both functions write a zero-terminated string and return its length.
// "84* 66 A0 8C ..." (* = 9th bit set, first byte only)
size_t formatHex(const Datagram& d, char* out, size_t n);
// Readable text for 83 / 84 / 95 / 86 / 87 / 9A / 9C / 90; returns 0 (and out = "") otherwise.
size_t formatDecoded(const Datagram& d, char* out, size_t n);

}  // namespace seatalk
