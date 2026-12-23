# SeaTalk Pilot: ESP32 Bluetooth remote for Raymarine SeaTalk 1 autopilots

An ESP32 board that connects to a Raymarine **SeaTalk 1** bus and acts as an autopilot head
(like an ST6002 control unit). From an Android phone it lets you:

- **read** the pilot state: mode (Standby / Auto), locked course, rudder angle, compass heading;
- **send** the keys **Auto, Standby, −1, +1, −10, +10** and **Auto Tack**, with confirmation from the pilot;
- **see the pilot alarms and the head's messages** (DRIVE STOPPED, NO DATA, CALIBRATION REQUIRED,
  STARTUP…) as a banner, with vibration and sound.

It speaks raw SeaTalk 1 (4800 baud, 9-bit characters, open-collector single wire). There is
no NMEA conversion and no extra hardware beyond two transistors and a few resistors.
It can run as the **only** head on the bus.

<p align="center">
  <img src="hardware/photos/05-final-board.jpg" alt="Finished board: LM2596 buck converter, ESP32-C3 SuperMini, read/write transistors and Standby button" width="300">
  &nbsp;
  <img src="hardware/photos/04-installed-on-course-computer.jpg" alt="Board wired to the SeaTalk terminals of the course computer" width="300">
  &nbsp;
  <img src="hardware/photos/06-android-app.png" alt="Android app connected to the module, pilot in Standby" width="180">
</p>

<p align="center"><img src="hardware/schematic.png" alt="Schematic" width="900"></p>

> [!WARNING]
> **This project controls a boat's steering.** It is an independent hobby project. It is
> provided as is, without any warranty (see [LICENSE](LICENSE)).
> - Do the first tests **at the dock**, with the pilot in Standby, and with someone able to take the helm at any time.
> - Never rely on it as your only way to disengage the autopilot. Keep the original head, or
>   another way to switch to Standby, within reach.
> - The protocol is reverse-engineered: check each command on **your** installation
>   before using it at sea (see [Commissioning on a new boat](#commissioning-on-a-new-boat)).
>
> Raymarine, SeaTalk, SmartPilot and ST6002 are trademarks of their respective owners. This
> project is not affiliated with or endorsed by Raymarine.

## Features

- Robust software UART receiver. Edges are timestamped in an interrupt, and each bit is decided
  by integrating over the central half of its window. Glitch tolerant, ±3 % baud tolerance.
- Datagram parser (9th bit = start of datagram, length = 3 + attribute nibble) and decoder
  for `83`, `84`, `86`, `9A`, `9C`, `87`, `90` and `95`.
- **Pilot alarms**: the `83` fault datagram, the `84` alarm bits and the text shown on the head
  (`9A`) are tracked, reported on change (`# ALARM ...`) and shown as a red banner in the app,
  with vibration and sound.
- Key transmission with **bit-by-bit read-back**: collisions are detected, and the frame is cut
  and retried after a random backoff.
- Safety rules in the firmware (not in the app). See [Safety model](#safety-model).
- **BLE Nordic UART Service** with passkey pairing. Up to 3 phones at the same time. Works with
  generic terminal apps (Serial Bluetooth Terminal, nRF Connect, Bluefruit Connect).
- **Physical Standby button** on the board, and a status LED.
- **Native Android app** (Kotlin, no third-party libraries). Its screen looks like a pilot head,
  AUTO and Auto Tack need a long press, it vibrates on confirmation or alert, and it has an English
  and a French UI.
- 51 firmware unit tests that run on the PC, including frames captured on a real bus. The app
  also has its own unit tests.

## What has been validated

Tested at the dock on several pilots: a SmartPilot course computer with ST6002 and ST2000 heads
(no drive unit), an X10 (compass, drive disconnected) and an X5 (drive connected).

| Item | Status |
|---|---|
| `84` mode bit (`Z & 2` = Auto), locked course (half degrees), rudder angle | ✅ validated by capture |
| `86 X1 YY yy` key codes 01 Auto, 02 Standby, 05 −1, 06 −10, 07 +1, 08 +10 | ✅ validated: sent by the ST6002, effect seen in `84` |
| Sender nibble `X = 4` for the ST6002 | ✅ validated |
| Transmitting those keys from the ESP32 (classic ESP32 and ESP32-C3) | ✅ all confirmed by the pilot |
| Transmitting Auto Tack from the ESP32 | ✅ confirmed on a SmartPilot (70°) and an X10 (90°) |
| All keys from the ESP32 on an X10 (drive disconnected) and an X5 (drive connected) | ✅ all confirmed |
| Display rounding: the ST heads round the half degree up (277.5 shows 278) | ✅ observed; the app does the same |
| Compass heading in `84` / `9C`, in half degrees: `(U&3)*180 + (VW&0x3F)*4 + ((U>>2)&3)` | ✅ validated on an X10: in Standby it equals the locked course in all 589 frames |
| Track key (03): `84` Z goes to Track, then back to Auto with SS `0x08` = NO DATA (no navigation data) | ✅ seen on the bus and on the head (read only) |
| Auto Tack keys 21 (−1 −10) and 22 (+1 +10): locked course turned by the pilot's tack angle | ✅ seen on the bus and on the head |
| `87 00 01` = response level 1, sent while Disp is held (head showed "RESPONSE 1") | ✅ validated |
| Codes 2E / 04 (Disp held / released?), `90`, `95` | ❓ seen, meaning not fully confirmed |
| `83 07 08` + `84` SS bit `0x80` = DRIVE STOPPED (ST2000 in Auto with no drive unit) | ✅ validated: head showed "DRIVE STOPPED" |
| `9A` = text shown on the head (A=00 … Z=19, 1A = space): "STARTUP", "CALIBRN" / "REQUIRD" on an X5, with `83` code `80` | ✅ validated; shown in the app |
| Other `83` codes, `84` M bits (off course, wind shift), SS bits other than 08 and 80 | ❓ from the Knauf reference, shown with `?` |
| Android app on a real phone (Android 14/15) | ✅ used for all the tests above |
| Other pilots (ST1000+/ST2000+ tiller pilots alone, ST4000, other course computers) | ❓ untested |

Decoded fields that are not validated are printed with a `?` (for example `IDENT?`).

## Hardware

### Photos

From the first breadboard test to the board installed on the boat (more in [`hardware/photos/`](hardware/photos/)):

| Breadboard prototype (classic ESP32) | Perfboard, ESP32-C3 SuperMini | Installed, conformal coated |
|---|---|---|
| <img src="hardware/photos/01-breadboard-prototype.jpg" width="260" alt="Breadboard prototype wired to the course computer"> | <img src="hardware/photos/03-perfboard-esp32c3.jpg" width="260" alt="Perfboard with LM2596, ESP32-C3 and Standby button"> | <img src="hardware/photos/04-installed-on-course-computer.jpg" width="260" alt="Board installed under the course computer"> |

The prototype is wired to the SeaTalk terminals of a SmartPilot course computer. On the final
board, the LM2596 module (left) makes 5.8 V from the SeaTalk 12 V, the ESP32-C3 sits bottom
right, the two transistors and the resistors of the read/write stages are top right, and the
metal push button is the physical **Standby**. The board is varnished and the wires are
strain-relieved with hot glue.

### Bill of materials

| Ref | Part | Role |
|---|---|---|
| U1 | ESP32-C3 SuperMini (or any ESP32 dev board) | MCU + BLE |
| U2 | LM2596 buck module, **set to 5.8 V before connecting** | 12 V → 5 V supply |
| D1 | 1N4007 (or any 1 A diode) | reverse-polarity protection, drops 5.8 V to about 5 V |
| Q1, Q2 | small NPN: BC547, 2N2222, 2N3904… | Q1 = read stage, Q2 = bus driver |
| R1 | 100 kΩ | DATA → Q1 base (high impedance, does not load the bus) |
| R2 | 22 kΩ | Q1 base → GND (keeps Q1 off when the bus is low) |
| R3 | 10 kΩ | GPIO4 pull-up to 3V3 |
| R4 | 1 kΩ | GPIO10 → Q2 base |
| R5 | 10 kΩ | Q2 base → GND (Q2 off during boot) |
| R6 | 10 kΩ | DATA pull-up to +12 V (the course computer's own pull-up is very weak) |
| R7 | 330 Ω | LED |
| SW | push button | Standby |
| J2 | 3-way terminal | SeaTalk: red = +12 V, yellow = DATA, shield = GND |

The schematic is in [`hardware/schematic.svg`](hardware/schematic.svg).

### How it works

- **Read**: when DATA is high (~12 V), Q1 conducts and GPIO4 reads 0. When DATA is low, R2 keeps Q1
  off and R3 pulls GPIO4 to 3.3 V. The signal is inverted (`STK_RX_INVERTED=1`), and the GPIO
  never sees more than 3.3 V.
- **Write**: GPIO10 high turns Q2 on, which pulls DATA to 0 V. Like every SeaTalk
  device, the board can only pull the line *low*. The pull-ups bring it back high.
- **Ground**: all grounds must be common (SeaTalk shield, LM2596 IN−/OUT−, ESP32 GND). A poor
  ground connection was the cause of every intermittent error during development.

### Pinout

| Function | ESP32-C3 SuperMini (`env:c3`) | Classic ESP32 (`env:esp32`) |
|---|---|---|
| RX (Q1 collector) | GPIO4 | GPIO21 |
| TX (to R4) | GPIO10 | GPIO32 |
| Standby button (to GND) | GPIO3 | GPIO27 |
| LED (through R7) | GPIO1 | GPIO33 |

On the C3, avoid GPIO2/8/9 (strapping), GPIO18/19 (USB) and GPIO20/21 (UART0 boot log). GPIO4 to 7
are not suitable for TX: their reset pull-up could turn Q2 on during boot.

## Firmware

### Option 1: prebuilt binary (no tools to install)

Each [release](../../releases) includes `firmware-esp32c3.bin` (ESP32-C3 SuperMini) and
`firmware-esp32.bin` (classic ESP32). Each one is a single image to flash at **offset 0x0**,
for example from Chrome or Edge with [esptool-js](https://espressif.github.io/esptool-js/), or with:

```bash
esptool.py write_flash 0x0 firmware-esp32c3.bin
```

Then **set your own PIN** over USB (see below).

### Option 2: build from source

Requires [PlatformIO](https://platformio.org/) (CLI or the VS Code extension).

```bash
pio test -e native                      # unit tests on the PC (needs a host g++)
pio run -e c3 -t upload                 # build and flash the ESP32-C3 SuperMini
pio run -e esp32 -t upload              # or a classic ESP32 board
pio run -e c3_readonly -t upload        # read-only firmware (no transmit code)
pio device monitor                      # USB serial console, 115200 baud
```

### Set your BLE PIN

The default PIN is `123456`, and the firmware prints a warning at boot while it is in use.
A BLE PIN has **6 digits** (Bluetooth limit). There are two ways to change it:

- **Over USB, with any firmware**, including the prebuilt one. Open the serial console
  (115200 baud) and type `!PIN 482915` then Enter. The PIN is stored in flash, and survives
  reboots and firmware updates. `!PIN` alone shows the current PIN. This command is refused
  over Bluetooth. Changing the PIN forgets every paired phone: remove the board from the phone's
  Bluetooth settings, then pair again.
- **At build time**: create `local.ini` next to `platformio.ini` (this file is git-ignored). A
  PIN stored with `!PIN` takes precedence over it.

  ```ini
  [stk]
  ble_passkey = 482915
  ble_name = SeaTalk-Pilot
  ```

Anyone within Bluetooth range can *read* the status lines. Only a phone paired with the PIN can
*send* commands.

### Build options (`build_flags`)

| Flag | Default | Meaning |
|---|---|---|
| `STK_TX_ENABLED` | 1 | 0 = no transmit code at all (pure sniffer) |
| `STK_ARM_REQUIRED` | 0 | 0 = always armed, like an ST head. 1 = `!ARM` needed (valid 10 min), and disarmed when a phone disconnects |
| `STK_TX_SENDER_X` | 4 | sender nibble in `86 X1 YY yy` (4 = ST6002) |
| `STK_RX_INVERTED` | 1 | 1 = NPN read stage, 0 = plain resistor divider |
| `STK_BLE` | 1 | 0 = USB only |

### Console (USB or BLE)

Single-letter commands, no Enter needed: `r` raw bytes on/off, `d` decoding on/off,
`p` filter 83/84/86/95/9A only, `s` statistics, `e` dump the next 200 edge timings, `h` help.

Pilot commands: type `!` + word + Enter.

| Command | Effect |
|---|---|
| `!STBY` | Standby, **always** accepted |
| `!AUTO` | Auto (only from Standby) |
| `!+1` `!-1` `!+10` `!-10` | change the locked course (only in Auto) |
| `!TACKPORT` / `!TACKSTBD` | Auto Tack: the same frames as −1/−10 or +1/+10 pressed together on the head (`86 41 21 DE` / `86 41 22 DD`); the pilot turns the course by its own tack angle (70° or 90° on the tested pilots). Only in Auto |
| `!STATUS` | transmitter and pilot state |
| `!ARM` / `!DISARM` | only with `STK_ARM_REQUIRED=1` |

Output lines:

```
P AUTO 41 19 -2 1 -                             status after each 84: mode, course×2, heading, rudder, armed, alarms
P AUTO 59 359 9 1 DRIVE_STOPPED,AUTO_REL?       same, with alarms (? = meaning not confirmed)
R 15234 84* 86 09 29 42 00 09 00 08            raw bytes, * = 9th bit (datagram start)
D 15234 84 PILOT mode=AUTO course=20.5 heading=19.0 rudder=+9 | Z=42 ...
D 16010 86 KEY X=4 (ST6002) code=07 (+1) complement=OK
# TX sent 86 41 07 F8 (+1), echo OK, max lateness 6us, expected course 21.5
# TX CONFIRMED +1: mode=AUTO course=21.5
# ALARM DRIVE_STOPPED,AUTO_REL? (83=08 M=00 SS=80)   on change; "# ALARM cleared" when gone
X 16100 truncated (3/9 bytes): 84* 66 A0       interrupted datagram
S chars=... framing_err=... datagrams=...      statistics (every 60 s and on "s")
```

## Safety model

The rules are enforced in the firmware ([`lib/seatalk/src/seatalk_tx.h`](lib/seatalk/src/seatalk_tx.h)),
whatever the client (app, terminal, USB):

- **Standby is always accepted**: it needs no arming, no recent data and no delay. It is retried up
  to 10 times if the frame collides. If the pilot does not apply it (an `84` still in Auto 300 ms or more after
  sending), it is **sent again automatically, up to 3 times**; after that the app raises a loud alert.
  This happened once on the real bus: a correctly echoed Standby was ignored, the next one worked. The physical button sends Standby too.
- The other keys need an `84` from the pilot received less than 2 s ago, so the pilot state is known.
- **Auto** only from Standby. **±1 / ±10** only in Auto. At most 30° of change per command.
- **Auto Tack** only in Auto. The pilot turns by its own tack angle (70° on a SmartPilot/ST2000,
  90° on an X10 and an X5), so the confirmation accepts a change of 40° to 130° in the right direction
  (`KeyGuard::kTackMinDeg` / `kTackMaxDeg`). Long press in the app.
- **One key at a time**: at least 1 s between keys, and the previous key must be confirmed
  (or have failed) first.
- **Confirmation**: the next `84` must show the expected effect within 2.5 s: the course moved
  by exactly ±N, a tack of 40–130° in the right direction, or the expected mode. Otherwise an
  `ALERT` is raised (message, long LED flash, vibration and sound in the app). Apart from Standby
  (see above), keys are **never** resent automatically after they reach the bus.
- **Transmission**: the board waits for at least 3 ms of bus silence before sending. Each bit is
  read back three times in its middle. On a mismatch, or on an edge more than 40 µs late (BLE
  interrupts on the single-core C3), the line is released at once and the frame is retried after
  a random 10 to 50 ms. A cut frame is ignored by the course computer, so a retry can never apply
  a key twice. If the bus never goes free for 1.5 s, the key is dropped.
- **Read-only build**: `pio run -e c3_readonly` removes all transmit code (the TX pin stays low).

## Android app

`android/` holds a small native app (Kotlin, minSdk 26 / Android 8). It needs no Google services
and no third-party library.

<p align="center"><img src="hardware/photos/06-android-app.png" alt="Android app (French UI) connected to the module, pilot in Standby, heading 280°" width="300"></p>

- It finds the board by its BLE service UUID and remembers it.
- It shows mode, course, heading and rudder, and greys out the keys the firmware would refuse.
- **AUTO and the two Auto Tack keys need a long press.** STANDBY is always active.
- Pilot alarms and the head's messages appear in a red banner, with vibration and a beep
  repeated every 15 s (tap the banner to mute the sound). Course and heading are shown in whole
  degrees, rounded half up like the ST heads.
- It shows each command's result (sent, confirmed, alert, refused, failed) with distinct vibrations.
  A log panel displays the raw messages.

**Install**: download `SeaTalkPilot.apk` from the latest [release](../../releases) on the phone,
open it, and allow installing from this source. Newer releases install over the previous one
and keep your settings. The first time you send a command, Android asks for the board's PIN.

**Build** (JDK 17 and the Android SDK are required; Android Studio provides both):

```bash
cd android
./gradlew testDebugUnitTest assembleRelease
# APK: android/app/build/outputs/apk/release/SeaTalkPilot-release.apk
```

Android only updates an app with an APK signed by the **same key**. Release APKs are signed with
`android/release.jks` (passwords in `android/keystore.properties`). Both files are git-ignored
and must be backed up. Without them, the build falls back to your local debug key. An APK
built that way cannot update a release install, and vice versa: uninstall first.

## Continuous integration and releases

On every push, GitHub Actions ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) runs the
firmware and app unit tests, builds both firmwares and the APK, and keeps them for 90 days as
*Artifacts* on the run page (**Actions** tab).

Pushing a tag publishes a **Release** with always the same file names:

```bash
git tag v1.0 && git push origin v1.0
# -> Releases: SeaTalkPilot.apk, firmware-esp32c3.bin, firmware-esp32.bin
```

For the APK to be signed with the release key in CI, add these repository secrets
(Settings → Secrets and variables → Actions): `SIGNING_KEYSTORE_BASE64` (output of
`base64 -w0 android/release.jks`), `SIGNING_STORE_PASSWORD`, `SIGNING_KEY_ALIAS`,
`SIGNING_KEY_PASSWORD`.

## Commissioning on a new boat

The decoding of `84` and `86` is standard across SeaTalk 1 pilots and was checked on several
course computers, but each installation can differ (tack angle, sender `X`, extra heads). On a
new boat:

1. Flash the **read-only** firmware (`pio run -e c3_readonly -t upload`) and connect the board. Check in the console that `P` lines
   arrive and that mode, course and rudder match the pilot head.
2. Press keys on the existing head and check the `86 KEY X=…` lines. If the head is not an ST6002,
   note its `X` and set `STK_TX_SENDER_X` if needed.
3. At the dock, pilot in Standby, someone at the helm: flash the normal firmware (`-e c3`). Send `!AUTO`, then `!STBY`, then
   each ±1/±10 key and both tacks, and check that each one is **CONFIRMED**.
4. Check that the physical button and the original head can always switch to Standby.

## Protocol notes

- Physical layer: one open-collector wire, idle high (about 10–12 V), 4800 baud, 11-bit characters:
  start, 8 data bits LSB first, a 9th "command" bit that is set only on the first byte of a
  datagram, and stop. Datagram length = 3 + (attribute & 0x0F).
- Why not the hardware UART with 9-bit parity tricks? On the ESP32, parity errors are reported
  by interrupt with no flag per byte, so you cannot tell which byte started a datagram. Edge
  timestamping gives an exact 9th bit, and the decoder can be unit tested on a PC.
- `84 U6 VW XY 0Z 0M RR SS TT`: locked course = `((VW >> 6) & 3) * 180 + XY` half degrees.
  Mode `Z`: bit 1 = Auto. `RR` = signed rudder angle, positive = starboard.
- Compass heading (`84`, `9C`) in half degrees: `(U & 3) * 180 + (VW & 0x3F) * 4 + ((U >> 2) & 3)`.
- `86 X1 YY yy`: key press. `yy = ~YY`. `X` = sender (4 for the ST6002 and the ST2000 head).
- `83 07 XX …`: course computer fault, repeated every second (`08` drive stopped, `80` calibration
  required). It simply stops when the fault is gone.
- `9A 08 1A c1 … c7 1A`: the text shown on the head, one byte per letter (A = `00` … Z = `19`,
  `1A` = space), e.g. `STARTUP`.

The main reference is Thomas Knauf's
[SeaTalk Technical Reference](http://www.thomasknauf.de/seatalk.htm). Every field this project
relies on was checked against captures (see the `test_real_*` tests).

## Repository layout

```
src/main.cpp                    ESP32 firmware: edge ISR, TX engine, console, button/LED
src/ble_link.*                  BLE Nordic UART Service (NimBLE)
lib/seatalk/src/                hardware-independent code, unit tested on the PC
  soft_uart_decoder.*           timestamped edges -> 9-bit characters
  seatalk_parser.*              characters -> datagrams
  seatalk_decode.*              datagram decoding and text formatting
  seatalk_alarms.*              pilot alarm tracking (83 faults, 84 M/SS bits, 9A head text)
  seatalk_tx.*                  86 frame building, bit levels, KeyGuard safety rules
test/test_seatalk/              Unity tests (pio test -e native)
android/                        Android app (Kotlin)
scripts/merge_firmware.py       builds the single-file firmware image (offset 0x0)
hardware/schematic.svg          circuit diagram
hardware/photos/                build photos and app screenshot
```

## Known limitations / ideas

- Track, Disp and the wind vane mode are not sent on purpose: Track needs navigation data and can
  turn the boat towards a waypoint at once, and holding Disp opens the pilot's setup pages.
- Some datagrams seen on the bus are not decoded yet (`01`, `96`, `A4`, `AE`, `90 10 05`), nor
  are digits in the `9A` text.
- Possible features: learn `X` automatically from the existing head, and add a guided `!TEST`
  commissioning command.

## License

[MIT](LICENSE)
