# MAVLink on Arduino UNO Q (STM32U585 + Zephyr RTOS)

[![CI](https://github.com/parall3led/mavlink-arduino-unoq/actions/workflows/ci.yml/badge.svg)](https://github.com/parall3led/mavlink-arduino-unoq/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

> 🚀 **[Live browser demo](https://parall3led.github.io/mavlink-wasm-demo/)** — this
> repo's `include/mavlink_v2.hpp`, compiled to WebAssembly, decoding a
> pre-recorded flight stream in your browser.

Bidirectional **MAVLink v2** heartbeat / ping-pong between an STM32U585
MCU running Zephyr RTOS and a host program over TCP — the same autopilot ↔
ground-station link pattern used by PX4 and ArduPilot UAS stacks.

All protocol logic is hand-rolled C++ — no MAVLink C library. The encode /
decode is header-only in [`include/mavlink_v2.hpp`](include/mavlink_v2.hpp) and
the sketch uses byte-for-byte the same X.25 CRC with `CRC_EXTRA`. Unit tests
cover reference CRC vectors, pack/parse round-trips for all three messages,
CRC-corruption rejection, signed-frame rejection, pack-overflow handling,
noise resync, and back-to-back frames.

## Board

**Arduino UNO Q** — Qualcomm QCM2290 (Linux) + STM32U585 (Zephyr RTOS co-processor).
The sketch runs on the STM32 as an LLEXT compiled with **static linking**; the
host program runs on the Mac and reaches the board over ADB-forwarded TCP.

## Layout

| Path | What it is |
| --- | --- |
| `include/mavlink_v2.hpp` | Header-only MAVLink v2 encode/decode (CRC, packer, state-machine parser) — shared by host + tests |
| `mavlink_ping_host.cpp` | Host program: TCP client, sends PINGs, measures RTT |
| `tests/test_mavlink_v2.cpp` | Unit tests: CRC reference vectors, pack/parse round-trip, corruption rejection, resync |
| `Makefile` | `make all` builds host + tests; `make test` runs them |
| `mavlink_pingpong/mavlink_pingpong.ino` | Zephyr sketch: packet builder, X.25 CRC, state-machine parser, heartbeat + ping-pong |
| `mavlink_pingpong/mavlink_types.h` | Enums / structs split out to dodge an Arduino preprocessor bug (see "Gotchas") |
| `mavlink_pingpong/bmi10880.h` | BMI088 IMU driver (I²C — filename is a holdover, part is BMI088) |
| `mavlink_pingpong/led_matrix.h` | Onboard 12×8 LED-matrix driver |
| `mavlink_arduino.ino` | Original Arduino-style reference node |
| `mavlink_arduino_emulator.py` | Pure-Python TCP emulator of the sketch (no hardware needed) |
| `SANDBOX_GUIDE.md` | How to use the Python emulator with QGroundControl / pymavlink |
| `test_i2c_scan/` `test_imu/` `test_matrix/` | Zephyr bring-up sketches for peripherals |

## Build & flash

```bash
# Compile — MUST use static linking (dynamic mode has all UART symbols NULL)
arduino-cli compile -b arduino:zephyr:unoq:link_mode=static,wait_linux_boot=no \
  mavlink_pingpong/

# Flash via ADB/OpenOCD (adjust port to match your Mac)
arduino-cli upload -b arduino:zephyr:unoq -p /dev/cu.usbmodem* \
  mavlink_pingpong/
```

Host + tests:

```bash
make all      # builds build/mavlink_ping and build/test_mavlink_v2
make test     # runs the protocol unit tests
```

## Run

```bash
ADB="$HOME/Library/Arduino15/packages/arduino/tools/adb/32.0.0/adb"

# Bridge arduino-router unix socket → TCP on the board, then forward to the Mac.
$ADB shell "nohup socat TCP-LISTEN:5761,reuseaddr,fork \
  UNIX-CONNECT:/var/run/arduino-router.sock &"
$ADB forward tcp:5761 tcp:5761

./build/mavlink_ping localhost 5761 10   # 10 pings, prints RTT
```

Or skip the hardware entirely and run against the Python emulator — see
[`SANDBOX_GUIDE.md`](SANDBOX_GUIDE.md).

## Protocol

- MAVLink v2, system ID `1`, component ID `191`,
  type `MAV_TYPE_ONBOARD_CONTROLLER` (18)
- Frame: `[STX 0xFD][LEN][INCOMPAT][COMPAT][SEQ][SYSID][COMPID][MSGID x3][PAYLOAD...][CRC x2]`
- X.25 / CRC-16/MCRF4XX, bit-by-bit with `CRC_EXTRA` per msgid
- Sketch cadence: heartbeat @ 1 Hz, outbound ping @ 1 / 30 s (while a host is
  active), PING reflects on receive. Signed frames (`INCOMPAT_FLAGS != 0`) are
  rejected by the parser — only unsigned v2 is supported.

## Gotchas (so you don't rediscover them the hard way)

- **`wait_linux_boot=no` is required.** Without it the sketch waits forever on
  a Linux handshake that may never arrive.
- **`link_mode=static` recommended.** `link_mode=dynamic` has historically left
  low-level UART symbols NULL on the UNO Q toolchain, hardfaulting on the first
  `Serial.begin()`. If you see a crash at address `0x00000000`, switch to static.
- **Arduino preprocessor bug.** The IDE injects forward-decls (e.g.
  `parse_reset(ParseCtx *p)`) *before* the struct is defined, which fails to
  compile. Put the types in a separate `.h` file and `#include` it at the top
  of the `.ino`.
- **arduino-router Unix socket speaks MessagePack framing**, not raw bytes. Any
  raw-socat attempt on `/var/run/arduino-router.sock` directly will look dead.
  Go through the TCP monitor port (5761 via the setup above), not the socket.
- **USB CDC baud is ignored** — it's a virtual serial endpoint. Use raw mode.

## License

MIT — see [`LICENSE`](LICENSE).
