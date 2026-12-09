# MAVLink on Arduino UNO Q (STM32U585 + Zephyr RTOS)

Bidirectional **MAVLink v2** heartbeat / telemetry / ping-pong between an STM32U585
MCU running Zephyr RTOS and a host program over TCP — the same autopilot ↔ ground-
station link pattern used by PX4 and ArduPilot UAS stacks.

All protocol logic is hand-rolled C++ — no MAVLink C library, no Arduino APIs.

## Board

**Arduino UNO Q** — Qualcomm QCM2290 (Linux) + STM32U585 (Zephyr RTOS co-processor).
The sketch runs on the STM32 as an LLEXT compiled with **static linking**; the
host program runs on the Mac and reaches the board over ADB-forwarded TCP.

## Layout

| Path | What it is |
| --- | --- |
| `mavlink_pingpong/mavlink_pingpong.ino` | Zephyr sketch: packet builder, X.25 CRC, state-machine parser, heartbeat + ping-pong |
| `mavlink_pingpong/mavlink_types.h` | Enums / structs split out to dodge an Arduino preprocessor bug (see "Gotchas") |
| `mavlink_pingpong/bmi10880.h` | BMI088 IMU driver stub (I²C read + attitude) |
| `mavlink_pingpong/led_matrix.h` | Onboard 12×8 LED-matrix driver |
| `mavlink_ping_host.cpp` | Host program: TCP client, sends PINGs, measures RTT |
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

Host:

```bash
c++ -std=c++17 -o mavlink_ping mavlink_ping_host.cpp -lm
```

## Run

```bash
ADB="$HOME/Library/Arduino15/packages/arduino/tools/adb/32.0.0/adb"

# Bridge arduino-router unix socket → TCP on the board, then forward to the Mac.
$ADB shell "nohup socat TCP-LISTEN:5761,reuseaddr,fork \
  UNIX-CONNECT:/var/run/arduino-router.sock &"
$ADB forward tcp:5761 tcp:5761

./mavlink_ping localhost 5761 10   # 10 pings, prints RTT
```

Or skip the hardware entirely and run against the Python emulator — see
[`SANDBOX_GUIDE.md`](SANDBOX_GUIDE.md).

## Protocol

- MAVLink v2, system ID `1`, component ID `196` (`MAV_COMP_ID_ONBOARD_COMPUTER4`),
  type `MAV_TYPE_ONBOARD_CONTROLLER` (18)
- Frame: `[STX 0xFD][LEN][INCOMPAT][COMPAT][SEQ][SYSID][COMPID][MSGID x3][PAYLOAD...][CRC x2]`
- X.25 CRC, bit-by-bit (no lookup table)
- Sketch threads: main thread does heartbeat @ 1 Hz + ping responses; a reader
  thread blocks on `fgetc(stdin)` and sets a flag the main loop drains

## Gotchas (so you don't rediscover them the hard way)

- **Static link is mandatory.** `link_mode=dynamic` leaves every `z_impl_uart_*`
  symbol NULL — the first `Serial.begin()` jumps to `0x00000000` and hardfaults.
- **No Arduino APIs.** No `Serial`, `delay()`, `millis()`. Only Zephyr kernel
  calls (`z_impl_k_str_out`, `fgetc(stdin)`, `k_msleep`, `k_uptime_get_32`,
  `z_impl_k_thread_create`) and standard C.
- **`wait_linux_boot=no` is required.** Without it the sketch waits forever on
  a Linux handshake that may never arrive.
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
