# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

MAVLink v2 ping-pong system for the **Arduino UNO Q** (Qualcomm SoC + STM32U585 co-processor running Zephyr RTOS). The sketch runs on the STM32 as an LLEXT (dynamically loaded extension) compiled with **static linking**. All protocol logic is hand-rolled C++ — no MAVLink C library, no Arduino APIs.

## Key Files

- `mavlink_pingpong/mavlink_pingpong.ino` — Zephyr sketch: MAVLink v2 packet builder, X.25 CRC, state-machine parser, heartbeat + ping-pong. Uses `z_impl_k_str_out` for output, `fgetc(stdin)` for input, Zephyr threading for non-blocking reads.
- `mavlink_ping_host.cpp` — Host program: connects via TCP (ADB forward), sends PINGs, measures RTT. Pure C++17, POSIX sockets.
- `mavlink_arduino.ino` — Original full MAVLink node (Arduino-style Serial API, for reference only)
- `mavlink_arduino_emulator.py` — Python TCP emulator for the original sketch

## Build & Flash (Sketch)

```bash
# Compile — MUST use static linking (dynamic mode has all UART symbols NULL)
arduino-cli compile -b arduino:zephyr:unoq:link_mode=static,wait_linux_boot=no \
  mavlink_pingpong/

# Flash via ADB/OpenOCD
arduino-cli upload -b arduino:zephyr:unoq -p /dev/cu.usbmodem23061578012 \
  mavlink_pingpong/
```

## Build (Host)

```bash
c++ -std=c++17 -o mavlink_ping mavlink_ping_host.cpp -lm
```

## Data Bridge Setup (ADB Forward)

The STM32 USART1 connects to the Linux SoC's `/dev/ttyHS1` via `arduino-router`. To reach it from the Mac:

```bash
# arduino-cli ships its own adb; use the one it installed
ADB="$HOME/Library/Arduino15/packages/arduino/tools/adb/32.0.0/adb"

# Start socat on the board (unix socket → TCP)
$ADB shell "nohup socat TCP-LISTEN:5761,reuseaddr,fork \
  UNIX-CONNECT:/var/run/arduino-router.sock &"

# Forward board's TCP 5761 to Mac localhost
$ADB forward tcp:5761 tcp:5761

# Run host program (10 pings)
./mavlink_ping localhost 5761 10
```

## Architecture

**Board**: Arduino UNO Q — Qualcomm QCM2290 (Linux) + STM32U585 (Zephyr RTOS)

**Communication chain**: STM32 USART1 → Linux SoC `/dev/ttyHS1` → `arduino-router` → Unix socket `/var/run/arduino-router.sock` → socat → TCP:5761 → ADB forward → Mac localhost:5761

**Protocol**: MAVLink v2, system ID 1, component ID 196 (MAV_COMP_ID_ONBOARD_COMPUTER4), type MAV_TYPE_ONBOARD_CONTROLLER (18).

**Frame format**: `[STX 0xFD][LEN][INCOMPAT][COMPAT][SEQ][SYSID][COMPID][MSGID x3][PAYLOAD...][CRC x2]`

**CRC**: X.25 bit-by-bit (no lookup table).

**Sketch threading**:
- Main thread (`setup`/`loop`): calibrate timing, send heartbeat @ 1 Hz, send ping responses, sleep 50 ms
- Reader thread: `fgetc(stdin)` loop → parser → sets `ping_pending` flag for main thread

**Static link mode APIs used** (from `syms-static.ld`):
- Output: `z_impl_k_str_out(buf, len)` — raw binary to USART1
- Input: `fgetc(stdin)` — blocking read from USART1
- Timing: `z_impl_k_uptime_ticks()`, `z_impl_k_busy_wait(usec)`
- Sleep: `z_impl_k_usleep(usec)`
- Threading: `z_impl_k_thread_create()`

## Important Constraints

- **Static linking required**: In dynamic mode (`link_mode=dynamic`), all `z_impl_uart_*` symbols are NULL. Calling `Serial.begin()` or any UART function causes a hard fault (call to address 0x00000000).
- **No Arduino APIs**: The sketch uses no `Serial`, `delay()`, `millis()`, or any Arduino library. Only Zephyr kernel functions and standard C.
- **wait_linux_boot=no**: Without this flag, the sketch waits for a Linux handshake that may never come, preventing startup.
- The host program and sketch must agree on MAVLink system/component IDs and CRC extra values.
