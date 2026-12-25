# Working on this repo

MAVLink v2 heartbeat and ping-pong between an Arduino UNO Q (STM32U585, Zephyr) and a computer. The protocol code is written
by hand, with no MAVLink library. Start with [README.md](README.md): board setup, flashing, the data path and the gotchas are there.

## Checks
```bash
make all && make test                  # host program and protocol tests, seconds
CXX=clang++ make -B all test           # the other compiler
```

These cover the header and the host program only. The sketch needs `arduino-cli` to compile and a UNO Q to run.

## The protocol exists twice
- `include/mavlink_v2.hpp` is used by the host program and the tests. The sketch (`mavlink_pingpong.ino`) has **its own copy** of
  the CRC, packer and parser. A protocol fix goes in both, and the tests only see the first.
- [mavlink-wasm-demo](https://github.com/parall3led/mavlink-wasm-demo) has a third copy that also handles ODOMETRY.
  Check whether a fix belongs there too.
- System ID 1 and component ID 191 are set in the sketch. A new message needs its `CRC_EXTRA` on both ends.
- Check CRCs against published reference values, not against our own output.
- Only unsigned MAVLink v2 is supported. The parser rejects signed frames, and that must stay tested.

## On the board
- Compile with `link_mode=static,wait_linux_boot=no`. Dynamic linking has crashed on the first `Serial.begin()`, and without the
  second option the sketch can wait forever for Linux.
- Keep shared structs in `mavlink_types.h`, included first. The Arduino preprocessor breaks them inside the `.ino`.
- Debug text and MAVLink frames share one serial line. A receiver has to resync past the text, so don't assume a clean stream.
- `bmi10880.h` drives a BMI088. The file name is a leftover.
- Flashing replaces what is running on the board. Ask first, and look up the port each time.

## What counts as done
- Say what ran where: host tests, Python emulator, or a real UNO Q. A round-trip time from the emulator is not one from the board.
- End with what changed, which checks ran, and what was not tested.
- Commits are authored by the person you're working for, under their own GitHub account. Only Mark's go under parall3led.
  Before your first commit, `gh api user --jq .login` shows whose session this is. Set `git config user.name` and `user.email` to match.
  If you can't tell, ask. No co-author trailers.
