# MAVLink Sandbox Testing Environment

This sandbox lets you test MAVLink communication without any hardware. The emulator recreates the exact same message patterns and timing as the real Arduino sketch.

## Quick Start (3 steps)

### 1. Install dependencies

```bash
pip install pymavlink pyserial
```

### 2. Start the emulator

```bash
python mavlink_arduino_emulator.py
```

You'll see:
```
Starting MAVLink emulator TCP server on port 5760
Connect with: python test_mavlink_arduino.py --port tcp:localhost:5760
Or in QGroundControl: TCP connection to localhost:5760

Waiting for connection on port 5760...
```

### 3. Test it (in another terminal)

```bash
python test_mavlink_universal.py --port tcp:localhost:5760
```

You should see the same output as if you were connected to a real Arduino:

```
Connecting to tcp:localhost:5760...
Waiting for first heartbeat (timeout 10s)...
  -> Heartbeat received!  sysid=1  compid=196
📟 Detected Arduino/Arduino emulator (sysid=1, compid=196)

============================================================
Listening for MAVLink messages...  (Ctrl+C to stop)
============================================================

  [  2.0s] STATUSTEXT  severity=6  text="Arduino MAVLink node online"
  [  2.0s] HEARTBEAT  type=18 autopilot=8 state=4 mav_ver=3  [OK]
  [  2.0s] SYS_STATUS  battery=4200mV  remaining=85%  load=25.0%
  [  2.1s] ATTITUDE  roll=0.091  pitch=0.048  yaw=0.021 rad
  ...
```

## What the emulator does

**Exactly replicates the Arduino sketch:**
- Same message IDs, payload formats, and CRC calculations
- Same timing: HEARTBEAT @ 1Hz, ATTITUDE @ 10Hz, etc.
- Same gentle attitude oscillation and VIO quality variation
- Same system/component IDs (1/196)
- Responds to COMMAND_LONG with COMMAND_ACK

**No hardware needed:**
- Runs entirely in software
- Creates a TCP server that acts like a serial port
- Multiple clients can connect simultaneously

## Testing options

### Basic functionality test
```bash
python test_mavlink_universal.py --port tcp:localhost:5760 --duration 10
```

### QGroundControl test
1. Open QGroundControl
2. Go to **Application Settings → Comm Links → Add**
3. Type: **TCP**, Host: **localhost**, Port: **5760**
4. Connect and watch the HUD update with live attitude data

### PyMAVLink interactive test
```python
from pymavlink import mavutil
link = mavutil.mavlink_connection('tcp:localhost:5760')
link.wait_heartbeat()
print("Connected!")

# Receive a few messages
for i in range(10):
    msg = link.recv_match(blocking=True)
    print(f"{msg.get_type()}: {msg}")
```

### Command testing
The emulator responds to MAVLink commands just like the Arduino:

```python
# Send a command
link.mav.command_long_send(
    1, 196,  # target system, component
    400,     # MAV_CMD_COMPONENT_ARM_DISARM
    0,       # confirmation
    1,       # param1 (arm)
    0,0,0,0,0,0  # unused params
)

# Wait for acknowledgment
ack = link.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
print(f"Command result: {ack.result}")
```

## Comparison with real Arduino

| Aspect | Real Arduino | Emulator |
|--------|-------------|-----------|
| Message content | ✓ Identical | ✓ Identical |
| Message timing | ✓ 1Hz/10Hz/etc | ✓ 1Hz/10Hz/etc |
| CRC validation | ✓ X.25 CRC | ✓ X.25 CRC |
| System IDs | ✓ 1/196 | ✓ 1/196 |
| Commands | ✓ ACK response | ✓ ACK response |
| Serial interface | ✓ Hardware UART | ✓ TCP socket |
| Multiple clients | ✗ One connection | ✓ Multiple TCP |

## Troubleshooting

**"Connection refused"**
→ Make sure the emulator is running first

**"No heartbeat received"**  
→ Check the port number (default 5760)

**"Bad data" messages**
→ This shouldn't happen with the emulator — indicates a parsing bug

**Emulator won't start**
→ Port might be in use. Try: `python mavlink_arduino_emulator.py --port 5761`

## Advanced usage

### Different modes

```bash
# TCP mode (default, works on all platforms)
python mavlink_arduino_emulator.py --mode tcp --port 5760

# Unix PTY mode (Linux/macOS only, creates /tmp/mavlink_emu)
python mavlink_arduino_emulator.py --mode pty
```

### Multiple connections

The TCP emulator supports multiple simultaneous connections:

```bash
# Terminal 1: Start emulator
python mavlink_arduino_emulator.py

# Terminal 2: Connect QGroundControl to tcp:localhost:5760
# Terminal 3: Connect test script
python test_mavlink_universal.py --port tcp:localhost:5760
# Terminal 4: Connect another script
python custom_mavlink_script.py
```

Both will receive the same stream of messages.

---

This sandbox environment is perfect for:
- **Protocol development** — test MAVLink parsing without hardware
- **Integration testing** — verify your code works before deployment  
- **Education** — understand MAVLink message flow and timing
- **Debugging** — isolate software vs hardware issues
