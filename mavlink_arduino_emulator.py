#!/usr/bin/env python3
"""
mavlink_arduino_emulator.py

Emulates the Arduino Uno MAVLink sketch behavior without real hardware.
Creates a virtual serial port (using pty on Linux/Mac or com0com on Windows)
and sends the same MAVLink v2 messages that the Arduino would send.

This lets you test:
- Your MAVLink parsing code
- QGroundControl connectivity 
- Message timing and rates
- CRC validation

Usage:
    # Install dependencies
    pip install pymavlink pyserial

    # Run the emulator
    python mavlink_arduino_emulator.py
    
    # In another terminal, test with:
    python test_mavlink_arduino.py --port /tmp/mavlink_emu

The emulator creates the same message patterns as the Arduino:
- HEARTBEAT at 1 Hz (MAV_TYPE_ONBOARD_CONTROLLER)
- SYS_STATUS at 0.5 Hz
- ATTITUDE at 10 Hz (with gentle oscillation)
- GLOBAL_POSITION_INT at 1 Hz  
- NAMED_VALUE_FLOAT at 2 Hz ("vio_qual" metric)
- STATUSTEXT once on startup
- COMMAND_ACK responses to COMMAND_LONG
"""

import os
import sys
import time
import math
import struct
import threading
from collections import defaultdict
import argparse

# Platform-specific imports for virtual serial
try:
    import pty  # Unix/Linux/macOS
    PTY_AVAILABLE = True
except ImportError:
    PTY_AVAILABLE = False

try:
    import serial
    import serial.tools.list_ports
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False

# MAVLink constants (matching the Arduino sketch)
MAVLINK_STX_V2 = 0xFD
MAV_SYS_ID = 1
MAV_COMP_ID = 196
TARGET_SYS_ID = 1
TARGET_COMP_ID = 1

# Message IDs
MSG_ID_HEARTBEAT = 0
MSG_ID_SYS_STATUS = 1
MSG_ID_PING = 4
MSG_ID_ATTITUDE = 30
MSG_ID_GLOBAL_POSITION_INT = 33
MSG_ID_COMMAND_LONG = 76
MSG_ID_COMMAND_ACK = 77
MSG_ID_NAMED_VALUE_FLOAT = 251
MSG_ID_STATUSTEXT = 253

# MAV types and states
MAV_TYPE_ONBOARD_CONTROLLER = 18
MAV_AUTOPILOT_INVALID = 8
MAV_STATE_ACTIVE = 4
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_RESULT_ACCEPTED = 0
MAV_SEVERITY_INFO = 6

# CRC extra values (must match Arduino)
CRC_EXTRA = {
    MSG_ID_HEARTBEAT: 50,
    MSG_ID_SYS_STATUS: 124,
    MSG_ID_PING: 237,
    MSG_ID_ATTITUDE: 39,
    MSG_ID_GLOBAL_POSITION_INT: 104,
    MSG_ID_COMMAND_LONG: 152,
    MSG_ID_COMMAND_ACK: 143,
    MSG_ID_NAMED_VALUE_FLOAT: 170,
    MSG_ID_STATUSTEXT: 83
}

class MAVLinkCRC:
    """MAVLink X.25 CRC implementation"""
    
    @staticmethod
    def accumulate(b, crc):
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4)
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
        return crc & 0xFFFF
    
    @staticmethod
    def calculate(data, crc_extra=0):
        crc = 0xFFFF
        for byte in data:
            crc = MAVLinkCRC.accumulate(byte, crc)
        if crc_extra:
            crc = MAVLinkCRC.accumulate(crc_extra, crc)
        return crc

class MAVLinkV2Encoder:
    """Minimal MAVLink v2 packet encoder"""
    
    def __init__(self):
        self.sequence = 0
    
    def pack_message(self, msgid, payload):
        """Pack a MAVLink v2 message"""
        header = bytearray([
            MAVLINK_STX_V2,
            len(payload),           # payload length
            0,                      # incompat flags
            0,                      # compat flags  
            self.sequence,          # sequence
            MAV_SYS_ID,             # system ID
            MAV_COMP_ID,            # component ID
            msgid & 0xFF,           # msgid low
            (msgid >> 8) & 0xFF,    # msgid mid
            (msgid >> 16) & 0xFF    # msgid high
        ])
        
        self.sequence = (self.sequence + 1) % 256
        
        # Calculate CRC over header[1:] + payload + crc_extra
        crc_data = header[1:] + payload
        crc = MAVLinkCRC.calculate(crc_data, CRC_EXTRA.get(msgid, 0))
        
        return header + payload + struct.pack('<H', crc)

class ArduinoMAVLinkEmulator:
    """Emulates the Arduino MAVLink behavior exactly"""
    
    def __init__(self, port_name="/tmp/mavlink_emu"):
        self.port_name = port_name
        self.encoder = MAVLinkV2Encoder()
        self.running = False
        
        # Simulation state
        self.sim_time = 0.0
        self.startup_sent = False
        
        # Timing (start at -interval so first message fires immediately)
        self.last_heartbeat = -1000
        self.last_sys_status = 0
        self.last_attitude = 0
        self.last_position = 0
        self.last_telemetry = 0
        
        # Message intervals (ms, matching Arduino)
        self.HEARTBEAT_INTERVAL = 1000
        self.SYS_STATUS_INTERVAL = 2000
        self.ATTITUDE_INTERVAL = 100
        self.POSITION_INTERVAL = 1000
        self.TELEMETRY_INTERVAL = 500
        
    def create_heartbeat(self):
        """HEARTBEAT message - 9 bytes"""
        payload = struct.pack('<LBBBBB',
            0,                                  # custom_mode (4 bytes)
            MAV_TYPE_ONBOARD_CONTROLLER,       # type
            MAV_AUTOPILOT_INVALID,             # autopilot
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, # base_mode
            MAV_STATE_ACTIVE,                  # system_status
            3                                   # mavlink_version
        )
        return self.encoder.pack_message(MSG_ID_HEARTBEAT, payload)
    
    def create_sys_status(self):
        """SYS_STATUS message - 31 bytes"""
        payload = bytearray(31)
        
        # onboard_control_sensors_present/enabled/health (3x uint32)
        sensors = 0x00000001  # 3D gyro present
        struct.pack_into('<LLL', payload, 0, sensors, sensors, sensors)
        
        # load (uint16) - CPU load in permille
        struct.pack_into('<H', payload, 12, 250)  # 25%
        
        # voltage_battery (uint16) - mV
        struct.pack_into('<H', payload, 14, 4200)  # 4.2V
        
        # battery_remaining (int8) - percent
        struct.pack_into('<b', payload, 30, 85)  # 85%
        
        return self.encoder.pack_message(MSG_ID_SYS_STATUS, payload)
    
    def create_attitude(self):
        """ATTITUDE message - 28 bytes with gentle oscillation"""
        t = self.sim_time / 1000.0
        
        # Gentle oscillation (matching Arduino simulation)
        roll = 0.1 * math.sin(t * 0.5)
        pitch = 0.05 * math.cos(t * 0.3) 
        yaw = (t * 0.1) % (2 * math.pi)
        
        payload = struct.pack('<Lffffff',
            int(self.sim_time),  # time_boot_ms
            roll,                # roll
            pitch,               # pitch  
            yaw,                 # yaw
            0.0,                 # rollspeed
            0.0,                 # pitchspeed
            0.0                  # yawspeed
        )
        return self.encoder.pack_message(MSG_ID_ATTITUDE, payload)
    
    def create_global_position_int(self):
        """GLOBAL_POSITION_INT message - 28 bytes"""
        # Example: Chelmsford, MA coordinates (matching Arduino)
        lat_degE7 = 425996000    # 42.5996° N
        lon_degE7 = -714490000   # -71.449° W
        alt_mm = 50000           # 50m
        
        payload = struct.pack('<LllllhhhH',
            int(self.sim_time),  # time_boot_ms
            lat_degE7,           # lat
            lon_degE7,           # lon  
            alt_mm,              # alt
            alt_mm,              # relative_alt
            0,                   # vx
            0,                   # vy
            0,                   # vz
            0                    # hdg
        )
        return self.encoder.pack_message(MSG_ID_GLOBAL_POSITION_INT, payload)
    
    def create_named_value_float(self, name, value):
        """NAMED_VALUE_FLOAT message - 18 bytes"""
        name_bytes = name.encode('ascii')[:10].ljust(10, b'\x00')
        
        payload = struct.pack('<Lf', int(self.sim_time), value) + name_bytes
        return self.encoder.pack_message(MSG_ID_NAMED_VALUE_FLOAT, payload)
    
    def create_statustext(self, text, severity=MAV_SEVERITY_INFO):
        """STATUSTEXT message - 51 bytes"""
        text_bytes = text.encode('ascii')[:50].ljust(50, b'\x00')
        payload = struct.pack('<B', severity) + text_bytes
        return self.encoder.pack_message(MSG_ID_STATUSTEXT, payload)
    
    def create_command_ack(self, command, result=MAV_RESULT_ACCEPTED):
        """COMMAND_ACK message - 3 bytes (minimal)"""
        payload = struct.pack('<HB', command, result)
        return self.encoder.pack_message(MSG_ID_COMMAND_ACK, payload)

    def create_ping_response(self, time_usec, ping_seq, target_sys, target_comp):
        """PING response (#4) - 14 bytes. Echoes back the original timestamp."""
        payload = struct.pack('<QI', time_usec, ping_seq)
        payload += struct.pack('<BB', target_sys, target_comp)
        return self.encoder.pack_message(MSG_ID_PING, payload)
    
    def update_simulation(self):
        """Update simulation time and generate messages"""
        messages = []
        
        # One-time startup message
        if not self.startup_sent and self.sim_time > 2000:
            messages.append(self.create_statustext("Arduino MAVLink node online"))
            self.startup_sent = True
        
        # Heartbeat @ 1 Hz
        if self.sim_time - self.last_heartbeat >= self.HEARTBEAT_INTERVAL:
            self.last_heartbeat = self.sim_time
            messages.append(self.create_heartbeat())
        
        # System status @ 0.5 Hz  
        if self.sim_time - self.last_sys_status >= self.SYS_STATUS_INTERVAL:
            self.last_sys_status = self.sim_time
            messages.append(self.create_sys_status())
        
        # Attitude @ 10 Hz
        if self.sim_time - self.last_attitude >= self.ATTITUDE_INTERVAL:
            self.last_attitude = self.sim_time
            messages.append(self.create_attitude())
        
        # Position @ 1 Hz
        if self.sim_time - self.last_position >= self.POSITION_INTERVAL:
            self.last_position = self.sim_time
            messages.append(self.create_global_position_int())
        
        # Telemetry @ 2 Hz
        if self.sim_time - self.last_telemetry >= self.TELEMETRY_INTERVAL:
            self.last_telemetry = self.sim_time
            # VIO quality with gentle variation (matching Arduino)
            quality = 0.95 - 0.1 * math.sin(self.sim_time / 5000.0)
            messages.append(self.create_named_value_float("vio_qual", quality))
        
        return messages
    
    def parse_incoming(self, data):
        """
        Parse incoming MAVLink v2 bytes. Returns list of (msgid, sysid, compid, payload).
        Minimal state machine matching the Arduino parser.
        """
        messages = []
        for b in data:
            if self._parse_state == 0:  # IDLE
                if b == MAVLINK_STX_V2:
                    self._parse_state = 1
                    self._parse_header = bytearray()
            elif self._parse_state == 1:  # HEADER
                self._parse_header.append(b)
                if len(self._parse_header) >= 9:
                    self._parse_plen = self._parse_header[0]
                    self._parse_payload = bytearray()
                    if self._parse_plen == 0:
                        self._parse_state = 3
                        self._parse_crc = bytearray()
                    else:
                        self._parse_state = 2
            elif self._parse_state == 2:  # PAYLOAD
                self._parse_payload.append(b)
                if len(self._parse_payload) >= self._parse_plen:
                    self._parse_state = 3
                    self._parse_crc = bytearray()
            elif self._parse_state == 3:  # CRC
                self._parse_crc.append(b)
                if len(self._parse_crc) >= 2:
                    # Validate CRC
                    msgid = (self._parse_header[6]
                             | (self._parse_header[7] << 8)
                             | (self._parse_header[8] << 16))
                    crc_data = self._parse_header + self._parse_payload
                    crc = MAVLinkCRC.calculate(crc_data, CRC_EXTRA.get(msgid, 0))
                    recv_crc = self._parse_crc[0] | (self._parse_crc[1] << 8)
                    if crc == recv_crc:
                        sysid = self._parse_header[4]
                        compid = self._parse_header[5]
                        messages.append((msgid, sysid, compid, bytes(self._parse_payload)))
                    self._parse_state = 0
        return messages

    def run_tcp_server(self, port=5760):
        """Run as TCP server with PING response support"""
        import socket
        import select

        print(f"Starting MAVLink emulator TCP server on port {port}")
        print(f"Connect with: ./mavlink_ping localhost {port}")
        print(f"Or in QGroundControl: TCP connection to localhost:{port}")
        print()

        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.bind(('localhost', port))
        sock.listen(1)

        self.running = True
        start_time = time.time()

        # Init parser state
        self._parse_state = 0

        try:
            while self.running:
                print(f"Waiting for connection on port {port}...")
                conn, addr = sock.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.setblocking(False)
                print(f"Client connected from {addr}")
                self._parse_state = 0

                try:
                    while self.running:
                        self.sim_time = (time.time() - start_time) * 1000

                        # Send periodic messages
                        messages = self.update_simulation()
                        for msg in messages:
                            conn.send(msg)

                        # Check for incoming data (non-blocking)
                        try:
                            data = conn.recv(4096)
                            if not data:
                                break  # Connection closed (recv returns b'')
                            parsed = self.parse_incoming(data)
                            for msgid, sysid, compid, payload in parsed:
                                if msgid == MSG_ID_PING and len(payload) >= 14:
                                    time_usec = struct.unpack('<Q', payload[0:8])[0]
                                    ping_seq = struct.unpack('<I', payload[8:12])[0]
                                    tgt_sys = payload[12]
                                    tgt_comp = payload[13]
                                    # Request: target 0/0 → respond with sender's IDs
                                    if tgt_sys == 0 and tgt_comp == 0:
                                        resp = self.create_ping_response(
                                            time_usec, ping_seq, sysid, compid)
                                        conn.send(resp)
                                        print(f"  PING seq={ping_seq} -> reply sent")
                        except (BlockingIOError, OSError):
                            pass  # No data available

                        time.sleep(0.01)  # 100 Hz update rate

                except (ConnectionResetError, BrokenPipeError):
                    print("Client disconnected")
                finally:
                    conn.close()

        except KeyboardInterrupt:
            print("\nShutting down...")
        finally:
            sock.close()
            self.running = False

    def run_pty_emulation(self):
        """Run using Unix pty (Linux/macOS)"""
        if not PTY_AVAILABLE:
            raise RuntimeError("pty not available on this platform")
        
        master, slave = pty.openpty()
        slave_name = os.ttyname(slave)
        
        # Create symlink for easier access
        symlink_path = "/tmp/mavlink_emu"
        try:
            os.remove(symlink_path)
        except FileNotFoundError:
            pass
        os.symlink(slave_name, symlink_path)
        
        print(f"Virtual Arduino MAVLink emulator started")
        print(f"Serial port: {slave_name}")
        print(f"Symlink: {symlink_path}")
        print()
        print("Test with:")
        print(f"  python test_mavlink_arduino.py --port {symlink_path}")
        print()
        print("Press Ctrl+C to stop")
        print()
        
        self.running = True
        start_time = time.time()
        
        try:
            while self.running:
                self.sim_time = (time.time() - start_time) * 1000
                
                messages = self.update_simulation()
                for msg in messages:
                    os.write(master, msg)
                
                time.sleep(0.01)  # 100 Hz update rate
                
        except KeyboardInterrupt:
            print("\nShutting down...")
        finally:
            os.close(master)
            os.close(slave)
            try:
                os.remove(symlink_path)
            except FileNotFoundError:
                pass
            self.running = False

def main():
    parser = argparse.ArgumentParser(description="Arduino MAVLink Emulator")
    parser.add_argument("--mode", choices=["pty", "tcp"], default="tcp",
                       help="Emulation mode: pty (Unix) or tcp (all platforms)")
    parser.add_argument("--port", type=int, default=5760,
                       help="TCP port (tcp mode only)")
    args = parser.parse_args()
    
    emulator = ArduinoMAVLinkEmulator()
    
    try:
        if args.mode == "pty":
            if not PTY_AVAILABLE:
                print("PTY not available on this platform. Use --mode tcp instead.")
                sys.exit(1)
            emulator.run_pty_emulation()
        else:
            emulator.run_tcp_server(args.port)
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
