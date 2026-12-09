#include <Arduino.h>
#include <stdint.h>
#include <string.h>
#include "mavlink_types.h"   // Parser, ParseState (must be first — avoids Arduino
                              //   preprocessor injecting forward-decls before structs)
#include "bmi10880.h"         // Bosch BMI088 6-axis IMU on Shuttle Board 3.0 (I2C)
#include "led_matrix.h"       // IS31FL3731 8×13 LED matrix (I2C)

/* ─── MAVLink constants ────────────────────────────────────────────────── */
#define MAVLINK_STX_V2  0xFD
#define MAV_SYS_ID      1
#define MAV_COMP_ID     191

#define MAVLINK_MSG_ID_HEARTBEAT 0u
#define MAVLINK_MSG_ID_PING      4u

// CRC_EXTRA bytes from the MAVLink common.xml dialect — must match the host.
#define CRC_EXTRA_HEARTBEAT 50
#define CRC_EXTRA_PING      237

#define MAV_TYPE_ONBOARD_CONTROLLER       18
#define MAV_AUTOPILOT_INVALID             8
#define MAV_MODE_FLAG_CUSTOM_MODE_ENABLED 1
#define MAV_STATE_ACTIVE                  4

#define TX_BUF_SIZE          300
#define HEARTBEAT_INTERVAL   1000    // ms
#define PING_INTERVAL        30000   // ms
#define HOST_TIMEOUT         10000   // ms — no activity → disconnected
#define IMU_INTERVAL         50      // ms — accel poll rate
#define DISPLAY_INTERVAL     50      // ms — LED matrix refresh rate

/* ─── Display effect durations ────────────────────────────────────────── */
#define PING_FLASH_MS        200     // full-matrix flash on ping receive/reply
#define HB_FLASH_MS          120     // bottom-row pulse on each heartbeat

/* ─── Peripherals ─────────────────────────────────────────────────────── */
BMI088     imu;
LEDMatrix  matrix;

/* ─── Globals ─────────────────────────────────────────────────────────── */
uint8_t  txbuf[TX_BUF_SIZE];
uint8_t  ledPin = LED_BUILTIN;

Parser   parser;
uint32_t ping_seq_num      = 0;
uint32_t lastHostActivity  = 0;

// IMU state (updated every IMU_INTERVAL ms)
int16_t  imu_ax = 0, imu_ay = 0, imu_az = 0;
int16_t  imu_gx = 0, imu_gy = 0, imu_gz = 0;
bool     imu_ok = false;

// Display event timestamps
uint32_t pingFlashUntil = 0;
uint32_t hbFlashUntil   = 0;

/* ─── MAVLink helpers ──────────────────────────────────────────────────── */
// X.25 / CRC-16/MCRF4XX, byte-at-a-time — byte-for-byte identical to the
// host-side implementation in include/mavlink_v2.hpp.
static uint16_t crc_accumulate(uint8_t b, uint16_t crc) {
    uint8_t tmp = b ^ (uint8_t)(crc & 0xFF);
    tmp ^= (tmp << 4);
    crc = (crc >> 8)
        ^ ((uint16_t)tmp << 8)
        ^ ((uint16_t)tmp << 3)
        ^ ((uint16_t)tmp >> 4);
    return crc;
}

static uint8_t crc_extra_for_msgid(uint32_t msgid) {
    switch (msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: return CRC_EXTRA_HEARTBEAT;
        case MAVLINK_MSG_ID_PING:      return CRC_EXTRA_PING;
        default:                       return 0;
    }
}

uint16_t mavlink_pack(uint8_t *buf, uint32_t msgid,
                      const uint8_t *payload, uint8_t payload_len) {
    static uint8_t seq = 0;
    buf[0] = MAVLINK_STX_V2;
    buf[1] = payload_len;
    buf[2] = 0;
    buf[3] = 0;
    buf[4] = seq++;
    buf[5] = MAV_SYS_ID;
    buf[6] = MAV_COMP_ID;
    buf[7] = (uint8_t)(msgid);
    buf[8] = (uint8_t)(msgid >> 8);
    buf[9] = (uint8_t)(msgid >> 16);
    memcpy(&buf[10], payload, payload_len);

    uint16_t crc = 0xFFFF;
    for (int i = 1; i < 10; i++)  crc = crc_accumulate(buf[i],     crc);
    for (int i = 0; i < payload_len; i++) crc = crc_accumulate(payload[i], crc);
    crc = crc_accumulate(crc_extra_for_msgid(msgid), crc);

    buf[10 + payload_len] = (uint8_t)(crc & 0xFF);
    buf[11 + payload_len] = (uint8_t)(crc >> 8);
    return payload_len + 12;
}

uint16_t build_heartbeat(uint8_t *buf) {
    uint8_t payload[9] = {0};
    uint32_t custom_mode = 0;
    memcpy(payload, &custom_mode, 4);
    payload[4] = MAV_TYPE_ONBOARD_CONTROLLER;
    payload[5] = MAV_AUTOPILOT_INVALID;
    payload[6] = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    payload[7] = MAV_STATE_ACTIVE;
    payload[8] = 3;
    return mavlink_pack(buf, MAVLINK_MSG_ID_HEARTBEAT, payload, 9);
}

uint16_t build_ping(uint8_t *buf, uint64_t time_usec, uint32_t seq,
                    uint8_t target_sys, uint8_t target_comp) {
    uint8_t payload[14];
    memcpy(&payload[0], &time_usec, 8);
    memcpy(&payload[8], &seq, 4);
    payload[12] = target_sys;
    payload[13] = target_comp;
    return mavlink_pack(buf, MAVLINK_MSG_ID_PING, payload, 14);
}

/* ─── Parser helpers ───────────────────────────────────────────────────── */
void parser_reset(Parser *p) {
    memset(p, 0, sizeof(Parser));
    p->state = PARSE_IDLE;
}

uint32_t parser_msgid(const Parser *p) {
    return (uint32_t)p->header[6]
         | ((uint32_t)p->header[7] << 8)
         | ((uint32_t)p->header[8] << 16);
}

bool parser_feed(Parser *p, uint8_t byte) {
    switch (p->state) {
        case PARSE_IDLE:
            if (byte == MAVLINK_STX_V2) {
                p->state = PARSE_HEADER;
                p->header_idx = 0;
                p->payload_idx = 0;
                p->crc_idx = 0;
            }
            return false;
        case PARSE_HEADER:
            p->header[p->header_idx++] = byte;
            if (p->header_idx == 9) {
                p->payload_len = p->header[0];
                // Signed frames (INCOMPAT_FLAGS=0x01) have 13 trailing bytes we
                // don't handle — drop the frame.
                if (p->header[1] != 0) { p->state = PARSE_IDLE; return false; }
                p->state = p->payload_len ? PARSE_PAYLOAD : PARSE_CRC;
            }
            return false;
        case PARSE_PAYLOAD:
            p->payload[p->payload_idx++] = byte;
            if (p->payload_idx >= p->payload_len) p->state = PARSE_CRC;
            return false;
        case PARSE_CRC:
            p->crc_bytes[p->crc_idx++] = byte;
            if (p->crc_idx == 2) {
                p->state = PARSE_IDLE;
                uint16_t crc = 0xFFFF;
                for (uint8_t i = 0; i < 9; i++)
                    crc = crc_accumulate(p->header[i], crc);
                for (uint8_t i = 0; i < p->payload_len; i++)
                    crc = crc_accumulate(p->payload[i], crc);
                crc = crc_accumulate(crc_extra_for_msgid(parser_msgid(p)), crc);
                uint16_t recv = (uint16_t)p->crc_bytes[0]
                              | ((uint16_t)p->crc_bytes[1] << 8);
                return (crc == recv);
            }
            return false;
    }
    p->state = PARSE_IDLE;
    return false;
}

/* ─── Display: tilt bubble + event overlays ────────────────────────────── */
//
// Visual layers (painted bottom-to-top each frame):
//  1. Tilt bubble   — bright dot at position mapped from accel X/Y
//  2. Host indicator — top-right corner pixel when host is active
//  3. Heartbeat strip — bottom row pulse for HB_FLASH_MS after each TX
//  4. Ping flash    — whole-matrix white flash for PING_FLASH_MS on ping
//
void display_update(uint32_t now, bool hostActive) {
    matrix.clear();

    // ── Layer 1: tilt bubble ────────────────────────────────────────────
    if (imu_ok) {
        // Map accel to column/row.  At ±3g config: 1g = 10920 LSB.
        // Scale: 1g tilts the bubble halfway across from center.
        // Center: col=6 (0–12), row=3 (0–7)
        int16_t col = 6 + (int16_t)((int32_t)imu_ax * 6 / BMI088_ACC_SCALE_3G);
        int16_t row = 3 - (int16_t)((int32_t)imu_ay * 3 / BMI088_ACC_SCALE_3G);  // Y inverted

        // Clamp to matrix bounds
        if (col < 0)  col = 0;
        if (col > 12) col = 12;
        if (row < 0)  row = 0;
        if (row > 7)  row = 7;

        uint8_t r = (uint8_t)row;
        uint8_t c = (uint8_t)col;

        // 3×3 glow: dim corners, mid cross-arms, bright center
        if (r > 0 && c > 0)   matrix.setPixel(r-1, c-1, IS31_DIM);
        if (r > 0)             matrix.setPixel(r-1, c,   IS31_MID);
        if (r > 0 && c < 12)  matrix.setPixel(r-1, c+1, IS31_DIM);
        if (c > 0)             matrix.setPixel(r,   c-1, IS31_MID);
                               matrix.setPixel(r,   c,   IS31_FULL);
        if (c < 12)            matrix.setPixel(r,   c+1, IS31_MID);
        if (r < 7 && c > 0)   matrix.setPixel(r+1, c-1, IS31_DIM);
        if (r < 7)             matrix.setPixel(r+1, c,   IS31_MID);
        if (r < 7 && c < 12)  matrix.setPixel(r+1, c+1, IS31_DIM);
    } else {
        // IMU not ready: show a dim center crosshair
        for (uint8_t c = 0; c < IS31_COLS; c++) matrix.setPixel(3, c, IS31_DIM / 2);
        for (uint8_t r = 0; r < IS31_ROWS; r++) matrix.setPixel(r, 6, IS31_DIM / 2);
    }

    // ── Layer 2: host connection indicator (top-right corner 2×2) ──────
    if (hostActive) {
        matrix.addPixel(0, 11, 80);
        matrix.addPixel(0, 12, 80);
        matrix.addPixel(1, 11, 80);
        matrix.addPixel(1, 12, 80);
    }

    // ── Layer 3: heartbeat strip (bottom row) ───────────────────────────
    if ((int32_t)(now - hbFlashUntil) < 0) {   // hbFlashUntil is in the future
        uint32_t remaining = hbFlashUntil - now;
        uint8_t  bright    = (uint8_t)(remaining * IS31_FULL / HB_FLASH_MS);
        for (uint8_t c = 0; c < IS31_COLS; c++)
            matrix.addPixel(7, c, bright);
    }

    // ── Layer 4: ping flash (full matrix overlay) ───────────────────────
    if ((int32_t)(now - pingFlashUntil) < 0) {
        uint32_t remaining = pingFlashUntil - now;
        uint8_t  bright    = (uint8_t)(remaining * IS31_MID / PING_FLASH_MS);
        for (uint8_t r = 0; r < IS31_ROWS; r++)
            for (uint8_t c = 0; c < IS31_COLS; c++)
                matrix.addPixel(r, c, bright);
    }

    matrix.show();
}

/* ─── Setup ───────────────────────────────────────────────────────────── */
void setup() {
    Serial.begin(115200);
    pinMode(ledPin, OUTPUT);
    parser_reset(&parser);

    // Initialise I2C peripherals
    Wire.begin();

    imu_ok = imu.begin();   // acc=0x18, gyr=0x68 (SDO pins to GND)
    if (imu_ok) {
        Serial.print("BMI088 ready  acc_id=0x");
        Serial.print(imu.accelChipId(), HEX);
        Serial.print("  gyr_id=0x");
        Serial.println(imu.gyroChipId(), HEX);
    } else {
        Serial.println("BMI088 not found — check shield wiring / I2C address");
    }

    matrix.begin();
    Serial.println("LED matrix ready");

    Serial.println("UNO Q MAVLink PingPong + IMU Ready!");
}

/* ─── Main loop ───────────────────────────────────────────────────────── */
void loop() {
    static uint32_t lastHeartbeat = 0;
    static uint32_t lastPing      = 0;
    static uint32_t lastImu       = 0;
    static uint32_t lastDisplay   = 0;

    uint32_t now = millis();
    bool hostActive = (now - lastHostActivity) < HOST_TIMEOUT;

    // ── Heartbeat every 1 s ─────────────────────────────────────────────
    if (now - lastHeartbeat >= HEARTBEAT_INTERVAL) {
        lastHeartbeat = now;
        uint16_t len = build_heartbeat(txbuf);
        Serial.write(txbuf, len);
        Serial.println("Heartbeat sent");
        digitalWrite(ledPin, !digitalRead(ledPin));
        hbFlashUntil = now + HB_FLASH_MS;   // trigger bottom-row pulse
    }

    // ── Outbound ping every 30 s (only when host is active) ─────────────
    if (hostActive && (now - lastPing >= PING_INTERVAL)) {
        lastPing = now;
        uint64_t time_usec = (uint64_t)micros();
        uint16_t len = build_ping(txbuf, time_usec, ping_seq_num++, 0, 0);
        Serial.write(txbuf, len);
        Serial.print("Sent Ping, seq: ");
        Serial.println(ping_seq_num - 1);
        pingFlashUntil = now + PING_FLASH_MS;
    }

    // ── Parse incoming bytes ─────────────────────────────────────────────
    while (Serial.available()) {
        uint8_t ch = Serial.read();
        lastHostActivity = now;

        if (parser_feed(&parser, ch)) {
            uint32_t msgid = parser_msgid(&parser);

            if (msgid == MAVLINK_MSG_ID_PING && parser.payload_len >= 14) {
                uint64_t time_usec;
                uint32_t seq;
                memcpy(&time_usec, parser.payload,      8);
                memcpy(&seq,       &parser.payload[8],  4);
                // header layout: LEN,INCOMPAT,COMPAT,SEQ,SYSID,COMPID,MSGID[3]
                uint8_t tgt_sys  = parser.header[4];  // sender's SYSID
                uint8_t tgt_comp = parser.header[5];  // sender's COMPID

                uint16_t len = build_ping(txbuf, time_usec, seq, tgt_sys, tgt_comp);
                Serial.write(txbuf, len);
                Serial.print("Replied to Ping, seq: ");
                Serial.println(seq);

                pingFlashUntil = now + PING_FLASH_MS;   // trigger flash
                digitalWrite(ledPin, HIGH);
                delay(50);
                digitalWrite(ledPin, LOW);
            }
        }
    }

    // ── Poll IMU ─────────────────────────────────────────────────────────
    if (now - lastImu >= IMU_INTERVAL) {
        lastImu = now;
        imu_ok  = imu.readAccel(imu_ax, imu_ay, imu_az);
        imu.readGyro(imu_gx, imu_gy, imu_gz);   // read but not used in display yet
    }

    // ── Refresh LED matrix ───────────────────────────────────────────────
    if (now - lastDisplay >= DISPLAY_INTERVAL) {
        lastDisplay = now;
        display_update(now, hostActive);
    }

    delay(10);
}
