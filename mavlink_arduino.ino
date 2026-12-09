/**
 * mavlink_arduino.ino
 * 
 * MAVLink v2 communication for Arduino Uno
 * Inspired by ModalAI open-source VOXL MAVLink patterns
 * (https://gitlab.com/voxl-public)
 *
 * This sketch implements a lightweight MAVLink node that can:
 *   - Send heartbeat messages at 1 Hz
 *   - Send system status messages
 *   - Send attitude (roll/pitch/yaw) from sensor data
 *   - Send GPS-like position data
 *   - Send named float values (debug/telemetry)
 *   - Parse and respond to incoming MAVLink messages
 *   - Handle COMMAND_LONG (MAV_CMD) requests
 *   - Send COMMAND_ACK responses
 *
 * Wiring:
 *   - Serial (pins 0/1) used for MAVLink at 57600 baud
 *   - Optional: SoftwareSerial on pins 10/11 for debug output
 *
 * Protocol: MAVLink v2 (common message set, minimal subset)
 *
 * Memory note: Arduino Uno has 2 KB SRAM. This sketch uses a
 * hand-rolled minimal MAVLink serializer to avoid the full
 * C library's RAM footprint (~1.5 KB buffers).
 */

#include <string.h>

// ---------------------------------------------------------------------------
// MAVLink v2 constants
// ---------------------------------------------------------------------------
#define MAVLINK_STX_V2        0xFD   // MAVLink v2 start byte

// System / component IDs (ModalAI convention: companion = sysid 1, comp 196)
#define MAV_SYS_ID            1
#define MAV_COMP_ID           196    // MAV_COMP_ID_ONBOARD_COMPUTER4

// Target autopilot (usually sysid 1, compid 1 for PX4/ArduPilot)
#define TARGET_SYS_ID         1
#define TARGET_COMP_ID        1

// Message IDs (MAVLink common set)
#define MSG_ID_HEARTBEAT              0
#define MSG_ID_SYS_STATUS             1
#define MSG_ID_ATTITUDE              30
#define MSG_ID_GLOBAL_POSITION_INT   33
#define MSG_ID_COMMAND_LONG          76
#define MSG_ID_COMMAND_ACK           77
#define MSG_ID_NAMED_VALUE_FLOAT    251
#define MSG_ID_STATUSTEXT           253

// MAV_TYPE
#define MAV_TYPE_ONBOARD_CONTROLLER  18

// MAV_AUTOPILOT
#define MAV_AUTOPILOT_INVALID         8

// MAV_STATE
#define MAV_STATE_ACTIVE              4

// MAV_MODE_FLAG
#define MAV_MODE_FLAG_CUSTOM_MODE_ENABLED  1

// MAV_RESULT
#define MAV_RESULT_ACCEPTED           0
#define MAV_RESULT_DENIED             4

// MAV_SEVERITY (for STATUSTEXT)
#define MAV_SEVERITY_INFO             6

// ---------------------------------------------------------------------------
// Timing intervals (ms)
// ---------------------------------------------------------------------------
#define HEARTBEAT_INTERVAL_MS      1000
#define SYS_STATUS_INTERVAL_MS     2000
#define ATTITUDE_INTERVAL_MS        100   // 10 Hz
#define POSITION_INTERVAL_MS       1000
#define TELEMETRY_INTERVAL_MS       500

// ---------------------------------------------------------------------------
// Serial configuration
// ---------------------------------------------------------------------------
#define MAVLINK_BAUD  57600

// ---------------------------------------------------------------------------
// CRC (X.25 / MAVLink) – lookup-free, bit-by-bit for minimal RAM
// ---------------------------------------------------------------------------
static uint16_t crc_accumulate(uint8_t b, uint16_t crc) {
    uint8_t tmp;
    tmp = b ^ (uint8_t)(crc & 0xFF);
    tmp ^= (tmp << 4);
    crc = (crc >> 8)
        ^ ((uint16_t)tmp << 8)
        ^ ((uint16_t)tmp << 3)
        ^ ((uint16_t)tmp >> 4);
    return crc;
}

static uint16_t crc_calculate(const uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc = crc_accumulate(*buf++, crc);
    }
    return crc;
}

// ---------------------------------------------------------------------------
// CRC_EXTRA values per message ID (from MAVLink message definitions)
// These seed bytes ensure message-definition compatibility.
// ---------------------------------------------------------------------------
static uint8_t crc_extra_for_msgid(uint32_t msgid) {
    switch (msgid) {
        case MSG_ID_HEARTBEAT:            return 50;
        case MSG_ID_SYS_STATUS:           return 124;
        case MSG_ID_ATTITUDE:             return 39;
        case MSG_ID_GLOBAL_POSITION_INT:  return 104;
        case MSG_ID_COMMAND_LONG:         return 152;
        case MSG_ID_COMMAND_ACK:          return 143;
        case MSG_ID_NAMED_VALUE_FLOAT:    return 170;
        case MSG_ID_STATUSTEXT:           return 83;
        default:                          return 0;
    }
}

// ---------------------------------------------------------------------------
// Packet builder – assembles a MAVLink v2 frame and writes to Serial
// ---------------------------------------------------------------------------
static uint8_t g_seq = 0;  // rolling sequence number

/**
 * Send a complete MAVLink v2 packet over Serial.
 *
 * Frame layout (MAVLink v2):
 *   [STX][LEN][INCOMPAT][COMPAT][SEQ][SYSID][COMPID]
 *   [MSGID_low][MSGID_mid][MSGID_high]
 *   [PAYLOAD ... ]
 *   [CRC_low][CRC_high]
 *
 * @param msgid   24-bit message ID
 * @param payload pointer to packed payload bytes
 * @param len     payload length in bytes
 */
void mavlink_send(uint32_t msgid, const uint8_t *payload, uint8_t len) {
    uint8_t header[10];
    header[0] = MAVLINK_STX_V2;
    header[1] = len;                          // payload length
    header[2] = 0;                            // incompat_flags
    header[3] = 0;                            // compat_flags
    header[4] = g_seq++;                      // sequence
    header[5] = MAV_SYS_ID;                   // system id
    header[6] = MAV_COMP_ID;                  // component id
    header[7] = (uint8_t)(msgid & 0xFF);      // msgid low
    header[8] = (uint8_t)((msgid >> 8) & 0xFF);
    header[9] = (uint8_t)((msgid >> 16) & 0xFF);

    // CRC is computed over header[1..9] + payload + crc_extra
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 1; i < 10; i++) {
        crc = crc_accumulate(header[i], crc);
    }
    for (uint8_t i = 0; i < len; i++) {
        crc = crc_accumulate(payload[i], crc);
    }
    crc = crc_accumulate(crc_extra_for_msgid(msgid), crc);

    // Write complete frame
    Serial.write(header, 10);
    Serial.write(payload, len);
    Serial.write((uint8_t)(crc & 0xFF));
    Serial.write((uint8_t)(crc >> 8));
}

// ---------------------------------------------------------------------------
// Message builders
// ---------------------------------------------------------------------------

/**
 * HEARTBEAT (#0) – 9 bytes
 * Matches ModalAI pattern: companion computer announces itself as
 * MAV_TYPE_ONBOARD_CONTROLLER so the autopilot knows a companion is alive.
 */
void send_heartbeat() {
    uint8_t payload[9];
    memset(payload, 0, sizeof(payload));

    // custom_mode (uint32, bytes 0-3) – 0
    // type (uint8, byte 4)
    payload[4] = MAV_TYPE_ONBOARD_CONTROLLER;
    // autopilot (uint8, byte 5)
    payload[5] = MAV_AUTOPILOT_INVALID;
    // base_mode (uint8, byte 6)
    payload[6] = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    // system_status (uint8, byte 7)
    payload[7] = MAV_STATE_ACTIVE;
    // mavlink_version (uint8, byte 8) – 3 for v2
    payload[8] = 3;

    mavlink_send(MSG_ID_HEARTBEAT, payload, sizeof(payload));
}

/**
 * SYS_STATUS (#1) – 31 bytes
 * Reports battery and system health. Trimmed to essential fields.
 */
void send_sys_status(uint16_t battery_mv, int8_t battery_pct) {
    uint8_t payload[31];
    memset(payload, 0, sizeof(payload));

    // onboard_control_sensors_present (uint32, bytes 0-3) – bitmask
    uint32_t sensors = 0x00000001;  // 3D gyro present
    memcpy(&payload[0], &sensors, 4);
    // onboard_control_sensors_enabled (uint32, bytes 4-7)
    memcpy(&payload[4], &sensors, 4);
    // onboard_control_sensors_health (uint32, bytes 8-11)
    memcpy(&payload[8], &sensors, 4);
    // load (uint16, bytes 12-13) – CPU load, 0-1000 (per mille)
    uint16_t load = 250;  // 25%
    memcpy(&payload[12], &load, 2);
    // voltage_battery (uint16, bytes 14-15) – mV
    memcpy(&payload[14], &battery_mv, 2);
    // battery_remaining (int8, byte 30) – percent
    payload[30] = (uint8_t)battery_pct;

    mavlink_send(MSG_ID_SYS_STATUS, payload, sizeof(payload));
}

/**
 * ATTITUDE (#30) – 28 bytes
 * Sends roll/pitch/yaw in radians. ModalAI's VOXL sends VIO pose
 * data this way; here we send simulated or sensor-derived values.
 */
void send_attitude(uint32_t time_boot_ms,
                   float roll, float pitch, float yaw,
                   float rollspeed, float pitchspeed, float yawspeed) {
    uint8_t payload[28];
    memset(payload, 0, sizeof(payload));

    memcpy(&payload[0],  &time_boot_ms, 4);
    memcpy(&payload[4],  &roll, 4);
    memcpy(&payload[8],  &pitch, 4);
    memcpy(&payload[12], &yaw, 4);
    memcpy(&payload[16], &rollspeed, 4);
    memcpy(&payload[20], &pitchspeed, 4);
    memcpy(&payload[24], &yawspeed, 4);

    mavlink_send(MSG_ID_ATTITUDE, payload, sizeof(payload));
}

/**
 * GLOBAL_POSITION_INT (#33) – 28 bytes
 * Fused position. lat/lon in degE7, alt in mm.
 */
void send_global_position_int(uint32_t time_boot_ms,
                               int32_t lat_degE7, int32_t lon_degE7,
                               int32_t alt_mm, int32_t relative_alt_mm,
                               int16_t vx, int16_t vy, int16_t vz,
                               uint16_t hdg_cdeg) {
    uint8_t payload[28];
    memset(payload, 0, sizeof(payload));

    memcpy(&payload[0],  &time_boot_ms, 4);
    memcpy(&payload[4],  &lat_degE7, 4);
    memcpy(&payload[8],  &lon_degE7, 4);
    memcpy(&payload[12], &alt_mm, 4);
    memcpy(&payload[16], &relative_alt_mm, 4);
    memcpy(&payload[20], &vx, 2);
    memcpy(&payload[22], &vy, 2);
    memcpy(&payload[24], &vz, 2);
    memcpy(&payload[26], &hdg_cdeg, 2);

    mavlink_send(MSG_ID_GLOBAL_POSITION_INT, payload, sizeof(payload));
}

/**
 * COMMAND_ACK (#77) – 3 bytes (minimal)
 * Acknowledge a received COMMAND_LONG.
 */
void send_command_ack(uint16_t command, uint8_t result) {
    uint8_t payload[3];
    memcpy(&payload[0], &command, 2);
    payload[2] = result;

    mavlink_send(MSG_ID_COMMAND_ACK, payload, sizeof(payload));
}

/**
 * NAMED_VALUE_FLOAT (#251) – 18 bytes
 * ModalAI uses this extensively for publishing VIO quality metrics,
 * tracking confidence, etc. Name is a 10-char field.
 */
void send_named_float(uint32_t time_boot_ms, const char *name, float value) {
    uint8_t payload[18];
    memset(payload, 0, sizeof(payload));

    memcpy(&payload[0], &time_boot_ms, 4);
    memcpy(&payload[4], &value, 4);
    // name field: 10 bytes starting at offset 8
    strncpy((char *)&payload[8], name, 10);

    mavlink_send(MSG_ID_NAMED_VALUE_FLOAT, payload, sizeof(payload));
}

/**
 * STATUSTEXT (#253) – 51 bytes (severity + 50-char text)
 * Send a human-readable status string to the GCS.
 */
void send_statustext(uint8_t severity, const char *text) {
    uint8_t payload[51];
    memset(payload, 0, sizeof(payload));

    payload[0] = severity;
    strncpy((char *)&payload[1], text, 50);

    mavlink_send(MSG_ID_STATUSTEXT, payload, sizeof(payload));
}

// ---------------------------------------------------------------------------
// MAVLink v2 parser (minimal, single-message state machine)
// ---------------------------------------------------------------------------
enum ParseState {
    PARSE_IDLE,
    PARSE_GOT_STX,
    PARSE_HEADER,
    PARSE_PAYLOAD,
    PARSE_CRC
};

struct ParserCtx {
    ParseState state;
    uint8_t    header[9];      // bytes 1-9 of the frame
    uint8_t    payload[255];
    uint8_t    payload_len;
    uint8_t    header_idx;
    uint8_t    payload_idx;
    uint8_t    crc_idx;
    uint8_t    crc_bytes[2];
};

static ParserCtx parser;

void parser_init() {
    memset(&parser, 0, sizeof(parser));
    parser.state = PARSE_IDLE;
}

/**
 * Feed one byte into the parser. Returns true when a complete,
 * CRC-validated message is available.
 */
bool parser_feed(uint8_t b) {
    switch (parser.state) {
    case PARSE_IDLE:
        if (b == MAVLINK_STX_V2) {
            parser.state      = PARSE_GOT_STX;
            parser.header_idx = 0;
        }
        return false;

    case PARSE_GOT_STX:
        parser.header[parser.header_idx++] = b;
        if (parser.header_idx >= 9) {
            parser.payload_len = parser.header[0]; // first header byte = len
            parser.payload_idx = 0;
            if (parser.payload_len == 0) {
                parser.state   = PARSE_CRC;
                parser.crc_idx = 0;
            } else {
                parser.state = PARSE_PAYLOAD;
            }
        }
        return false;

    case PARSE_PAYLOAD:
        parser.payload[parser.payload_idx++] = b;
        if (parser.payload_idx >= parser.payload_len) {
            parser.state   = PARSE_CRC;
            parser.crc_idx = 0;
        }
        return false;

    case PARSE_CRC:
        parser.crc_bytes[parser.crc_idx++] = b;
        if (parser.crc_idx >= 2) {
            // Validate CRC
            uint16_t crc = 0xFFFF;
            for (uint8_t i = 0; i < 9; i++) {
                crc = crc_accumulate(parser.header[i], crc);
            }
            for (uint8_t i = 0; i < parser.payload_len; i++) {
                crc = crc_accumulate(parser.payload[i], crc);
            }
            uint32_t msgid = (uint32_t)parser.header[6]
                           | ((uint32_t)parser.header[7] << 8)
                           | ((uint32_t)parser.header[8] << 16);
            crc = crc_accumulate(crc_extra_for_msgid(msgid), crc);

            uint16_t recv_crc = (uint16_t)parser.crc_bytes[0]
                              | ((uint16_t)parser.crc_bytes[1] << 8);

            parser.state = PARSE_IDLE;
            return (crc == recv_crc);
        }
        return false;

    default:
        parser.state = PARSE_IDLE;
        return false;
    }
}

/**
 * Extract the 24-bit message ID from the last parsed header.
 */
uint32_t parser_msgid() {
    return (uint32_t)parser.header[6]
         | ((uint32_t)parser.header[7] << 8)
         | ((uint32_t)parser.header[8] << 16);
}

/**
 * Extract sender system ID from the last parsed header.
 */
uint8_t parser_sysid() {
    return parser.header[4];
}

/**
 * Extract sender component ID from the last parsed header.
 */
uint8_t parser_compid() {
    return parser.header[5];
}

// ---------------------------------------------------------------------------
// Incoming message handler
// ---------------------------------------------------------------------------
void handle_message() {
    uint32_t msgid = parser_msgid();

    switch (msgid) {
    case MSG_ID_HEARTBEAT:
        // Received a heartbeat from the autopilot – could track link health
        break;

    case MSG_ID_COMMAND_LONG: {
        // COMMAND_LONG payload: command(uint16 @offset 28), but in minimal
        // layout: param1-7 (float*7 = 28 bytes), command(uint16), target_sys,
        // target_comp, confirmation
        // Correct order: param1..param7(28), command(2), target_sys(1),
        // target_comp(1), confirmation(1)
        if (parser.payload_len >= 31) {
            uint16_t cmd;
            memcpy(&cmd, &parser.payload[28], 2);
            uint8_t tgt_sys  = parser.payload[30];
            // Only respond if targeted at us
            if (tgt_sys == MAV_SYS_ID || tgt_sys == 0) {
                // For demonstration, accept all commands
                send_command_ack(cmd, MAV_RESULT_ACCEPTED);
            }
        }
        break;
    }

    default:
        // Unknown or unhandled message
        break;
    }
}

// ---------------------------------------------------------------------------
// Simulated sensor data (replace with real sensor reads)
// ---------------------------------------------------------------------------
float sim_roll   = 0.0f;
float sim_pitch  = 0.0f;
float sim_yaw    = 0.0f;

void update_simulated_sensors(uint32_t now) {
    // Gentle oscillation for demonstration
    float t = (float)now / 1000.0f;
    sim_roll  = 0.1f * sin(t * 0.5f);
    sim_pitch = 0.05f * cos(t * 0.3f);
    sim_yaw   = fmod(t * 0.1f, 6.2832f);
}

// ---------------------------------------------------------------------------
// Arduino setup & loop
// ---------------------------------------------------------------------------
unsigned long last_heartbeat  = 0;
unsigned long last_sys_status = 0;
unsigned long last_attitude   = 0;
unsigned long last_position   = 0;
unsigned long last_telemetry  = 0;
bool          startup_sent    = false;

void setup() {
    Serial.begin(MAVLINK_BAUD);
    parser_init();
}

void loop() {
    uint32_t now = millis();

    // ---- Parse incoming bytes ----
    while (Serial.available()) {
        uint8_t b = Serial.read();
        if (parser_feed(b)) {
            handle_message();
        }
    }

    // ---- One-time startup announcement ----
    if (!startup_sent && now > 2000) {
        send_statustext(MAV_SEVERITY_INFO, "Arduino MAVLink node online");
        startup_sent = true;
    }

    // ---- Heartbeat @ 1 Hz ----
    if (now - last_heartbeat >= HEARTBEAT_INTERVAL_MS) {
        last_heartbeat = now;
        send_heartbeat();
    }

    // ---- System status @ 0.5 Hz ----
    if (now - last_sys_status >= SYS_STATUS_INTERVAL_MS) {
        last_sys_status = now;
        // Read Vcc via internal 1.1V reference (approximate)
        uint16_t battery_mv = 4200;  // placeholder
        int8_t   battery_pct = 85;
        send_sys_status(battery_mv, battery_pct);
    }

    // ---- Attitude @ 10 Hz ----
    if (now - last_attitude >= ATTITUDE_INTERVAL_MS) {
        last_attitude = now;
        update_simulated_sensors(now);
        send_attitude(now, sim_roll, sim_pitch, sim_yaw, 0.0f, 0.0f, 0.0f);
    }

    // ---- Global position @ 1 Hz ----
    if (now - last_position >= POSITION_INTERVAL_MS) {
        last_position = now;
        // Example: Chelmsford, MA area (simulated)
        int32_t lat = 425996000;   // 42.5996° N  in degE7
        int32_t lon = -714490000;  // -71.449° W  in degE7
        int32_t alt = 50000;       // 50 m in mm
        send_global_position_int(now, lat, lon, alt, alt, 0, 0, 0, 0);
    }

    // ---- Named telemetry floats @ 2 Hz ----
    if (now - last_telemetry >= TELEMETRY_INTERVAL_MS) {
        last_telemetry = now;
        // ModalAI-style: publish quality/confidence metrics
        float quality = 0.95f - 0.1f * sin((float)now / 5000.0f);
        send_named_float(now, "vio_qual", quality);
    }
}
