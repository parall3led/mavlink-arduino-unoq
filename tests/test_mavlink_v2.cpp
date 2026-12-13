// test_mavlink_v2.cpp — self-contained unit tests for the MAVLink v2 helper.
//
// Covers:
//   1. X.25 CRC against two reference test vectors (canonical CRC-16/MCRF4XX)
//   2. pack/parse round-trip for HEARTBEAT, PING, STATUSTEXT
//   3. Parser rejects a frame with a corrupted CRC byte
//   4. Parser resyncs after noise bytes
//
// Build & run: see tests/Makefile (or `make test` at repo root).

#include "../include/mavlink_v2.hpp"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>

namespace mv = mavlink_v2;

static int g_failures = 0;
#define EXPECT_EQ(a, b) do {                                                   \
    auto _a = (a); auto _b = (b);                                              \
    if (_a != _b) {                                                            \
        std::printf("  FAIL %s:%d: %s == %s  (got 0x%llx vs 0x%llx)\n",        \
                    __FILE__, __LINE__, #a, #b,                                \
                    (unsigned long long)_a, (unsigned long long)_b);           \
        ++g_failures;                                                          \
    }                                                                          \
} while (0)

#define EXPECT_TRUE(x) do {                                                    \
    if (!(x)) { std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #x);     \
                ++g_failures; }                                                \
} while (0)

// ---- 1. CRC reference vectors ---------------------------------------------
// CRC-16/MCRF4XX (== MAVLink X.25 variant): init 0xFFFF, poly 0x1021, refIn,
// refOut, no final XOR. Test vectors from reveng / libcrc.

static uint16_t crc_of_bytes(const uint8_t *buf, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) crc = mv::crc_accumulate(buf[i], crc);
    return crc;
}

static void test_crc_vectors() {
    std::printf("test_crc_vectors\n");
    // "123456789"
    const char *s1 = "123456789";
    EXPECT_EQ(crc_of_bytes((const uint8_t*)s1, 9), 0x6F91);
    // empty + 1-byte are sanity-only; the canonical check is "123456789" above.
    const uint8_t s2[] = {0x41};
    EXPECT_EQ(crc_of_bytes(s2, 1), 0x5C0A);
    // empty buffer → init value
    EXPECT_EQ(crc_of_bytes(nullptr, 0), 0xFFFF);
}

// ---- 2. Pack/parse round-trip ---------------------------------------------

static void test_roundtrip_heartbeat() {
    std::printf("test_roundtrip_heartbeat\n");
    uint8_t payload[9] = {
        0, 0, 0, 0,   // custom_mode
        18,           // type: ONBOARD_CONTROLLER
        8,            // autopilot
        0,            // base_mode
        4,            // system_status
        3,            // mavlink_version
    };
    uint8_t frame[64];
    uint16_t n = mv::pack(frame, sizeof(frame), mv::MSG_ID_HEARTBEAT, payload, 9,
                          /*sys*/ 1, /*comp*/ 196, /*seq*/ 42);
    EXPECT_EQ(n, 10 + 9 + 2);
    EXPECT_EQ(frame[0], mv::STX);

    mv::Parser p;
    bool landed = false;
    for (uint16_t i = 0; i < n; i++) if (p.feed(frame[i])) landed = true;
    EXPECT_TRUE(landed);
    EXPECT_EQ(p.msgid(), mv::MSG_ID_HEARTBEAT);
    EXPECT_EQ(p.sysid(), 1);
    EXPECT_EQ(p.compid(), 196);
    EXPECT_EQ(p.seq(), 42);
    EXPECT_EQ(std::memcmp(p.payload, payload, 9), 0);
}

static void test_roundtrip_ping() {
    std::printf("test_roundtrip_ping\n");
    uint8_t payload[14];
    uint64_t ts = 0x0123456789ABCDEFull;
    uint32_t seq = 0xDEADBEEF;
    std::memcpy(&payload[0], &ts, 8);
    std::memcpy(&payload[8], &seq, 4);
    payload[12] = 0;
    payload[13] = 0;

    uint8_t frame[64];
    uint16_t n = mv::pack(frame, sizeof(frame), mv::MSG_ID_PING, payload, 14, 255, 1, 7);

    mv::Parser p;
    bool landed = false;
    for (uint16_t i = 0; i < n; i++) if (p.feed(frame[i])) landed = true;
    EXPECT_TRUE(landed);
    EXPECT_EQ(p.msgid(), mv::MSG_ID_PING);

    uint64_t rx_ts; uint32_t rx_seq;
    std::memcpy(&rx_ts,  &p.payload[0], 8);
    std::memcpy(&rx_seq, &p.payload[8], 4);
    EXPECT_EQ(rx_ts,  ts);
    EXPECT_EQ(rx_seq, seq);
}

static void test_roundtrip_local_position_ned() {
    std::printf("test_roundtrip_local_position_ned\n");
    // LOCAL_POSITION_NED: uint32 time_boot_ms + 6 * float (x,y,z,vx,vy,vz)
    uint8_t payload[28] = {};
    uint32_t t = 1234567;
    float x = 1.5f, y = -2.25f, z = 10.0f, vx = 0.1f, vy = 0.2f, vz = -0.05f;
    std::memcpy(&payload[0],  &t,  4);
    std::memcpy(&payload[4],  &x,  4);
    std::memcpy(&payload[8],  &y,  4);
    std::memcpy(&payload[12], &z,  4);
    std::memcpy(&payload[16], &vx, 4);
    std::memcpy(&payload[20], &vy, 4);
    std::memcpy(&payload[24], &vz, 4);

    uint8_t frame[64];
    uint16_t n = mv::pack(frame, sizeof(frame), mv::MSG_ID_LOCAL_POSITION_NED,
                          payload, 28, 1, 196, 0);
    mv::Parser p;
    bool landed = false;
    for (uint16_t i = 0; i < n; i++) if (p.feed(frame[i])) landed = true;
    EXPECT_TRUE(landed);
    EXPECT_EQ(p.msgid(), mv::MSG_ID_LOCAL_POSITION_NED);
    float rx_x; std::memcpy(&rx_x, &p.payload[4], 4);
    EXPECT_TRUE(rx_x == x);
}

static void test_roundtrip_statustext() {
    std::printf("test_roundtrip_statustext\n");
    uint8_t payload[51] = {};
    payload[0] = 6;  // severity: INFO
    std::memcpy(&payload[1], "hello mavlink", 13);

    uint8_t frame[128];
    uint16_t n = mv::pack(frame, sizeof(frame), mv::MSG_ID_STATUSTEXT, payload, 51, 1, 196, 0);

    mv::Parser p;
    bool landed = false;
    for (uint16_t i = 0; i < n; i++) if (p.feed(frame[i])) landed = true;
    EXPECT_TRUE(landed);
    EXPECT_EQ(p.msgid(), mv::MSG_ID_STATUSTEXT);
    EXPECT_EQ(p.payload[0], 6);
    EXPECT_EQ(std::memcmp(&p.payload[1], "hello mavlink", 13), 0);
}

// ---- 3. CRC corruption → rejected frame -----------------------------------

static void test_crc_corruption_rejected() {
    std::printf("test_crc_corruption_rejected\n");
    uint8_t payload[9] = {0};
    uint8_t frame[64];
    uint16_t n = mv::pack(frame, sizeof(frame), mv::MSG_ID_HEARTBEAT, payload, 9, 1, 196, 0);
    frame[n - 1] ^= 0xFF;  // corrupt the high CRC byte

    mv::Parser p;
    bool landed = false;
    for (uint16_t i = 0; i < n; i++) if (p.feed(frame[i])) landed = true;
    EXPECT_TRUE(!landed);
}

// ---- 4a. pack() rejects an undersized buffer ------------------------------

static void test_pack_overflow_returns_zero() {
    std::printf("test_pack_overflow_returns_zero\n");
    uint8_t payload[9] = {};
    uint8_t tiny[10];  // too small — need at least 12 + 9 = 21
    EXPECT_EQ(mv::pack(tiny, sizeof(tiny), mv::MSG_ID_HEARTBEAT, payload, 9,
                       1, 196, 0),
              0u);
}

// ---- 4b. Signed frames are rejected (INCOMPAT_FLAGS != 0) -----------------

static void test_parser_rejects_signed_frame() {
    std::printf("test_parser_rejects_signed_frame\n");
    uint8_t payload[9] = {};
    uint8_t frame[64];
    uint16_t n = mv::pack(frame, sizeof(frame), mv::MSG_ID_HEARTBEAT, payload, 9,
                          1, 196, 0);
    frame[2] = 0x01;  // INCOMPAT_FLAGS = 1 → signed; our parser must drop it
    mv::Parser p;
    bool landed = false;
    for (uint16_t i = 0; i < n; i++) if (p.feed(frame[i])) landed = true;
    EXPECT_TRUE(!landed);
}

// ---- 5. Parser resyncs after noise ----------------------------------------

static void test_parser_resync_after_noise() {
    std::printf("test_parser_resync_after_noise\n");
    uint8_t payload[9] = {0};
    uint8_t frame[64];
    uint16_t n = mv::pack(frame, sizeof(frame), mv::MSG_ID_HEARTBEAT, payload, 9, 1, 196, 0);

    const uint8_t noise[] = {0x00, 0xFF, 0xAA, 0x55, 0xFE /* v1 STX */, 0x11};

    mv::Parser p;
    bool landed = false;
    for (uint8_t b : noise)       p.feed(b);
    for (uint16_t i = 0; i < n; i++) if (p.feed(frame[i])) landed = true;
    EXPECT_TRUE(landed);
    EXPECT_EQ(p.msgid(), mv::MSG_ID_HEARTBEAT);
}

// ---- 6. Back-to-back frames parse cleanly, with noise between -------------

static void test_parser_back_to_back() {
    std::printf("test_parser_back_to_back\n");
    uint8_t hb_payload[9]  = {};
    uint8_t ping_payload[14] = {};
    hb_payload[4] = 18;  // ONBOARD_CONTROLLER
    uint8_t frame_a[64], frame_b[64];
    uint16_t na = mv::pack(frame_a, sizeof(frame_a), mv::MSG_ID_HEARTBEAT,
                           hb_payload,   9,  1, 196, 0);
    uint16_t nb = mv::pack(frame_b, sizeof(frame_b), mv::MSG_ID_PING,
                           ping_payload, 14, 1, 196, 1);

    mv::Parser p;
    int landed = 0;
    for (uint16_t i = 0; i < na; i++) if (p.feed(frame_a[i])) ++landed;
    // garbage between two valid frames
    for (uint8_t g : {0x55, 0x55, 0xAA}) p.feed(g);
    uint32_t last_msgid = 0;
    for (uint16_t i = 0; i < nb; i++) {
        if (p.feed(frame_b[i])) { ++landed; last_msgid = p.msgid(); }
    }
    EXPECT_EQ(landed, 2);
    EXPECT_EQ(last_msgid, mv::MSG_ID_PING);
}

int main() {
    test_crc_vectors();
    test_roundtrip_heartbeat();
    test_roundtrip_ping();
    test_roundtrip_local_position_ned();
    test_roundtrip_statustext();
    test_crc_corruption_rejected();
    test_pack_overflow_returns_zero();
    test_parser_rejects_signed_frame();
    test_parser_resync_after_noise();
    test_parser_back_to_back();

    if (g_failures) {
        std::printf("\n%d test failure(s)\n", g_failures);
        return 1;
    }
    std::printf("\nAll tests passed.\n");
    return 0;
}
