/**
 * mavlink_ping_host.cpp
 *
 * Pure C++ MAVLink v2 ping-pong host program.
 * Connects to Arduino UNO Q via ADB forward (TCP), sends PING messages,
 * receives PING responses, and measures round-trip latency.
 *
 * Data path: Mac → TCP localhost:5760 → ADB forward → board socat →
 *            arduino-router → ttyHS1 → STM32 Zephyr sketch
 *
 * No external dependencies — POSIX sockets only.
 *
 * Build:
 *   c++ -std=c++17 -o mavlink_ping mavlink_ping_host.cpp -lm
 *
 * Usage:
 *   ./mavlink_ping                        # default: localhost:5760, 10 pings
 *   ./mavlink_ping localhost 5760 20      # 20 pings
 */

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cmath>
#include <unistd.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <fcntl.h>
#include <poll.h>

// ======================================================================
//  MAVLink v2 constants
// ======================================================================

constexpr uint8_t  MAVLINK_STX_V2       = 0xFD;
constexpr uint8_t  HOST_SYS_ID          = 255;
constexpr uint8_t  HOST_COMP_ID         = 1;

constexpr uint32_t MSG_ID_HEARTBEAT     = 0;
constexpr uint32_t MSG_ID_PING          = 4;
constexpr uint32_t MSG_ID_STATUSTEXT    = 253;

constexpr uint8_t  CRC_EXTRA_HEARTBEAT  = 50;
constexpr uint8_t  CRC_EXTRA_PING       = 237;
constexpr uint8_t  CRC_EXTRA_STATUSTEXT = 83;

// ======================================================================
//  CRC X.25 — identical to the Arduino implementation
// ======================================================================

static uint16_t crc_accumulate(uint8_t b, uint16_t crc) {
    uint8_t tmp = b ^ static_cast<uint8_t>(crc & 0xFF);
    tmp ^= (tmp << 4);
    crc = (crc >> 8)
        ^ (static_cast<uint16_t>(tmp) << 8)
        ^ (static_cast<uint16_t>(tmp) << 3)
        ^ (static_cast<uint16_t>(tmp) >> 4);
    return crc;
}

static uint8_t crc_extra_for_msgid(uint32_t msgid) {
    switch (msgid) {
        case MSG_ID_HEARTBEAT:  return CRC_EXTRA_HEARTBEAT;
        case MSG_ID_PING:       return CRC_EXTRA_PING;
        case MSG_ID_STATUSTEXT: return CRC_EXTRA_STATUSTEXT;
        default:                return 0;
    }
}

// ======================================================================
//  Packet builder
// ======================================================================

static uint8_t g_seq = 0;

static uint16_t mavlink_pack(uint8_t *out, uint32_t msgid,
                              const uint8_t *payload, uint8_t payload_len) {
    out[0] = MAVLINK_STX_V2;
    out[1] = payload_len;
    out[2] = 0;
    out[3] = 0;
    out[4] = g_seq++;
    out[5] = HOST_SYS_ID;
    out[6] = HOST_COMP_ID;
    out[7] = static_cast<uint8_t>(msgid & 0xFF);
    out[8] = static_cast<uint8_t>((msgid >> 8) & 0xFF);
    out[9] = static_cast<uint8_t>((msgid >> 16) & 0xFF);

    std::memcpy(&out[10], payload, payload_len);

    uint16_t crc = 0xFFFF;
    for (int i = 1; i < 10; i++)
        crc = crc_accumulate(out[i], crc);
    for (int i = 0; i < payload_len; i++)
        crc = crc_accumulate(payload[i], crc);
    crc = crc_accumulate(crc_extra_for_msgid(msgid), crc);

    uint16_t idx = 10 + payload_len;
    out[idx]     = static_cast<uint8_t>(crc & 0xFF);
    out[idx + 1] = static_cast<uint8_t>(crc >> 8);
    return idx + 2;
}

// ======================================================================
//  Timing
// ======================================================================

static uint64_t now_usec() {
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    return static_cast<uint64_t>(tv.tv_sec) * 1000000ULL
         + static_cast<uint64_t>(tv.tv_usec);
}

// ======================================================================
//  Message builders
// ======================================================================

static uint16_t build_ping(uint8_t *out, uint32_t seq) {
    uint8_t payload[14];
    uint64_t ts = now_usec();
    std::memcpy(&payload[0], &ts, 8);
    std::memcpy(&payload[8], &seq, 4);
    payload[12] = 0;   // target_system = 0 → request
    payload[13] = 0;   // target_component = 0 → request
    return mavlink_pack(out, MSG_ID_PING, payload, 14);
}

// ======================================================================
//  MAVLink v2 parser
// ======================================================================

enum class ParseState { IDLE, GOT_STX, PAYLOAD, CRC_PHASE };

struct ParserCtx {
    ParseState state = ParseState::IDLE;
    uint8_t  header[9]{};
    uint8_t  payload[255]{};
    uint8_t  payload_len = 0;
    uint8_t  header_idx  = 0;
    uint8_t  payload_idx = 0;
    uint8_t  crc_idx     = 0;
    uint8_t  crc_bytes[2]{};
};

static void parser_init(ParserCtx &p) {
    std::memset(&p, 0, sizeof(p));
    p.state = ParseState::IDLE;
}

static bool parser_feed(ParserCtx &p, uint8_t b) {
    switch (p.state) {
    case ParseState::IDLE:
        if (b == MAVLINK_STX_V2) {
            p.state      = ParseState::GOT_STX;
            p.header_idx = 0;
        }
        return false;

    case ParseState::GOT_STX:
        p.header[p.header_idx++] = b;
        if (p.header_idx >= 9) {
            p.payload_len = p.header[0];
            p.payload_idx = 0;
            if (p.payload_len == 0) {
                p.state   = ParseState::CRC_PHASE;
                p.crc_idx = 0;
            } else {
                p.state = ParseState::PAYLOAD;
            }
        }
        return false;

    case ParseState::PAYLOAD:
        p.payload[p.payload_idx++] = b;
        if (p.payload_idx >= p.payload_len) {
            p.state   = ParseState::CRC_PHASE;
            p.crc_idx = 0;
        }
        return false;

    case ParseState::CRC_PHASE:
        p.crc_bytes[p.crc_idx++] = b;
        if (p.crc_idx >= 2) {
            uint16_t crc = 0xFFFF;
            for (int i = 0; i < 9; i++)
                crc = crc_accumulate(p.header[i], crc);
            for (int i = 0; i < p.payload_len; i++)
                crc = crc_accumulate(p.payload[i], crc);

            uint32_t msgid = static_cast<uint32_t>(p.header[6])
                           | (static_cast<uint32_t>(p.header[7]) << 8)
                           | (static_cast<uint32_t>(p.header[8]) << 16);
            crc = crc_accumulate(crc_extra_for_msgid(msgid), crc);

            uint16_t recv_crc = static_cast<uint16_t>(p.crc_bytes[0])
                              | (static_cast<uint16_t>(p.crc_bytes[1]) << 8);

            p.state = ParseState::IDLE;
            return (crc == recv_crc);
        }
        return false;
    }
    p.state = ParseState::IDLE;
    return false;
}

static uint32_t parser_msgid(const ParserCtx &p) {
    return static_cast<uint32_t>(p.header[6])
         | (static_cast<uint32_t>(p.header[7]) << 8)
         | (static_cast<uint32_t>(p.header[8]) << 16);
}

static uint8_t parser_sysid(const ParserCtx &p) { return p.header[4]; }

// ======================================================================
//  TCP connection (for ADB forward)
// ======================================================================

static int tcp_connect(const char *host, int port) {
    struct addrinfo hints{}, *res;
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;

    char port_str[16];
    std::snprintf(port_str, sizeof(port_str), "%d", port);

    if (getaddrinfo(host, port_str, &hints, &res) != 0) {
        std::fprintf(stderr, "Error: cannot resolve %s\n", host);
        return -1;
    }

    int fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
        perror("socket");
        freeaddrinfo(res);
        return -1;
    }

    if (connect(fd, res->ai_addr, res->ai_addrlen) < 0) {
        perror("connect");
        close(fd);
        freeaddrinfo(res);
        return -1;
    }

    freeaddrinfo(res);

    // Disable Nagle for low latency
    int flag = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));

    return fd;
}

// ======================================================================
//  Main — ping-pong loop
// ======================================================================

int main(int argc, char *argv[]) {
    const char *host  = "localhost";
    int         port  = 5760;
    int         count = 10;

    if (argc >= 2) host  = argv[1];
    if (argc >= 3) port  = std::atoi(argv[2]);
    if (argc >= 4) count = std::atoi(argv[3]);

    std::printf("MAVLink Ping — connecting to %s:%d (via ADB forward)\n", host, port);

    int fd = tcp_connect(host, port);
    if (fd < 0) return 1;

    std::printf("Connected. Waiting for heartbeat...\n");

    ParserCtx px;
    parser_init(px);

    uint8_t rxbuf[512];
    bool got_heartbeat = false;
    uint64_t wait_start = now_usec();

    while (!got_heartbeat) {
        if (now_usec() - wait_start > 15000000ULL) {   // 15s timeout
            std::fprintf(stderr, "Timeout waiting for heartbeat\n");
            close(fd);
            return 1;
        }

        struct pollfd pfd = { .fd = fd, .events = POLLIN, .revents = 0 };
        if (poll(&pfd, 1, 1000) > 0) {
            ssize_t n = read(fd, rxbuf, sizeof(rxbuf));
            if (n <= 0) { std::fprintf(stderr, "Connection lost\n"); close(fd); return 1; }
            for (ssize_t i = 0; i < n; i++) {
                if (parser_feed(px, rxbuf[i])) {
                    uint32_t mid = parser_msgid(px);
                    if (mid == MSG_ID_HEARTBEAT) {
                        std::printf("  Heartbeat received (sysid=%d)\n", parser_sysid(px));
                        got_heartbeat = true;
                        break;
                    }
                    if (mid == MSG_ID_STATUSTEXT && px.payload_len >= 2) {
                        std::printf("  Status: %.*s\n", px.payload_len - 1, &px.payload[1]);
                    }
                }
            }
        }
    }

    // Ping-pong loop
    std::printf("\n--- MAVLink PING %s:%d ---\n\n", host, port);

    uint8_t txbuf[64];
    auto *rtt_values = new double[count];
    int received = 0;
    int lost     = 0;

    for (int seq = 0; seq < count; seq++) {
        uint16_t plen = build_ping(txbuf, static_cast<uint32_t>(seq));
        uint64_t send_time = now_usec();

        if (write(fd, txbuf, plen) != plen) {
            std::fprintf(stderr, "Write failed\n");
            break;
        }

        bool got_reply = false;
        uint64_t deadline = send_time + 2000000ULL;

        parser_init(px);

        while (!got_reply && now_usec() < deadline) {
            struct pollfd pfd = { .fd = fd, .events = POLLIN, .revents = 0 };
            int remaining_ms = static_cast<int>((deadline - now_usec()) / 1000);
            if (remaining_ms <= 0) break;

            if (poll(&pfd, 1, remaining_ms) > 0) {
                ssize_t n = read(fd, rxbuf, sizeof(rxbuf));
                if (n <= 0) break;
                for (ssize_t i = 0; i < n; i++) {
                    if (parser_feed(px, rxbuf[i])) {
                        uint32_t mid = parser_msgid(px);
                        if (mid == MSG_ID_PING && px.payload_len >= 14) {
                            uint8_t tgt_sys = px.payload[12];
                            if (tgt_sys == HOST_SYS_ID) {
                                uint64_t echo_ts;
                                uint32_t echo_seq;
                                std::memcpy(&echo_ts,  &px.payload[0], 8);
                                std::memcpy(&echo_seq, &px.payload[8], 4);

                                double rtt_ms = static_cast<double>(now_usec() - echo_ts) / 1000.0;
                                rtt_values[received] = rtt_ms;
                                received++;

                                std::printf("  ping_seq=%u  rtt=%.3f ms  (from sysid=%d)\n",
                                            echo_seq, rtt_ms, parser_sysid(px));
                                got_reply = true;
                            }
                        }
                        if (mid == MSG_ID_STATUSTEXT && px.payload_len >= 2) {
                            std::printf("  [status] %.*s\n", px.payload_len - 1, &px.payload[1]);
                        }
                    }
                }
            }
        }

        if (!got_reply) {
            std::printf("  ping_seq=%d  *** timeout ***\n", seq);
            lost++;
        }

        usleep(100000);  // 100ms between pings
    }

    // Statistics
    std::printf("\n--- ping statistics ---\n");
    std::printf("%d packets sent, %d received, %d lost (%.0f%% loss)\n",
                count, received, lost,
                count > 0 ? (100.0 * lost / count) : 0.0);

    if (received > 0) {
        double sum = 0, min_rtt = 1e9, max_rtt = 0;
        for (int i = 0; i < received; i++) {
            sum += rtt_values[i];
            if (rtt_values[i] < min_rtt) min_rtt = rtt_values[i];
            if (rtt_values[i] > max_rtt) max_rtt = rtt_values[i];
        }
        double avg = sum / received;
        double variance = 0;
        for (int i = 0; i < received; i++) {
            double d = rtt_values[i] - avg;
            variance += d * d;
        }
        double stddev = std::sqrt(variance / received);

        std::printf("rtt min/avg/max/stddev = %.3f/%.3f/%.3f/%.3f ms\n",
                    min_rtt, avg, max_rtt, stddev);
    }

    delete[] rtt_values;
    close(fd);
    return lost > 0 ? 1 : 0;
}
