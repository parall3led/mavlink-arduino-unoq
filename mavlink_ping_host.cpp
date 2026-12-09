// mavlink_ping_host.cpp
//
// Pure C++17 MAVLink v2 ping-pong host program. Connects to Arduino UNO Q
// via ADB-forwarded TCP, sends PING messages, receives PING responses, and
// measures round-trip latency.
//
// Data path: Mac → TCP localhost:5761 → ADB forward → board socat →
//            arduino-router → ttyHS1 → STM32 Zephyr sketch
//
// No external deps — POSIX sockets only. Build: see Makefile.
// Usage:
//   ./mavlink_ping                        # localhost:5761, 10 pings
//   ./mavlink_ping localhost 5761 20      # 20 pings

#include "mavlink_v2.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

// MSG_NOSIGNAL isn't portable — on macOS we rely on SO_NOSIGPIPE / SIG_IGN.
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

namespace mv = mavlink_v2;

namespace {

constexpr uint8_t  HOST_SYSID      = 255;
constexpr uint8_t  HOST_COMPID     = 1;
constexpr int      PING_TIMEOUT_MS = 1000;
constexpr std::chrono::milliseconds INTER_PING_GAP{100};

uint64_t now_usec() {
    using namespace std::chrono;
    return duration_cast<microseconds>(
               steady_clock::now().time_since_epoch()).count();
}

uint16_t build_ping(uint8_t *out, size_t out_cap, uint32_t seq, uint8_t frame_seq) {
    uint8_t payload[14] = {};
    uint64_t ts = now_usec();
    std::memcpy(&payload[0], &ts,  8);
    std::memcpy(&payload[8], &seq, 4);
    // payload[12..13] = 0 → outgoing request (target_system / component both 0)
    return mv::pack(out, out_cap, mv::MSG_ID_PING, payload, 14,
                    HOST_SYSID, HOST_COMPID, frame_seq);
}

int tcp_connect(const char *host, int port) {
    addrinfo hints{};
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;

    char port_str[16];
    std::snprintf(port_str, sizeof(port_str), "%d", port);

    addrinfo *res = nullptr;
    if (int err = getaddrinfo(host, port_str, &hints, &res); err != 0) {
        std::fprintf(stderr, "getaddrinfo: %s\n", gai_strerror(err));
        return -1;
    }

    int sock = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (sock < 0) {
        std::perror("socket");
        freeaddrinfo(res);
        return -1;
    }
    if (connect(sock, res->ai_addr, res->ai_addrlen) < 0) {
        std::perror("connect");
        close(sock);
        freeaddrinfo(res);
        return -1;
    }
    freeaddrinfo(res);

    int flag = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));
#ifdef SO_NOSIGPIPE
    setsockopt(sock, SOL_SOCKET, SO_NOSIGPIPE, &flag, sizeof(flag));
#endif
    return sock;
}

// Returns true on match. Sets *rtt_ms to the elapsed time from sent_at to
// the match. Returns false on timeout; sets *fatal if the socket died so the
// caller can stop the outer loop.
bool wait_for_ping_reply(int sock, mv::Parser &parser, uint32_t want_seq,
                         uint64_t sent_at, double *rtt_ms, bool *fatal) {
    *fatal = false;
    uint64_t deadline = now_usec() + PING_TIMEOUT_MS * 1000ULL;
    for (;;) {
        int64_t remain_us = static_cast<int64_t>(deadline) - static_cast<int64_t>(now_usec());
        if (remain_us <= 0) return false;
        pollfd pfd{sock, POLLIN, 0};
        if (poll(&pfd, 1, static_cast<int>(remain_us / 1000)) <= 0) return false;

        uint8_t rx[512];
        ssize_t nr = recv(sock, rx, sizeof(rx), 0);
        if (nr <= 0) { std::perror("recv"); *fatal = true; return false; }

        for (ssize_t j = 0; j < nr; j++) {
            if (!parser.feed(rx[j])) continue;
            if (parser.msgid() != mv::MSG_ID_PING) continue;
            uint32_t rx_seq;
            std::memcpy(&rx_seq, &parser.payload[8], 4);
            if (rx_seq != want_seq) continue;  // straggler from a prior iter
            *rtt_ms = (now_usec() - sent_at) / 1000.0;
            return true;
        }
    }
}

int parse_positive_int(const char *s, int fallback) {
    if (!s) return fallback;
    char *end = nullptr;
    errno = 0;
    long v = std::strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v <= 0 || v > 1'000'000)
        return fallback;
    return static_cast<int>(v);
}

}  // namespace

int main(int argc, char *argv[]) {
    const char *host    = (argc > 1) ? argv[1] : "localhost";
    const int   port    = parse_positive_int(argc > 2 ? argv[2] : nullptr, 5761);
    const int   n_pings = parse_positive_int(argc > 3 ? argv[3] : nullptr, 10);
    std::signal(SIGPIPE, SIG_IGN);

    std::printf("Connecting to %s:%d ...\n", host, port);
    int sock = tcp_connect(host, port);
    if (sock < 0) return 1;
    std::printf("Connected.\n\n");

    mv::Parser parser;
    std::vector<double> rtts;
    rtts.reserve(n_pings);

    uint8_t frame_seq = 0;
    for (int i = 0; i < n_pings; i++) {
        uint8_t  tx[64];
        uint32_t ping_seq = static_cast<uint32_t>(i);
        uint16_t n = build_ping(tx, sizeof(tx), ping_seq, frame_seq++);
        uint64_t sent_at = now_usec();

        if (send(sock, tx, n, MSG_NOSIGNAL) != static_cast<ssize_t>(n)) {
            std::perror("send");
            break;
        }

        double rtt_ms = 0;
        bool   fatal  = false;
        if (wait_for_ping_reply(sock, parser, ping_seq, sent_at, &rtt_ms, &fatal)) {
            rtts.push_back(rtt_ms);
            std::printf("  [%2d] seq=%u  rtt=%.2f ms  sysid=%u\n",
                        i, ping_seq, rtt_ms, parser.sysid());
        } else {
            std::printf("  [%2d] timeout\n", i);
            if (fatal) break;
        }

        std::this_thread::sleep_for(INTER_PING_GAP);
    }

    close(sock);

    if (rtts.empty()) {
        std::printf("\nNo responses.\n");
        return 3;
    }
    const auto [mn, mx] = std::minmax_element(rtts.begin(), rtts.end());
    double sum = 0;
    for (double v : rtts) sum += v;
    std::printf("\n%zu/%d responses  mean=%.2f  min=%.2f  max=%.2f ms\n",
                rtts.size(), n_pings, sum / rtts.size(), *mn, *mx);
    return 0;
}
