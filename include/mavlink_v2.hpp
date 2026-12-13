// mavlink_v2.hpp — minimal, header-only MAVLink v2 encode/decode.
//
// Shared by the host ping program and the unit tests. No MAVLink C library,
// no dependencies beyond C++17. Supports only the three messages this repo
// cares about (HEARTBEAT, PING, STATUSTEXT). CRC is X.25 bit-by-bit, same
// byte-for-byte as pymavlink / ArduPilot.

#pragma once

#include <cstdint>
#include <cstring>

namespace mavlink_v2 {

inline constexpr uint8_t STX = 0xFD;

inline constexpr uint32_t MSG_ID_HEARTBEAT         = 0;
inline constexpr uint32_t MSG_ID_PING              = 4;
inline constexpr uint32_t MSG_ID_LOCAL_POSITION_NED = 32;
inline constexpr uint32_t MSG_ID_STATUSTEXT        = 253;

// CRC_EXTRA bytes come from the MAVLink dialect XML (common.xml) and are
// stable across every MAVLink v2 dialect currently in flight.
inline constexpr uint8_t CRC_EXTRA_HEARTBEAT          = 50;
inline constexpr uint8_t CRC_EXTRA_PING               = 237;
inline constexpr uint8_t CRC_EXTRA_LOCAL_POSITION_NED = 185;
inline constexpr uint8_t CRC_EXTRA_STATUSTEXT         = 83;

// X.25 CRC, single-byte accumulate. Init with 0xFFFF; feed every byte
// after the STX (header + payload + CRC_EXTRA), then compare the two-byte
// little-endian CRC at the tail.
inline uint16_t crc_accumulate(uint8_t b, uint16_t crc) {
    uint8_t tmp = b ^ static_cast<uint8_t>(crc & 0xFF);
    tmp ^= (tmp << 4);
    crc = (crc >> 8)
        ^ (static_cast<uint16_t>(tmp) << 8)
        ^ (static_cast<uint16_t>(tmp) << 3)
        ^ (static_cast<uint16_t>(tmp) >> 4);
    return crc;
}

inline uint8_t crc_extra_for_msgid(uint32_t msgid) {
    switch (msgid) {
        case MSG_ID_HEARTBEAT:          return CRC_EXTRA_HEARTBEAT;
        case MSG_ID_PING:               return CRC_EXTRA_PING;
        case MSG_ID_LOCAL_POSITION_NED: return CRC_EXTRA_LOCAL_POSITION_NED;
        case MSG_ID_STATUSTEXT:         return CRC_EXTRA_STATUSTEXT;
        default:                        return 0;
    }
}

// Pack one MAVLink v2 frame into `out`. Returns the total number of bytes
// written (10-byte header + payload + 2-byte CRC), or 0 if `out_cap` is too
// small to hold the frame. `sysid` and `compid` are the sender; `seq` is
// monotonic per-link.
inline uint16_t pack(uint8_t *out, size_t out_cap,
                     uint32_t msgid,
                     const uint8_t *payload, uint8_t payload_len,
                     uint8_t sysid, uint8_t compid, uint8_t seq) {
    const size_t needed = 12u + payload_len;
    if (out_cap < needed) return 0;
    out[0] = STX;
    out[1] = payload_len;
    out[2] = 0;         // INCOMPAT_FLAGS
    out[3] = 0;         // COMPAT_FLAGS
    out[4] = seq;
    out[5] = sysid;
    out[6] = compid;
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

// State-machine parser: feed one byte at a time; returns true when a full
// frame with a valid CRC has landed (payload / header available via getters).
// Invalid CRC silently resets to IDLE — that's the standard MAVLink behavior.
enum class ParseState { IDLE, GOT_STX, PAYLOAD, CRC_PHASE };

struct Parser {
    ParseState state = ParseState::IDLE;
    uint8_t  header[9]{};  // LEN, INCOMPAT, COMPAT, SEQ, SYSID, COMPID, MSGID[3]
    uint8_t  payload[255]{};
    uint8_t  payload_len = 0;
    uint8_t  header_idx  = 0;
    uint8_t  payload_idx = 0;
    uint8_t  crc_idx     = 0;
    uint8_t  crc_bytes[2]{};

    void reset() { *this = Parser{}; }

    bool feed(uint8_t b) {
        switch (state) {
        case ParseState::IDLE:
            if (b == STX) {
                state       = ParseState::GOT_STX;
                header_idx  = 0;
                payload_idx = 0;
                crc_idx     = 0;
            }
            return false;

        case ParseState::GOT_STX:
            header[header_idx++] = b;
            if (header_idx >= 9) {
                payload_len = header[0];
                // Reject signed frames (INCOMPAT_FLAGS=0x01, 13 extra bytes
                // that we don't model) — any non-zero incompat byte drops us.
                if (header[1] != 0) { state = ParseState::IDLE; return false; }
                state = (payload_len == 0) ? ParseState::CRC_PHASE
                                           : ParseState::PAYLOAD;
            }
            return false;

        case ParseState::PAYLOAD:
            payload[payload_idx++] = b;
            if (payload_idx >= payload_len) {
                state   = ParseState::CRC_PHASE;
                crc_idx = 0;
            }
            return false;

        case ParseState::CRC_PHASE:
            crc_bytes[crc_idx++] = b;
            if (crc_idx >= 2) {
                uint16_t crc = 0xFFFF;
                for (int i = 0; i < 9; i++)
                    crc = crc_accumulate(header[i], crc);
                for (int i = 0; i < payload_len; i++)
                    crc = crc_accumulate(payload[i], crc);
                crc = crc_accumulate(crc_extra_for_msgid(msgid()), crc);

                uint16_t recv = static_cast<uint16_t>(crc_bytes[0])
                              | (static_cast<uint16_t>(crc_bytes[1]) << 8);
                state = ParseState::IDLE;
                return (crc == recv);
            }
            return false;
        }
        state = ParseState::IDLE;
        return false;
    }

    uint32_t msgid() const {
        return static_cast<uint32_t>(header[6])
             | (static_cast<uint32_t>(header[7]) << 8)
             | (static_cast<uint32_t>(header[8]) << 16);
    }
    uint8_t sysid()  const { return header[4]; }
    uint8_t compid() const { return header[5]; }
    uint8_t seq()    const { return header[3]; }
};

}  // namespace mavlink_v2
