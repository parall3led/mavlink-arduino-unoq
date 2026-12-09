#pragma once
#include <stdint.h>

/* Parser types — kept here so Arduino's forward-declaration injector
   sees them before any function signatures that reference them. */

#define MAVLINK_MAX_PAYLOAD 255

enum ParseState
{
    PARSE_IDLE,
    PARSE_HEADER,
    PARSE_PAYLOAD,
    PARSE_CRC
};

struct Parser
{
    ParseState state;

    uint8_t header[9];
    uint8_t payload[MAVLINK_MAX_PAYLOAD];
    uint8_t crc_bytes[2];

    uint8_t payload_len;
    uint8_t header_idx;
    uint8_t payload_idx;
    uint8_t crc_idx;
};
