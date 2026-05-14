/**
 * packet.h — Binary packet protocol (shared between ESP32 and Mac).
 *
 * Frame format:
 *   [0xAA] [TYPE:1B] [LEN:4B LE] [PAYLOAD:N] [CRC8:1B]
 *
 * Exposes:
 *   crc8()          — CRC-8 with poly 0x07, init 0x00
 *   packet_encode() — build a framed packet into caller-provided buffer
 *   PacketParser    — byte-at-a-time state machine for robust parsing
 */

#ifndef PACKET_H
#define PACKET_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ── Message types ──────────────────────────────────────── */
#define MSG_JPEG_FRAME  0x01
#define MSG_IMU_DATA    0x02
#define MSG_ALERT       0x03

/* ── Start byte ─────────────────────────────────────────── */
#define PACKET_START    0xAA

/* ── Header overhead: START(1) + TYPE(1) + LEN(4) + CRC(1) = 7 */
#define PACKET_OVERHEAD 7

/* ── Maximum payload we will ever receive (ALERT = 3 bytes) */
#define MAX_RX_PAYLOAD  16

/* ── CRC-8 ──────────────────────────────────────────────── */
uint8_t crc8(const uint8_t *data, size_t len);

/* ── Packet encoder ─────────────────────────────────────── */
/**
 * Encode a complete packet into `out`.
 * `out` must have room for plen + PACKET_OVERHEAD bytes.
 * Returns total encoded length.
 */
size_t packet_encode(uint8_t type, const uint8_t *payload, uint32_t plen, uint8_t *out);

/* ── Packet parser (state machine) ──────────────────────── */
typedef enum {
    PS_WAIT_START,
    PS_WAIT_TYPE,
    PS_WAIT_LEN,
    PS_WAIT_PAYLOAD,
    PS_WAIT_CRC
} PacketParserState;

typedef struct {
    PacketParserState state;
    uint8_t  type;
    uint32_t payload_len;
    uint32_t payload_idx;
    uint8_t  len_buf[4];
    uint8_t  len_idx;
    uint8_t  payload[MAX_RX_PAYLOAD];
    uint8_t  crc_accum;      /* running CRC over TYPE + LEN + PAYLOAD */
} PacketParser;

/**
 * Initialize / reset the parser.
 */
void packet_parser_init(PacketParser *p);

/**
 * Feed one byte into the parser.
 * Returns true when a complete, CRC-valid packet is ready.
 * On true: p->type, p->payload, p->payload_len are valid.
 */
bool packet_parser_feed(PacketParser *p, uint8_t byte);

#endif /* PACKET_H */
