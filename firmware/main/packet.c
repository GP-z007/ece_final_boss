/**
 * packet.c — Binary packet protocol implementation.
 *
 * Implements CRC-8 (poly 0x07, init 0x00), packet_encode(), and a
 * byte-at-a-time PacketParser state machine that resyncs on bad CRC
 * by scanning forward for the next 0xAA start byte.
 */

#include "packet.h"
#include <string.h>

/* ── CRC-8 (polynomial 0x07, initial value 0x00) ────────── */
uint8_t crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/* ── Packet encoder ─────────────────────────────────────── */
size_t packet_encode(uint8_t type, const uint8_t *payload, uint32_t plen, uint8_t *out)
{
    size_t idx = 0;

    /* Start byte */
    out[idx++] = PACKET_START;

    /* Type */
    out[idx++] = type;

    /* Length (4 bytes, little-endian) */
    out[idx++] = (uint8_t)(plen & 0xFF);
    out[idx++] = (uint8_t)((plen >> 8) & 0xFF);
    out[idx++] = (uint8_t)((plen >> 16) & 0xFF);
    out[idx++] = (uint8_t)((plen >> 24) & 0xFF);

    /* Payload */
    if (payload && plen > 0) {
        memcpy(&out[idx], payload, plen);
        idx += plen;
    }

    /* CRC-8 over TYPE + LEN bytes + PAYLOAD */
    uint8_t crc = crc8(&out[1], 1 + 4 + plen);
    out[idx++] = crc;

    return idx;
}

/* ── Packet parser ──────────────────────────────────────── */
void packet_parser_init(PacketParser *p)
{
    memset(p, 0, sizeof(*p));
    p->state = PS_WAIT_START;
}

bool packet_parser_feed(PacketParser *p, uint8_t byte)
{
    switch (p->state) {

    case PS_WAIT_START:
        if (byte == PACKET_START) {
            p->state = PS_WAIT_TYPE;
            p->crc_accum = 0x00;
        }
        /* else: discard — scanning for sync */
        return false;

    case PS_WAIT_TYPE:
        p->type = byte;
        /* Start CRC accumulation: feed the type byte */
        p->crc_accum = crc8(&byte, 1);
        p->len_idx = 0;
        p->state = PS_WAIT_LEN;
        return false;

    case PS_WAIT_LEN:
        p->len_buf[p->len_idx++] = byte;
        if (p->len_idx < 4) {
            return false;
        }
        /* Decode little-endian length */
        p->payload_len = (uint32_t)p->len_buf[0]
                       | ((uint32_t)p->len_buf[1] << 8)
                       | ((uint32_t)p->len_buf[2] << 16)
                       | ((uint32_t)p->len_buf[3] << 24);

        /* Update CRC with the 4 length bytes */
        {
            uint8_t tmp[5];
            tmp[0] = p->type;
            memcpy(&tmp[1], p->len_buf, 4);
            p->crc_accum = crc8(tmp, 5);
        }

        if (p->payload_len == 0) {
            p->state = PS_WAIT_CRC;
        } else if (p->payload_len > MAX_RX_PAYLOAD) {
            /* Payload too large for our RX buffer — resync */
            p->state = PS_WAIT_START;
        } else {
            p->payload_idx = 0;
            p->state = PS_WAIT_PAYLOAD;
        }
        return false;

    case PS_WAIT_PAYLOAD:
        p->payload[p->payload_idx++] = byte;
        if (p->payload_idx < p->payload_len) {
            return false;
        }
        /* Recompute full CRC: TYPE + LEN + PAYLOAD */
        {
            uint8_t hdr[5];
            hdr[0] = p->type;
            memcpy(&hdr[1], p->len_buf, 4);
            /* Compute CRC over header */
            uint8_t c = crc8(hdr, 5);
            /* Continue CRC over payload — must do it as a single block */
            /* Recalculate from scratch for correctness: */
            uint8_t *full = NULL;
            size_t full_len = 1 + 4 + p->payload_len;
            uint8_t stack_buf[1 + 4 + MAX_RX_PAYLOAD];
            full = stack_buf;
            full[0] = p->type;
            memcpy(&full[1], p->len_buf, 4);
            memcpy(&full[5], p->payload, p->payload_len);
            p->crc_accum = crc8(full, full_len);
        }
        p->state = PS_WAIT_CRC;
        return false;

    case PS_WAIT_CRC:
        if (byte == p->crc_accum) {
            /* Valid packet! */
            p->state = PS_WAIT_START;
            return true;
        }
        /* Bad CRC — resync: check if this byte is a new start */
        p->state = PS_WAIT_START;
        if (byte == PACKET_START) {
            p->state = PS_WAIT_TYPE;
            p->crc_accum = 0x00;
        }
        return false;
    }

    /* Should never reach here */
    p->state = PS_WAIT_START;
    return false;
}
