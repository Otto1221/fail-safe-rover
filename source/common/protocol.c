/* protocol.c - frame encoder and receive parser. See protocol.h. */
#include "protocol.h"
#include "crc16.h"

enum {
    PS_HUNT = 0,   /* waiting for 0xAA */
    PS_ID_HI,
    PS_ID_LO,
    PS_LEN,
    PS_SEQ,
    PS_DATA,
    PS_CRC_HI,
    PS_CRC_LO
};

uint8_t proto_encode(const frame_t *f, uint8_t *out)
{
    if (f->id > PROTO_ID_MAX || f->len > PROTO_MAX_DATA) {
        return 0u;
    }
    out[0] = PROTO_SOF;
    out[1] = (uint8_t)(f->id >> 8);
    out[2] = (uint8_t)(f->id & 0xFFu);
    out[3] = f->len;
    out[4] = f->seq;
    for (uint8_t i = 0; i < f->len; i++) {
        out[5u + i] = f->data[i];
    }
    /* CRC covers ID_hi, ID_lo, LEN, SEQ and DATA: bytes 1 .. 4+len. */
    uint16_t crc = crc16_ccitt_false(&out[1], (uint16_t)(4u + f->len));
    out[5u + f->len] = (uint8_t)(crc >> 8);
    out[6u + f->len] = (uint8_t)(crc & 0xFFu);
    return (uint8_t)(PROTO_OVERHEAD + f->len);
}

void proto_parser_init(proto_parser_t *p)
{
    p->state = PS_HUNT;
    p->idx = 0u;
    p->crc_hi = 0u;
    p->crc = CRC16_INIT;
    p->frames_ok = 0u;
    p->crc_errors = 0u;
    p->len_errors = 0u;
}

/* The header after a 0xAA was impossible (ID_hi > 7 or LEN > 8): that 0xAA
 * was not a real start of frame. Count it and hunt again. The bad byte may
 * itself be the next real 0xAA, so don't throw it away. */
static void bad_header(proto_parser_t *p, uint8_t byte)
{
    p->len_errors++;
    p->state = (byte == PROTO_SOF) ? PS_ID_HI : PS_HUNT;
}

bool proto_parse_byte(proto_parser_t *p, uint8_t byte, frame_t *out)
{
    switch (p->state) {
    case PS_HUNT:
        if (byte == PROTO_SOF) {
            p->state = PS_ID_HI;
        }
        return false;

    case PS_ID_HI:
        if (byte > (PROTO_ID_MAX >> 8)) {       /* only 3 ID bits live in ID_hi */
            bad_header(p, byte);
            return false;
        }
        p->f.id = (uint16_t)((uint16_t)byte << 8);
        p->crc = crc16_update(CRC16_INIT, byte);
        p->state = PS_ID_LO;
        return false;

    case PS_ID_LO:
        p->f.id |= byte;
        p->crc = crc16_update(p->crc, byte);
        p->state = PS_LEN;
        return false;

    case PS_LEN:
        if (byte > PROTO_MAX_DATA) {
            bad_header(p, byte);
            return false;
        }
        p->f.len = byte;
        p->crc = crc16_update(p->crc, byte);
        p->state = PS_SEQ;
        return false;

    case PS_SEQ:
        p->f.seq = byte;
        p->crc = crc16_update(p->crc, byte);
        p->idx = 0u;
        p->state = (p->f.len == 0u) ? PS_CRC_HI : PS_DATA;
        return false;

    case PS_DATA:
        p->f.data[p->idx++] = byte;
        p->crc = crc16_update(p->crc, byte);
        if (p->idx >= p->f.len) {
            p->state = PS_CRC_HI;
        }
        return false;

    case PS_CRC_HI:
        p->crc_hi = byte;
        p->state = PS_CRC_LO;
        return false;

    case PS_CRC_LO:
        p->state = PS_HUNT;
        if ((uint16_t)(((uint16_t)p->crc_hi << 8) | byte) != p->crc) {
            p->crc_errors++;                    /* drop the frame, never act on it */
            return false;
        }
        p->frames_ok++;
        *out = p->f;
        return true;

    default:
        p->state = PS_HUNT;
        return false;
    }
}
