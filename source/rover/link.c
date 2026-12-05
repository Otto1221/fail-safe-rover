/* link.c - see link.h. No hardware registers here: bytes come and go through uart0.c. */
#include "link.h"
#include "../common/config.h"
#include "../common/protocol.h"
#include "../common/uart0.h"
#include "../common/fault.h"
#include "servo.h"

#define MAX_BYTES_PER_POLL 64u   /* bound the work per pass so a byte flood can't starve other tasks */

static proto_parser_t parser;
static uint8_t  tx_seq;          /* our SEQ, +1 per frame queued */

static bool     seq_synced;      /* false until the first frame, and again after a silence */
static uint8_t  last_rx_seq;
static uint32_t last_rx_ms;
static uint32_t seq_errors;

static bool     have_cmd;
static cmd_t    latest_cmd;
static uint32_t latest_cmd_ms;
static bool     hb_gap;          /* a CMD arrived after the heartbeat deadline had passed */
static uint32_t hb_gap_deadline;

static int8_t clamp100(int8_t v)
{
    if (v > 100) return 100;
    if (v < -100) return -100;
    return v;
}

static uint16_t sat16(uint32_t v)
{
    return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v;
}

void link_init(void)
{
    proto_parser_init(&parser);
    tx_seq = 0u;
    seq_synced = false;
    seq_errors = 0u;
    have_cmd = false;
    hb_gap = false;
}

bool link_send(uint16_t id, const uint8_t *data, uint8_t len)
{
    frame_t f;
    uint8_t buf[PROTO_MAX_FRAME];

    if (len > PROTO_MAX_DATA) {
        return false;
    }
    f.id = id;
    f.len = len;
    f.seq = tx_seq;
    for (uint8_t i = 0; i < len; i++) {
        f.data[i] = data[i];
    }
    uint8_t n = proto_encode(&f, buf);
    if (n == 0u || !uart0_write(buf, n)) {
        return false;
    }
    tx_seq++;   /* wraps 255 -> 0 */
    return true;
}

/* SEQ must be last+1. After HB_TIMEOUT_MS of silence (cable pulled, laptop
 * program restarted) the next frame starts a fresh sequence without counting
 * an error. */
static void check_seq(uint8_t seq, uint32_t now)
{
    if (seq_synced && (uint32_t)(now - last_rx_ms) < HB_TIMEOUT_MS
        && seq != (uint8_t)(last_rx_seq + 1u)) {
        seq_errors++;
    }
    seq_synced = true;
    last_rx_seq = seq;
    last_rx_ms = now;
}

static void send_cmd_echo(const cmd_t *c, uint8_t rx_seq, uint32_t now)
{
    uint8_t d[8];
    d[0] = (uint8_t)c->speed;
    d[1] = (uint8_t)c->steer;
    d[2] = c->flags;
    d[3] = rx_seq;
    d[4] = (uint8_t)(now >> 24);
    d[5] = (uint8_t)(now >> 16);
    d[6] = (uint8_t)(now >> 8);
    d[7] = (uint8_t)now;
    (void)link_send(ID_CMD_ECHO, d, sizeof d);
}

static void handle_frame(const frame_t *f, uint32_t now)
{
    check_seq(f->seq, now);

    switch (f->id) {
    case ID_CMD:
        if (f->len < 3u) {
            break;                       /* malformed CMD: not a heartbeat, ignore */
        }
        /* Late heartbeat: the safety task checks every 5 ms, so a gap of
         * 100..104 ms could fall between two checks. Catch it here, on arrival. */
        if (have_cmd && (uint32_t)(now - latest_cmd_ms) >= HB_TIMEOUT_MS) {
            hb_gap = true;
            hb_gap_deadline = latest_cmd_ms + HB_TIMEOUT_MS;
        }
        latest_cmd.speed = clamp100((int8_t)f->data[0]);
        latest_cmd.steer = clamp100((int8_t)f->data[1]);
        latest_cmd.flags = f->data[2];
        latest_cmd_ms = now;
        have_cmd = true;
        send_cmd_echo(&latest_cmd, f->seq, now);   /* step 1 debug: prove the decode on the board */
        break;

    case ID_SET_NEUTRAL:                 /* calibration: uint8 side, uint16 pulse_us */
        if (f->len >= 3u) {
            (void)servo_set_neutral_us(f->data[0], get_u16_be(&f->data[1]));
        }
        break;

    case ID_FAULT_REQ: {                 /* reply with up to 4 logged fault codes, newest first */
        uint8_t codes[4];
        uint8_t n = fault_recent(codes, sizeof codes);
        (void)link_send(ID_FAULT_RESP, codes, n);
        break;
    }

    case ID_INJ_HANG:                    /* test only: hang this task so the watchdog must act */
        while (1) {
            /* Interrupts stay on, so SysTick and UART keep running, but the main
             * loop never comes back: no task checks in, the COP isn't serviced,
             * and it resets the chip ~256 ms later. Until then TPM1 keeps sending
             * the last pulses (the wheels keep their last speed). */
        }

    default:
        break;
    }
}

void link_poll(uint32_t now_ms)
{
    uint8_t byte;
    frame_t f;

    for (uint32_t n = 0; n < MAX_BYTES_PER_POLL && uart0_read_byte(&byte); n++) {
        if (proto_parse_byte(&parser, byte, &f)) {
            handle_frame(&f, now_ms);
        }
    }
}

bool link_get_cmd(cmd_t *cmd, uint32_t *rx_ms)
{
    if (!have_cmd) {
        return false;
    }
    *cmd = latest_cmd;
    *rx_ms = latest_cmd_ms;
    return true;
}

bool link_take_hb_gap(uint32_t *deadline_ms)
{
    if (!hb_gap) {
        return false;
    }
    hb_gap = false;
    *deadline_ms = hb_gap_deadline;
    return true;
}

uint16_t link_crc_errors(void)
{
    return sat16(parser.crc_errors + parser.len_errors);
}

uint16_t link_seq_errors(void)
{
    return sat16(seq_errors);
}
