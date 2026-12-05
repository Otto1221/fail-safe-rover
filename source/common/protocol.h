/* protocol.h - binary link frames (PLAN.md "Link protocol").
 *
 *   0xAA | ID_hi | ID_lo | LEN (0..8) | SEQ | DATA[LEN] | CRC16_hi | CRC16_lo
 *
 * 11-bit ID (CAN-style), CRC-16/CCITT-FALSE over ID_hi..DATA. Multi-byte
 * payload fields are big-endian (high byte first), like the ID and CRC.
 * Pure C, no hardware access: the host tests compile it on the laptop.
 * tools/protocol.py implements the same format for the laptop side.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define PROTO_SOF        0xAAu
#define PROTO_MAX_DATA   8u
#define PROTO_OVERHEAD   7u                                  /* SOF ID_hi ID_lo LEN SEQ CRC_hi CRC_lo */
#define PROTO_MAX_FRAME  (PROTO_OVERHEAD + PROTO_MAX_DATA)   /* 15 bytes */
#define PROTO_ID_MAX     0x7FFu                              /* 11 bits */

/* Frame IDs. */
#define ID_CMD          0x100u  /* laptop -> rover, 50 Hz: int8 speed, int8 steer, uint8 flags */
#define ID_STATUS       0x200u  /* rover -> laptop, 10 Hz: state, fault, dist_mm, crc_err, seq_err */
#define ID_LATENCY      0x210u  /* rover -> laptop, on each SAFE_STOP */
#define ID_FAULT_REQ    0x300u  /* laptop -> rover */
#define ID_FAULT_RESP   0x301u  /* rover -> laptop: up to 4 fault codes, newest first */
#define ID_INJ_HANG     0x700u  /* laptop -> rover, test only (needs the watchdog, step 5) */
#define ID_SET_NEUTRAL  0x701u  /* laptop -> rover: uint8 side, uint16 pulse_us */
#define ID_CMD_ECHO     0x7F0u  /* rover -> laptop, debug: the CMD as the rover decoded it
                                   (speed, steer, flags, rx seq, uint32 rover ms) */
#define ID_SERVO_ECHO   0x7F1u  /* rover -> laptop, debug, 10 Hz: uint16 pulse L, pulse R,
                                   neutral L, neutral R (us) */
#define ID_ULTRA_ECHO   0x7F2u  /* rover -> laptop, debug, 10 Hz: uint16 last echo us,
                                   pings, echoes, timeouts */

/* CMD flags byte. */
#define CMD_FLAG_ARM          0x01u
#define CMD_FLAG_ESTOP        0x02u
#define CMD_FLAG_CLEAR_FAULT  0x04u

/* STATUS state byte (PLAN.md "Rover safety state machine"). */
#define STATE_BOOT            0u
#define STATE_DISARMED        1u
#define STATE_DRIVING         2u
#define STATE_OBSTACLE_TURN   3u   /* obstacle < 10 cm: timed spin in place (~180 deg) */
#define STATE_SAFE_STOP       4u
#define STATE_LATCHED_FAULT   5u

/* Fault codes (STATUS active_fault byte, FAULT_RESP). 0 = no fault. */
#define FAULT_NONE                0u
#define FAULT_F01_HB_TIMEOUT      1u
#define FAULT_F02_CRC_ERRORS      2u
#define FAULT_F03_SEQ_GAP         3u
#define FAULT_F04_OBSTACLE        4u
#define FAULT_F05_WATCHDOG_RESET  5u
#define FAULT_F06_UART_HW_ERROR   6u
#define FAULT_F08_ULTRASONIC_TIMEOUT 8u
#define FAULT_F09_ESTOP           9u

#define DISTANCE_NONE  0xFFFFu   /* STATUS distance_mm when there is no reading */

typedef struct {
    uint16_t id;
    uint8_t  len;
    uint8_t  seq;
    uint8_t  data[PROTO_MAX_DATA];
} frame_t;

/* Writes the whole frame into out[] (room for PROTO_MAX_FRAME bytes).
 * Returns the number of bytes written, or 0 if id > 0x7FF or len > 8. */
uint8_t proto_encode(const frame_t *f, uint8_t *out);

/* Byte-at-a-time receive state machine. */
typedef struct {
    uint8_t  state;
    uint8_t  idx;          /* next data byte to fill */
    uint8_t  crc_hi;       /* received CRC high byte */
    uint16_t crc;          /* CRC computed so far */
    frame_t  f;            /* frame being assembled */
    uint32_t frames_ok;
    uint32_t crc_errors;   /* complete frame, CRC mismatch: dropped */
    uint32_t len_errors;   /* ID_hi > 7 or LEN > 8 after a 0xAA: dropped */
} proto_parser_t;

void proto_parser_init(proto_parser_t *p);

/* Feed one received byte. Returns true when it completes a frame whose CRC
 * checks out; the frame is copied to *out. Bad frames are counted and dropped,
 * and the parser hunts for the next 0xAA. */
bool proto_parse_byte(proto_parser_t *p, uint8_t byte, frame_t *out);

/* Big-endian payload helpers. */
static inline void put_u16_be(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline uint16_t get_u16_be(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }

#endif /* PROTOCOL_H */
