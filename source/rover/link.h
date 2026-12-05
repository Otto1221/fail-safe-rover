/* link.h - the rover's end of the serial link to the laptop.
 *
 * link_poll() drains the UART0 RX ring through the frame parser, checks SEQ,
 * and keeps the latest valid CMD. link_send() frames and queues an outgoing
 * message with the rover's own SEQ counter.
 */
#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int8_t  speed;   /* -100..100, + = forward */
    int8_t  steer;   /* -100..100, + = right */
    uint8_t flags;   /* CMD_FLAG_* in protocol.h */
} cmd_t;

void link_init(void);

/* Call every main-loop pass. now_ms = millis(). */
void link_poll(uint32_t now_ms);

/* Frame and queue a message. False if the TX ring is full (frame dropped). */
bool link_send(uint16_t id, const uint8_t *data, uint8_t len);

/* Latest valid CMD and the ms time it arrived. False if none has arrived yet. */
bool link_get_cmd(cmd_t *cmd, uint32_t *rx_ms);

/* True once if a CMD arrived more than HB_TIMEOUT_MS after the previous one
 * (a heartbeat deadline was missed); *deadline_ms = previous CMD + HB_TIMEOUT_MS. */
bool link_take_hb_gap(uint32_t *deadline_ms);

/* Counters for STATUS (saturate at 65535). */
uint16_t link_crc_errors(void);   /* frames dropped by the integrity checks: bad CRC, or impossible ID/LEN */
uint16_t link_seq_errors(void);   /* SEQ gaps in frames from the laptop */

#endif /* LINK_H */
