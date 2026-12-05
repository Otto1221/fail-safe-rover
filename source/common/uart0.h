#ifndef UART0_H
#define UART0_H

#include <stdbool.h>
#include <stdint.h>

/* UART0 = OpenSDA USB serial to the laptop (PTA1 RX, PTA2 TX), 8N1.
 * Interrupt-driven: the UART0 ISR moves received bytes into an RX ring buffer
 * and feeds the transmitter from a TX ring buffer. The main loop only touches
 * the rings, inside short __disable_irq() sections.
 * Needs clock_init() first (UART0 runs on MCGPLLCLK/2 = 48 MHz). */
void uart0_init(uint32_t baud);

/* Next received byte. Returns false if nothing is waiting. */
bool uart0_read_byte(uint8_t *byte);

/* Queue len bytes for transmit. All or nothing: if the TX ring doesn't have
 * room for the whole buffer, nothing is queued, tx_dropped counts it, and
 * this returns false (a half-sent frame would only become a CRC error). */
bool uart0_write(const uint8_t *data, uint16_t len);

typedef struct {
    uint32_t rx_overflow;   /* bytes lost because the RX ring was full */
    uint32_t hw_errors;     /* UART0_S1 OR / NF / FE / PF events */
    uint32_t tx_dropped;    /* uart0_write() calls refused for lack of room */
} uart0_stats_t;

void uart0_get_stats(uart0_stats_t *out);

#endif /* UART0_H */
