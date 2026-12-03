#ifndef UART0_H
#define UART0_H

#include <stdint.h>

/* UART0 = OpenSDA USB serial to the laptop (PTA1 RX, PTA2 TX), 8N1.
 * Polled for now; RX moves to an interrupt + ring buffer in the next step.
 * Needs clock_init() first (UART0 runs on MCGPLLCLK/2 = 48 MHz). */
void uart0_init(uint32_t baud);

void uart0_putc(char c);              /* waits until the transmit buffer has room */
void uart0_puts(const char *s);
void uart0_put_u32(uint32_t value);   /* decimal, no leading zeros */

int  uart0_getc(void);                /* next received byte, or -1 if none */

#endif /* UART0_H */
