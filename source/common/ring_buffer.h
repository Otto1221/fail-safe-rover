/* ring_buffer.h - byte FIFO (circular buffer) for one producer and one consumer.
 *
 * Used between an ISR and the main loop (UART0 RX and TX). Head and tail are
 * free-running 16-bit counters; the array index is counter & mask, so the size
 * must be a power of two. count = head - tail works across the 16-bit wrap.
 *
 * Pure C, no hardware access: the host tests compile it on the laptop.
 * Concurrency rule (PLAN.md): the task side wraps its calls in
 * __disable_irq()/__enable_irq(); the ISR side calls these directly.
 */
#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t *buf;
    uint16_t mask;              /* size - 1 */
    volatile uint16_t head;     /* total bytes ever put (written only by the producer) */
    volatile uint16_t tail;     /* total bytes ever taken (written only by the consumer) */
} ring_buffer_t;

/* size must be a power of two, 2..32768. Returns false (and does nothing) otherwise. */
bool rb_init(ring_buffer_t *rb, uint8_t *storage, uint16_t size);

bool rb_put(ring_buffer_t *rb, uint8_t byte);       /* false if full (byte not stored) */
bool rb_get(ring_buffer_t *rb, uint8_t *byte);      /* false if empty */
uint16_t rb_count(const ring_buffer_t *rb);         /* bytes waiting */
uint16_t rb_free(const ring_buffer_t *rb);          /* room left */

#endif /* RING_BUFFER_H */
