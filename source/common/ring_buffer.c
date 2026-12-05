/* ring_buffer.c - see ring_buffer.h. */
#include "ring_buffer.h"

bool rb_init(ring_buffer_t *rb, uint8_t *storage, uint16_t size)
{
    /* Power of two: exactly one bit set, so size & (size - 1) == 0. */
    if (size < 2u || size > 32768u || (size & (uint16_t)(size - 1u)) != 0u) {
        return false;
    }
    rb->buf = storage;
    rb->mask = (uint16_t)(size - 1u);
    rb->head = 0u;
    rb->tail = 0u;
    return true;
}

uint16_t rb_count(const ring_buffer_t *rb)
{
    return (uint16_t)(rb->head - rb->tail);   /* correct across the 65535 -> 0 wrap */
}

uint16_t rb_free(const ring_buffer_t *rb)
{
    return (uint16_t)((uint16_t)(rb->mask + 1u) - rb_count(rb));
}

bool rb_put(ring_buffer_t *rb, uint8_t byte)
{
    uint16_t head = rb->head;
    if ((uint16_t)(head - rb->tail) > rb->mask) {   /* count == size: full */
        return false;
    }
    rb->buf[head & rb->mask] = byte;
    rb->head = (uint16_t)(head + 1u);   /* publish only after the byte is stored */
    return true;
}

bool rb_get(ring_buffer_t *rb, uint8_t *byte)
{
    uint16_t tail = rb->tail;
    if (rb->head == tail) {             /* empty */
        return false;
    }
    *byte = rb->buf[tail & rb->mask];
    rb->tail = (uint16_t)(tail + 1u);   /* free the slot only after reading it */
    return true;
}
