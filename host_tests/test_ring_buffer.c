/* test_ring_buffer.c - host tests (laptop, no hardware) for ring_buffer.c.
 * Build and run: make -C host_tests */
#include <stdio.h>
#include "ring_buffer.h"

static int failures;
#define CHECK(cond) do { if (!(cond)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

static void test_init_rejects_bad_sizes(void)
{
    uint8_t s[64];
    ring_buffer_t rb;
    CHECK(!rb_init(&rb, s, 0));
    CHECK(!rb_init(&rb, s, 1));
    CHECK(!rb_init(&rb, s, 48));          /* not a power of two */
    CHECK(rb_init(&rb, s, 64));
}

static void test_empty(void)
{
    uint8_t s[8], b = 0x5A;
    ring_buffer_t rb;
    rb_init(&rb, s, 8);
    CHECK(rb_count(&rb) == 0 && rb_free(&rb) == 8);
    CHECK(!rb_get(&rb, &b));
    CHECK(b == 0x5A);                     /* untouched on failure */
}

static void test_fifo_order_and_full(void)
{
    uint8_t s[8], b;
    ring_buffer_t rb;
    rb_init(&rb, s, 8);
    for (uint8_t i = 0; i < 8; i++) CHECK(rb_put(&rb, (uint8_t)(i + 1)));
    CHECK(rb_count(&rb) == 8 && rb_free(&rb) == 0);
    CHECK(!rb_put(&rb, 99));              /* full: refused, nothing overwritten */
    for (uint8_t i = 0; i < 8; i++) {
        CHECK(rb_get(&rb, &b));
        CHECK(b == i + 1);
    }
    CHECK(!rb_get(&rb, &b));
}

static void test_wrap_across_counter_overflow(void)
{
    uint8_t s[16], b;
    ring_buffer_t rb;
    rb_init(&rb, s, 16);
    rb.head = rb.tail = 65530u;           /* 16-bit counters about to wrap */
    uint8_t next_in = 0, next_out = 0;
    for (int round = 0; round < 40; round++) {   /* interleave so the buffer index wraps too */
        for (int i = 0; i < 5; i++) CHECK(rb_put(&rb, next_in++));
        CHECK(rb_count(&rb) == 5);
        for (int i = 0; i < 5; i++) {
            CHECK(rb_get(&rb, &b));
            CHECK(b == next_out);
            next_out++;
        }
    }
    CHECK(rb_count(&rb) == 0);
    rb.head = rb.tail = 65535u;           /* fill exactly across the wrap */
    for (int i = 0; i < 16; i++) CHECK(rb_put(&rb, (uint8_t)i));
    CHECK(!rb_put(&rb, 0xEE) && rb_count(&rb) == 16);
    for (int i = 0; i < 16; i++) { CHECK(rb_get(&rb, &b)); CHECK(b == i); }
}

int main(void)
{
    test_init_rejects_bad_sizes();
    test_empty();
    test_fifo_order_and_full();
    test_wrap_across_counter_overflow();
    printf("test_ring_buffer: %s (%d failure%s)\n", failures ? "FAIL" : "PASS", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
