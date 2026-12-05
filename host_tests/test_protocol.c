/* test_protocol.c - host tests (laptop, no hardware) for crc16.c and protocol.c.
 * Build and run: make -C host_tests */
#include <stdio.h>
#include <string.h>
#include "crc16.h"
#include "protocol.h"

static int failures;
#define CHECK(cond) do { if (!(cond)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

/* Known frame, also checked by tools/protocol.py --selftest:
 * CMD id 0x100, seq 7, speed 50, steer -10, flags ARM. */
static const uint8_t KNOWN_CMD[] = {0xAA, 0x01, 0x00, 0x03, 0x07, 0x32, 0xF6, 0x01, 0xF4, 0xD3};

/* Feed bytes; return how many frames came out, last one in *out. */
static int feed(proto_parser_t *p, const uint8_t *bytes, size_t n, frame_t *out)
{
    int frames = 0;
    frame_t f;
    for (size_t i = 0; i < n; i++) {
        if (proto_parse_byte(p, bytes[i], &f)) {
            frames++;
            *out = f;
        }
    }
    return frames;
}

static void test_crc_vectors(void)
{
    const uint8_t check[] = "123456789";
    CHECK(crc16_ccitt_false(check, 9) == 0x29B1u);        /* standard check value */
    CHECK(crc16_ccitt_false(check, 0) == 0xFFFFu);        /* empty = init value */
    uint16_t crc = CRC16_INIT;
    for (int i = 0; i < 9; i++) crc = crc16_update(crc, check[i]);
    CHECK(crc == 0x29B1u);                                /* byte-wise == buffer */
}

static void test_encode_known(void)
{
    frame_t f = {.id = ID_CMD, .len = 3, .seq = 7, .data = {0x32, 0xF6, 0x01}};
    uint8_t buf[PROTO_MAX_FRAME];
    uint8_t n = proto_encode(&f, buf);
    CHECK(n == sizeof KNOWN_CMD);
    CHECK(memcmp(buf, KNOWN_CMD, sizeof KNOWN_CMD) == 0);

    frame_t bad = {.id = 0x800, .len = 0};
    CHECK(proto_encode(&bad, buf) == 0);                  /* ID wider than 11 bits */
    bad.id = 1; bad.len = 9;
    CHECK(proto_encode(&bad, buf) == 0);                  /* LEN > 8 */
}

static void test_decode_known(void)
{
    proto_parser_t p;
    frame_t f;
    proto_parser_init(&p);
    CHECK(feed(&p, KNOWN_CMD, sizeof KNOWN_CMD, &f) == 1);
    CHECK(f.id == ID_CMD && f.len == 3 && f.seq == 7);
    CHECK((int8_t)f.data[0] == 50 && (int8_t)f.data[1] == -10 && f.data[2] == CMD_FLAG_ARM);
    CHECK(p.crc_errors == 0 && p.len_errors == 0);
}

static void test_round_trip_all_lengths(void)
{
    proto_parser_t p;
    proto_parser_init(&p);
    const uint16_t ids[] = {0x000, 0x100, 0x2AA, 0x7FF};
    for (unsigned k = 0; k < sizeof ids / sizeof ids[0]; k++) {
        for (uint8_t len = 0; len <= PROTO_MAX_DATA; len++) {
            frame_t in = {.id = ids[k], .len = len, .seq = (uint8_t)(k * 10 + len)};
            for (uint8_t i = 0; i < len; i++) in.data[i] = (uint8_t)(0xA5 ^ (i * 37) ^ 0xAA);
            uint8_t buf[PROTO_MAX_FRAME];
            uint8_t n = proto_encode(&in, buf);
            frame_t out;
            CHECK(n == PROTO_OVERHEAD + len);
            CHECK(feed(&p, buf, n, &out) == 1);
            CHECK(out.id == in.id && out.len == in.len && out.seq == in.seq);
            CHECK(memcmp(out.data, in.data, len) == 0);
        }
    }
    CHECK(p.crc_errors == 0 && p.len_errors == 0);
}

static void test_resync_after_garbage(void)
{
    proto_parser_t p;
    frame_t f;
    proto_parser_init(&p);
    /* Garbage with fake starts: 0xAA then impossible ID_hi; 0xAA 0x01 0x00 then LEN 0xAA. */
    const uint8_t garbage[] = {0x00, 0x13, 0xAA, 0xFF, 0x55, 0xAA, 0x01, 0x00, 0xAA, 0x37};
    CHECK(feed(&p, garbage, sizeof garbage, &f) == 0);
    CHECK(feed(&p, KNOWN_CMD, sizeof KNOWN_CMD, &f) == 1);
    CHECK(f.id == ID_CMD && f.seq == 7);
    CHECK(p.len_errors >= 2);
}

static void test_bad_crc_dropped_and_counted(void)
{
    proto_parser_t p;
    frame_t f;
    proto_parser_init(&p);
    uint8_t bad[sizeof KNOWN_CMD];
    for (int i = 0; i < 10; i++) {                         /* PLAN.md test 3: 10 corrupted frames */
        memcpy(bad, KNOWN_CMD, sizeof bad);
        bad[sizeof bad - 1] ^= 0x01;                       /* flip one CRC bit */
        CHECK(feed(&p, bad, sizeof bad, &f) == 0);
    }
    CHECK(p.crc_errors == 10);
    memcpy(bad, KNOWN_CMD, sizeof bad);
    bad[5] ^= 0x80;                                        /* corrupt a data byte instead */
    CHECK(feed(&p, bad, sizeof bad, &f) == 0);
    CHECK(p.crc_errors == 11);
    CHECK(feed(&p, KNOWN_CMD, sizeof KNOWN_CMD, &f) == 1); /* next good frame still decodes */
}

static void test_bad_len_then_good_frame(void)
{
    proto_parser_t p;
    frame_t f;
    proto_parser_init(&p);
    const uint8_t bad_len[] = {0xAA, 0x01, 0x00, 0x09};    /* LEN 9 > 8 */
    CHECK(feed(&p, bad_len, sizeof bad_len, &f) == 0);
    CHECK(p.len_errors == 1);
    CHECK(feed(&p, KNOWN_CMD, sizeof KNOWN_CMD, &f) == 1);
}

static void test_sof_inside_bad_header_is_reused(void)
{
    proto_parser_t p;
    frame_t f;
    proto_parser_init(&p);
    /* 0xAA, then 0xAA where ID_hi belongs: the second 0xAA starts the real frame. */
    uint8_t stream[1 + sizeof KNOWN_CMD];
    stream[0] = 0xAA;
    memcpy(&stream[1], KNOWN_CMD, sizeof KNOWN_CMD);
    CHECK(feed(&p, stream, sizeof stream, &f) == 1);
    CHECK(f.id == ID_CMD && f.seq == 7);
}

static void test_back_to_back(void)
{
    proto_parser_t p;
    frame_t f;
    proto_parser_init(&p);
    uint8_t stream[3 * sizeof KNOWN_CMD];
    for (int i = 0; i < 3; i++) memcpy(&stream[i * sizeof KNOWN_CMD], KNOWN_CMD, sizeof KNOWN_CMD);
    CHECK(feed(&p, stream, sizeof stream, &f) == 3);
    CHECK(p.frames_ok == 3);
}

int main(void)
{
    test_crc_vectors();
    test_encode_known();
    test_decode_known();
    test_round_trip_all_lengths();
    test_resync_after_garbage();
    test_bad_crc_dropped_and_counted();
    test_bad_len_then_good_frame();
    test_sof_inside_bad_header_is_reused();
    test_back_to_back();
    printf("test_protocol: %s (%d failure%s)\n", failures ? "FAIL" : "PASS", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
