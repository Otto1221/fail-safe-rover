/* ultrasonic.h - HC-SR04 style distance sensor (PLAN.md "Timing and peripherals").
 *
 * Trig = PTB3 (J4 pin 8, A3): GPIO output, 10 us high pulse every 50 ms.
 * Echo = PTB2 (J4 pin 6, A2), through the 1k/2k divider: TPM2_CH0 input capture
 *        on both edges, 1 MHz (1 count = 1 us), MOD 0xFFFF.
 * The sensor holds Echo high for the sound's round trip, so
 *   echo_us = falling-edge count - rising-edge count   (16-bit, wraps cleanly)
 *   distance_mm = echo_us * 1715 / 10000               (343 m/s, there and back)
 * No echo edge within 30 ms (nothing in range, or sensor not answering):
 * no reading (DISTANCE_NONE), F08 logged once until readings come back.
 */
#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdbool.h>
#include <stdint.h>

#define ULTRA_PERIOD_MS     50u     /* one ping every 50 ms = 20 Hz */
#define ULTRA_TIMEOUT_US 30000u     /* longer echo (or none) = no reading */
#define ULTRA_STALE_MS     200u     /* a reading older than this counts as none */

/* Needs clock_init() first (TPM2 counts the 8 MHz crystal clock OSCERCLK / 8). */
void ultrasonic_init(void);

/* Call every main-loop pass: collects the last echo, starts the next ping. */
void ultrasonic_task(uint32_t now_ms);

/* Latest distance, or DISTANCE_NONE (protocol.h) if there is no recent reading. */
uint16_t ultrasonic_distance_mm(void);

/* Debug counters (ULTRA_ECHO frame). Saturate at 65535. */
typedef struct {
    uint16_t last_echo_us;   /* width of the last echo pulse */
    uint16_t pings;          /* trigger pulses sent */
    uint16_t echoes;         /* complete echo pulses <= 30 ms */
    uint16_t timeouts;       /* pings with no usable echo */
} ultra_stats_t;
void ultrasonic_get_stats(ultra_stats_t *out);

/* echo pulse width (us) -> distance (mm). */
static inline uint16_t ultrasonic_us_to_mm(uint32_t echo_us)
{
    return (uint16_t)((echo_us * 1715u) / 10000u);
}

#endif /* ULTRASONIC_H */
