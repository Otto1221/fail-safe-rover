#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdint.h>

/* Milliseconds since timebase_init(). Incremented by SysTick_Handler().
 * Wraps after ~49 days; always compare with subtraction so wrap is harmless:
 *     if ((uint32_t)(millis() - start) >= period) { ... }                    */
extern volatile uint32_t ms_ticks;

/* Start SysTick at 1 kHz. Needs clock_init() first (SysTick counts core clock cycles). */
void timebase_init(void);

/* A 32-bit aligned read is a single instruction on the M0+, so no IRQ lock needed. */
static inline uint32_t millis(void)
{
    return ms_ticks;
}

#endif /* TIMEBASE_H */
