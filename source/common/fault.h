/* fault.h - fault log: ring of the last 16 {code, ms} entries.
 *
 * Lives in the .noinit RAM section (not zeroed by the startup code) with a
 * magic word, so it survives a watchdog reset (PLAN.md "Fault log").
 * A power-on leaves random RAM: the magic word won't match and the log starts empty.
 * Fault codes: FAULT_F0x_* in protocol.h.
 */
#ifndef FAULT_H
#define FAULT_H

#include <stdbool.h>
#include <stdint.h>

#define FAULT_LOG_SIZE 16u

/* Call once at boot. Returns true if a log from before the last reset was kept. */
bool fault_init(void);

void fault_log(uint8_t code, uint32_t ms);

/* Empty the log. */
void fault_clear(void);

/* Up to max codes, newest first. Returns how many were written. */
uint8_t fault_recent(uint8_t *codes, uint8_t max);

#endif /* FAULT_H */
