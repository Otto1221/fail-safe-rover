/* safety.h - the rover's safety state machine (PLAN.md "Rover safety state machine").
 *
 * Every decision about whether the wheels may move is made here, on the board.
 * The laptop only sends what the operator wants (speed, steer, ARM/ESTOP/CLEAR).
 *
 * Step 3 states and transitions:
 *   BOOT          -> DISARMED       right after init (servos already at neutral)
 *   DISARMED      -> DRIVING        fresh CMD with ARM, |speed| and |steer| <= ARM_MAX_START,
 *                                   and ARM was seen OFF since entering DISARMED ("must re-arm")
 *   DRIVING       -> DISARMED       ARM released
 *   any moving/idle state -> SAFE_STOP   heartbeat lost (no CMD for HB_TIMEOUT_MS): F01,
 *                                   or > CRC_BURST_MAX bad frames in 1 s: F02.
 *                                   Servos to neutral at once, LATENCY frame sent.
 *   SAFE_STOP     -> DISARMED       after SAFE_STOP_RECOVER_MS of healthy link
 *   any           -> LATCHED_FAULT  CMD with ESTOP: F09
 *   LATCHED_FAULT -> DISARMED       CMD with CLEAR_FAULT and without ESTOP (or the reset button)
 * Logged only (no state change): F03 sequence gaps, F06 UART hardware errors.
 * Later steps: OBSTACLE_HOLD (step 4), watchdog-reset boot -> LATCHED_FAULT F05 (step 5).
 *
 * LATENCY frame (ID_LATENCY), 4 bytes, big-endian:
 *   uint16 stop_latency_ms  fault condition (heartbeat deadline = last CMD + 100 ms,
 *                           or the moment the CRC burst was seen) -> first neutral
 *                           pulse on the servo pins
 *   uint16 since_cmd_ms     last valid CMD -> first neutral pulse (0xFFFF if none)
 */
#ifndef SAFETY_H
#define SAFETY_H

#include <stdbool.h>
#include <stdint.h>

void safety_init(uint32_t now_ms);

/* Run every SAFETY_PERIOD_MS. */
void safety_step(uint32_t now_ms);

/* True only in DRIVING: drive the wheels with *speed / *steer.
 * False: the wheels must be at neutral. */
bool safety_output(int8_t *speed, int8_t *steer);

uint8_t safety_state(void);          /* STATE_* in protocol.h */
uint8_t safety_active_fault(void);   /* fault that caused SAFE_STOP / LATCHED_FAULT, else FAULT_NONE */

#endif /* SAFETY_H */
