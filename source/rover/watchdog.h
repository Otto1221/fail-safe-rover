/* watchdog.h - COP watchdog and task supervisor (PLAN.md "Watchdog (COP)").
 *
 * The COP resets the chip if it isn't serviced for ~256 ms. Each task calls
 * watchdog_alive(its bit) every time it runs. The safety task calls
 * watchdog_supervise(): it services the COP only when every task has checked
 * in since the last service, then clears the mask. So one stuck task (even if
 * the others keep running) stops the servicing and the COP resets the board.
 *
 * After that reset, watchdog_was_reset_cause() is true: the safety state
 * machine boots into LATCHED_FAULT with F05.
 */
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#define WD_TASK_LINK      (1u << 0)
#define WD_TASK_SENSOR    (1u << 1)
#define WD_TASK_SAFETY    (1u << 2)
#define WD_TASK_CONTROL   (1u << 3)
#define WD_TASK_TELEMETRY (1u << 4)
#define WD_ALL_TASKS      (WD_TASK_LINK | WD_TASK_SENSOR | WD_TASK_SAFETY | WD_TASK_CONTROL | WD_TASK_TELEMETRY)

/* True if the last reset came from the COP watchdog. */
bool watchdog_was_reset_cause(void);

/* Start the COP with a ~256 ms timeout. Must be the only SIM_COPC write
 * since reset (SystemInit's write is turned off with DISABLE_WDOG=0). */
void watchdog_init(void);

/* A task checks in (safe to call from any task). */
void watchdog_alive(uint32_t task_bit);

/* Safety task: service the COP if all tasks checked in, then clear the mask. */
void watchdog_supervise(void);

#endif /* WATCHDOG_H */
