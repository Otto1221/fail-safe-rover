/* watchdog.c - see watchdog.h.
 * Register descriptions: KL46 RM chapters "System Integration Module (SIM)"
 * (SIM_COPC, SIM_SRVCOP) and "Reset Control Module (RCM)" (RCM_SRS0).
 */
#include "watchdog.h"
#include "MKL46Z4.h"

static volatile uint32_t alive_mask;

bool watchdog_was_reset_cause(void)
{
    /* RCM_SRS0 WDOG bit (RCM chapter): 1 = the most recent reset was caused
     * by the COP watchdog timing out. Holds until the next reset. */
    return (RCM->SRS0 & RCM_SRS0_WDOG_MASK) != 0u;
}

void watchdog_init(void)
{
    alive_mask = 0u;
    /* SIM_COPC (SIM chapter), write-once after reset:
     *   COPT=2    timeout after 2^8 cycles of the COP clock
     *   COPCLKS=0 COP clock = 1 kHz LPO, so 2^8 cycles = 256 ms
     *   COPW=0    normal (not windowed) mode: servicing early is fine */
    SIM->COPC = SIM_COPC_COPT(2) | SIM_COPC_COPCLKS(0) | SIM_COPC_COPW(0);
}

void watchdog_alive(uint32_t task_bit)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();                  /* read-modify-write: tasks may preempt each other later */
    alive_mask |= task_bit;
    __set_PRIMASK(primask);
}

void watchdog_supervise(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if ((alive_mask & WD_ALL_TASKS) == WD_ALL_TASKS) {
        /* SIM_SRVCOP (SIM chapter): writing 0x55 then 0xAA restarts the COP
         * timeout. Interrupts are off so nothing can come between the two writes. */
        SIM->SRVCOP = 0x55u;
        SIM->SRVCOP = 0xAAu;
        alive_mask = 0u;
    }
    __set_PRIMASK(primask);
}
