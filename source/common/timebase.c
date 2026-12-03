/* timebase.c - 1 kHz ms_ticks on the Cortex-M0+ SysTick timer.
 *
 * Why SysTick and not the PIT: the PIT belongs to the lab scheduler. Its handler
 * (PIT_IRQHandler in common/sched/3140.s) treats every PIT interrupt as a
 * channel-0 context switch, so a second PIT channel can't be used. 3140.s does
 * not touch SysTick (checked), so SysTick is ours.
 *
 * SysTick is part of the ARM core, not an NXP peripheral, so it is NOT in the
 * KL46 reference manual. Register descriptions: ARM "Cortex-M0+ Devices Generic
 * User Guide", chapter 4 (Cortex-M0+ Peripherals), "System timer, SysTick".
 * CMSIS names: SysTick->CTRL = SYST_CSR, ->LOAD = SYST_RVR, ->VAL = SYST_CVR.
 */
#include "timebase.h"
#include "config.h"
#include "MKL46Z4.h"

volatile uint32_t ms_ticks = 0;

void timebase_init(void)
{
    /* SYST_CSR: ENABLE=0 stops the counter while we set it up. */
    SysTick->CTRL = 0u;

    /* SYST_RVR: reload value. The 24-bit counter counts down LOAD..0, so the
     * period is LOAD+1 clocks: 48 MHz / 1000 - 1 = 47999 -> exactly 1 ms. */
    SysTick->LOAD = CORE_CLOCK_HZ / TIMEBASE_HZ - 1u;

    /* SYST_CVR: any write clears the current count to 0 (and the COUNTFLAG bit). */
    SysTick->VAL = 0u;

    /* SYST_CSR: CLKSOURCE=1 count the processor (core) clock, TICKINT=1 take the
     * SysTick exception each time the count reaches 0, ENABLE=1 start counting.
     * SysTick is a system exception, so there is no NVIC enable; its priority
     * stays at the reset value (0). */
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

/* Replaces the weak default in startup/startup_mkl46z4.c (vector table entry "SysTick_Handler"). */
void SysTick_Handler(void)
{
    ms_ticks++;
}
