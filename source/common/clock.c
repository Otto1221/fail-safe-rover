/* clock.c - crystal + PLL clock setup, register level.
 *
 * Same FEI -> FBE -> PBE -> PEE sequence as the course's set15MHz() in led.c
 * (which proves the 8 MHz crystal works on our boards), with two changes:
 *   1. PLL set to 96 MHz and dividers to /2 /2 -> 48 MHz core, 24 MHz bus.
 *   2. SIM_CLKDIV1 is written BEFORE switching to the PLL, so the core never
 *      runs above its 48 MHz limit during the switch.
 *
 * Register descriptions: KL46 Sub-Family Reference Manual, chapters
 * "Multipurpose Clock Generator (MCG)", "Oscillator (OSC)" and
 * "System Integration Module (SIM)". Search the PDF for the register name.
 */
#include "clock.h"
#include "config.h"
#include "MKL46Z4.h"

/* ~1 s worst case at the reset clock; crystal start and PLL lock take a few ms. */
#define CLOCK_WAIT_LOOPS 1000000u

/* Spin until (MCG_S & mask) == expected. Returns 0 on success, -1 on timeout. */
static int mcg_wait(uint8_t mask, uint8_t expected)
{
    for (uint32_t i = 0; i < CLOCK_WAIT_LOOPS; i++) {
        if ((MCG->S & mask) == expected) {
            return 0;
        }
    }
    return -1;
}

int clock_init(void)
{
    /* SIM_CLKDIV1 (SIM chapter): OUTDIV1 = core divider (value+1), OUTDIV4 = bus/flash
     * divider applied after OUTDIV1 (value+1). 1,1 -> /2,/2. Set now, while still on
     * the ~21 MHz FLL, so the 96 MHz PLL gives 48 MHz core / 24 MHz bus when we switch. */
    SIM->CLKDIV1 = SIM_CLKDIV1_OUTDIV1(1) | SIM_CLKDIV1_OUTDIV4(1);

    /* OSC0_CR (OSC chapter): ERCLKEN=1 routes the crystal clock out as OSCERCLK,
     * which the TPMs will use later for an exact 1 MHz tick. */
    OSC0->CR = OSC_CR_ERCLKEN_MASK;

    /* MCG_C2 (MCG chapter): RANGE0=2 very-high-frequency crystal range,
     * HGO0=0 low-power oscillator mode, EREFS0=1 external reference is a crystal
     * (starts the oscillator). Same values as set15MHz(). */
    MCG->C2 = MCG_C2_RANGE0(2) | MCG_C2_HGO0(0) | MCG_C2_EREFS0(1);

    /* MCG_C1: CLKS=2 MCGOUTCLK comes straight from the crystal (FBE mode),
     * FRDIV=3 divides 8 MHz by 256 = 31.25 kHz for the FLL reference (must be
     * 31.25-39.06 kHz), IREFS=0 FLL reference is external. */
    MCG->C1 = MCG_C1_CLKS(2) | MCG_C1_FRDIV(3) | MCG_C1_IREFS(0);

    /* MCG_S status bits: OSCINIT0=1 crystal running, IREFST=0 reference switched
     * to external, CLKST=2 MCGOUTCLK now driven by the external reference. */
    if (mcg_wait(MCG_S_OSCINIT0_MASK, MCG_S_OSCINIT0_MASK)) return -1;
    if (mcg_wait(MCG_S_IREFST_MASK, 0u))                    return -2;
    if (mcg_wait(MCG_S_CLKST_MASK, MCG_S_CLKST(2)))         return -3;

    /* MCG_C5: PRDIV0=1 divides the crystal by (1+1) -> 4 MHz PLL reference
     * (must be 2-4 MHz). */
    MCG->C5 = MCG_C5_PRDIV0(1);

    /* MCG_C6: PLLS=1 select the PLL (PBE mode: PLL runs, but MCGOUTCLK still
     * from the crystal), VDIV0=0 multiply by 24 -> 4 MHz x 24 = 96 MHz
     * (VCO must be 48-100 MHz). */
    MCG->C6 = MCG_C6_PLLS(1) | MCG_C6_VDIV0(0);

    /* MCG_S: PLLST=1 PLLS selection took effect, LOCK0=1 PLL locked. */
    if (mcg_wait(MCG_S_PLLST_MASK, MCG_S_PLLST_MASK)) return -4;
    if (mcg_wait(MCG_S_LOCK0_MASK, MCG_S_LOCK0_MASK)) return -4;

    /* MCG_C1: CLKS=0 MCGOUTCLK from the PLL (PEE mode). FRDIV/IREFS unchanged. */
    MCG->C1 = MCG_C1_CLKS(0) | MCG_C1_FRDIV(3) | MCG_C1_IREFS(0);

    /* MCG_S CLKST=3: PLL now drives MCGOUTCLK. */
    if (mcg_wait(MCG_S_CLKST_MASK, MCG_S_CLKST(3))) return -5;

    /* SIM_SOPT2 (SIM chapter): PLLFLLSEL=1 makes the "MCGFLLCLK or MCGPLLCLK/2"
     * peripheral clock choice pick MCGPLLCLK/2 = 48 MHz (UART0 uses it). */
    SIM->SOPT2 |= SIM_SOPT2_PLLFLLSEL_MASK;

    SystemCoreClock = CORE_CLOCK_HZ;   /* CMSIS global, from system_MKL46Z4.c */
    return 0;
}
