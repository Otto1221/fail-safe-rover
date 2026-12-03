/* config.h - board-wide constants shared by both node roles.
 *
 * Clock tree after clock_init() (see clock.c):
 *   8 MHz crystal -> /2 -> 4 MHz -> PLL x24 -> 96 MHz (MCGPLLCLK)
 *   core clock  = 96 / 2 = 48 MHz   (SIM_CLKDIV1 OUTDIV1 = /2)
 *   bus clock   = 48 / 2 = 24 MHz   (SIM_CLKDIV1 OUTDIV4 = /2)  -> PIT, UART1, UART2
 *   MCGPLLCLK/2 = 48 MHz            -> UART0 (SIM_SOPT2 UART0SRC=1, PLLFLLSEL=1)
 *   OSCERCLK    =  8 MHz            -> TPMs later (prescale /8 = exactly 1 MHz)
 */
#ifndef CONFIG_H
#define CONFIG_H

#define CRYSTAL_HZ          8000000u
#define CORE_CLOCK_HZ      48000000u
#define BUS_CLOCK_HZ       24000000u
#define UART0_CLOCK_HZ     48000000u
#define OSCERCLK_HZ         8000000u

#define TIMEBASE_HZ            1000u   /* ms_ticks increments per second */
#define DEBUG_UART_BAUD      115200u   /* UART0 = OpenSDA USB serial to the laptop */

#endif /* CONFIG_H */
