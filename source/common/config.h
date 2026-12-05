/* config.h - board-wide constants.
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
#define LINK_UART_BAUD       115200u   /* UART0 = OpenSDA USB serial to the laptop */

/* Link timing (PLAN.md "Link protocol"). */
#define HB_TIMEOUT_MS           100u   /* no valid CMD for this long = link loss */
#define STATUS_PERIOD_MS        100u   /* STATUS frame at 10 Hz */
#define CONTROL_PERIOD_MS        20u   /* servo update, one PWM period */

/* Safety state machine (PLAN.md "Rover safety state machine"). */
#define SAFETY_PERIOD_MS          5u   /* safety task rate */
#define SAFE_STOP_RECOVER_MS    500u   /* SAFE_STOP -> DISARMED after this long of healthy link */
#define ARM_MAX_START             5    /* arming needs |speed| and |steer| <= this (no lurch) */
#define CRC_BURST_MAX             5u   /* more than this many bad frames in 1 s -> F02 */
#define FAULT_REPEAT_MS        1000u   /* log F03 / F06 at most once per second */
#define OBSTACLE_TURN_MM        100u   /* DRIVING forward closer than this (10 cm) -> OBSTACLE_TURN */
/* OBSTACLE_TURN spins in place (~180 degrees) for TURN_MS with speed 0, steer TURN_STEER
 * (+ = right; same mixing as holding the right arrow in tools/remote.py), then
 * goes back to DRIVING. There is no wheel or heading sensor, so the angle comes
 * from the time. CALIBRATE on the floor: if one turn goes X degrees, set
 * TURN_MS = TURN_MS * 180 / X. Battery voltage and floor change it a bit. */
#define TURN_STEER               50
#define TURN_MS                3000u   /* ~180 degrees: 1500 ms measured ~90 on the floor (2026-12-05) */

/* Wheel servos (PLAN.md "Timing and peripherals"). TPM1 at 1 MHz: 1 count = 1 us. */
#define SERVO_PERIOD_US       20000u   /* 50 Hz */
#define SERVO_L_NEUTRAL_US     1500u   /* stop pulse: calibrate with tools/servo_cal.py */
#define SERVO_R_NEUTRAL_US     1500u
#define SERVO_SPAN_US           300    /* pulse change at |speed| = 100 */
/* Direction: which way a longer pulse turns each wheel. Set on the robot
 * (2026-12-05): with +1/-1, forward drove backward and right turned left, so
 * both were flipped. The two stay opposite because the servos face each other. */
#define SERVO_L_DIR            (-1)
#define SERVO_R_DIR            (+1)
#define SERVO_MIN_US           1000u   /* hard clamp on every pulse */
#define SERVO_MAX_US           2000u
#define SERVO_NEUTRAL_MIN_US   1300u   /* SET_NEUTRAL accepts only this range */
#define SERVO_NEUTRAL_MAX_US   1700u

#endif /* CONFIG_H */
