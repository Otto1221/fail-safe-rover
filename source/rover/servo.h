/* servo.h - two continuous-rotation wheel servos on TPM1 PWM.
 *
 * Left  = PTA12 (J1 pin 8, D3) = TPM1_CH0
 * Right = PTA13 (J2 pin 2, D8) = TPM1_CH1
 * 50 Hz, 1 count = 1 us, pulse width = CnV. A servo stops at its "neutral"
 * pulse (~1500 us, different per servo: calibrate with tools/servo_cal.py).
 */
#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

#define SERVO_LEFT   0u
#define SERVO_RIGHT  1u

/* Start TPM1 with both outputs at their neutral pulse. Needs clock_init()
 * first (TPM1 counts the 8 MHz crystal clock OSCERCLK). */
void servo_init(void);

/* Both wheels to neutral (stop). The new pulse starts at the next 20 ms PWM
 * period boundary: TPM hardware loads CnV when the counter wraps. */
void servo_neutral(void);

/* Differential drive: left = speed + steer, right = speed - steer, clamped to
 * +-100; pulse = neutral + dir * value * SERVO_SPAN_US / 100. Right is mirrored. */
void servo_drive(int8_t speed, int8_t steer);

/* Calibration: change a wheel's stop pulse at run time (RAM only; put the
 * final values in config.h). Rejects values outside
 * SERVO_NEUTRAL_MIN_US..SERVO_NEUTRAL_MAX_US. */
bool servo_set_neutral_us(uint8_t side, uint16_t pulse_us);

/* Microseconds until a pulse width set now reaches the pins (the start of the
 * next PWM period), 1..20000. Used to measure the real stop latency. */
uint32_t servo_us_until_applied(void);

uint16_t servo_neutral_us(uint8_t side);
uint16_t servo_pulse_us(uint8_t side);   /* pulse currently commanded */

#endif /* SERVO_H */
