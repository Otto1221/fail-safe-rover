/* main.c - build step 4: ultrasonic distance + obstacle turn-around (on top of step 3's driving).
 *
 * Runs: 48 MHz clock, 1 kHz SysTick, interrupt-driven UART0, frame parser,
 * TPM1 PWM to both wheel servos, and these tasks from a SysTick-timed loop
 * (moved onto the lab scheduler later, PLAN.md "Tasks and concurrency"):
 *   link     every pass  drain the RX ring, parse frames, keep the latest CMD
 *   safety   5 ms        state machine (safety.c): ARM, ESTOP, heartbeat timeout, CRC burst
 *   sensor   every pass  ultrasonic: ping every 50 ms, collect the echo (ultrasonic.c)
 *   control  20 ms       wheels follow the CMD in DRIVING, spin in OBSTACLE_TURN, else neutral
 *   telemetry 100 ms     STATUS + SERVO_ECHO + ULTRA_ECHO frames
 *
 * LEDs (step 3; step 5 replaces red-steady with blinking the fault number):
 *   green: short blip every second = DISARMED, steady = DRIVING, fast blink = OBSTACLE_TURN
 *   red:   steady = SAFE_STOP or LATCHED_FAULT (the laptop window says which fault)
 */
#include <stdint.h>
#include "../common/config.h"
#include "../common/clock.h"
#include "../common/timebase.h"
#include "../common/status_led.h"
#include "../common/uart0.h"
#include "../common/protocol.h"
#include "../common/fault.h"
#include "link.h"
#include "servo.h"
#include "safety.h"
#include "ultrasonic.h"

#define DISARMED_BLIP_PERIOD_MS 1000u
#define DISARMED_BLIP_ON_MS       60u
#define TURN_BLINK_MS            100u

static void send_status(void)
{
    uint8_t d[8];
    d[0] = safety_state();
    d[1] = safety_active_fault();
    put_u16_be(&d[2], ultrasonic_distance_mm());
    put_u16_be(&d[4], link_crc_errors());
    put_u16_be(&d[6], link_seq_errors());
    (void)link_send(ID_STATUS, d, sizeof d);
}

static void send_servo_echo(void)
{
    uint8_t d[8];
    put_u16_be(&d[0], servo_pulse_us(SERVO_LEFT));
    put_u16_be(&d[2], servo_pulse_us(SERVO_RIGHT));
    put_u16_be(&d[4], servo_neutral_us(SERVO_LEFT));
    put_u16_be(&d[6], servo_neutral_us(SERVO_RIGHT));
    (void)link_send(ID_SERVO_ECHO, d, sizeof d);
}

static void send_ultra_echo(void)
{
    ultra_stats_t u;
    uint8_t d[8];
    ultrasonic_get_stats(&u);
    put_u16_be(&d[0], u.last_echo_us);
    put_u16_be(&d[2], u.pings);
    put_u16_be(&d[4], u.echoes);
    put_u16_be(&d[6], u.timeouts);
    (void)link_send(ID_ULTRA_ECHO, d, sizeof d);
}

static void update_leds(uint32_t now)
{
    uint8_t s = safety_state();

    if (s == STATE_DRIVING) {
        led_green_on();
    } else if (s == STATE_DISARMED && (now % DISARMED_BLIP_PERIOD_MS) < DISARMED_BLIP_ON_MS) {
        led_green_on();
    } else if (s == STATE_OBSTACLE_TURN && (now / TURN_BLINK_MS) % 2u == 0u) {
        led_green_on();
    } else {
        led_green_off();
    }

    if (s == STATE_SAFE_STOP || s == STATE_LATCHED_FAULT) {
        led_red_on();
    } else {
        led_red_off();
    }
}

int main(void)
{
    status_led_init();

    led_red_on();                       /* red = "clock not up yet" */
    if (clock_init() != 0) {
        while (1) {                     /* red stays on: clock failed. Servo pins never enabled. */
        }
    }
    led_red_off();

    servo_init();                       /* neutral pulses from here on, as early as possible */
    timebase_init();
    ultrasonic_init();
    uart0_init(LINK_UART_BAUD);
    link_init();
    (void)fault_init();                 /* step 5 uses the "log survived a reset" answer */
    safety_init(millis());

    uint32_t last_safety = millis();
    uint32_t last_control = millis();
    uint32_t last_status = millis();

    while (1) {
        uint32_t now = millis();

        link_poll(now);
        ultrasonic_task(now);

        if ((uint32_t)(now - last_safety) >= SAFETY_PERIOD_MS) {
            last_safety = now;
            safety_step(now);
        }

        if ((uint32_t)(now - last_control) >= CONTROL_PERIOD_MS) {
            int8_t speed, steer;
            last_control = now;
            if (safety_output(&speed, &steer)) {
                servo_drive(speed, steer);
            } else {
                servo_neutral();
            }
        }

        if ((uint32_t)(now - last_status) >= STATUS_PERIOD_MS) {
            last_status = now;
            send_status();
            send_servo_echo();
            send_ultra_echo();
        }

        update_leds(now);
    }
}
