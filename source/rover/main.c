/* main.c - build step 1: clock + 1 kHz timebase + UART0 debug CLI.
 *
 * What you should see after flashing:
 *   - Red LED flashes on for an instant at reset, then off (clock came up).
 *     Red LED stays ON = clock_init() failed (crystal or PLL never became ready).
 *   - Green LED blinks: 0.5 s on, 0.5 s off.
 *   - Serial terminal at 115200 8N1 shows a banner and a "> " prompt; typed
 *     characters echo back, and PING / GET MS / ECHO get "OK ..." replies.
 */
#include <stdint.h>
#include "../common/config.h"
#include "../common/clock.h"
#include "../common/timebase.h"
#include "../common/status_led.h"
#include "../common/uart0.h"
#include "../common/debug_cli.h"

#define BLINK_HALF_PERIOD_MS 500u

int main(void)
{
    status_led_init();

    led_red_on();                       /* red = "clock not up yet" */
    if (clock_init() != 0) {
        while (1) {                     /* red stays on: clock failed, UART baud would be wrong */
        }
    }
    led_red_off();

    timebase_init();
    uart0_init(DEBUG_UART_BAUD);

    uart0_puts("\r\nECE3140 rover - step 1: clock + timebase + CLI\r\n");
    uart0_puts("core_hz=");
    uart0_put_u32(CORE_CLOCK_HZ);
    uart0_puts(" bus_hz=");
    uart0_put_u32(BUS_CLOCK_HZ);
    uart0_puts("\r\n");
    debug_cli_init();

    uint32_t last_blink = millis();
    while (1) {
        debug_cli_poll();

        if ((uint32_t)(millis() - last_blink) >= BLINK_HALF_PERIOD_MS) {
            last_blink += BLINK_HALF_PERIOD_MS;
            led_green_toggle();
        }
    }
}
