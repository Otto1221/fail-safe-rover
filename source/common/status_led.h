#ifndef STATUS_LED_H
#define STATUS_LED_H

/* FRDM-KL46Z user LEDs, both active low: green = PTD5, red = PTE29.
 * Note: PTD5 is also a UART2 pin option (ALT3). We won't use that pin for the link. */
void status_led_init(void);   /* both LEDs off */

void led_green_on(void);
void led_green_off(void);
void led_green_toggle(void);
void led_red_on(void);
void led_red_off(void);

#endif /* STATUS_LED_H */
