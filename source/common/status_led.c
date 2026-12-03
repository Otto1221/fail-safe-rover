/* status_led.c - the two FRDM-KL46Z user LEDs.
 *
 * Register descriptions: KL46 RM chapters "Port Control and Interrupts (PORT)",
 * "General-Purpose Input/Output (GPIO)" and "System Integration Module (SIM)".
 * Pins from the FRDM-KL46Z schematic: green LED on PTD5, red LED on PTE29,
 * cathode to the pin, so driving the pin LOW turns the LED ON.
 */
#include "status_led.h"
#include "MKL46Z4.h"

#define GREEN_PIN 5u    /* PTD5  */
#define RED_PIN   29u   /* PTE29 */

void status_led_init(void)
{
    /* SIM_SCGC5 (SIM chapter): PORTD=1, PORTE=1 turn on the port clock gates. */
    SIM->SCGC5 |= SIM_SCGC5_PORTD_MASK | SIM_SCGC5_PORTE_MASK;

    /* PORTx_PCRn (PORT chapter): MUX=1 connects the pin to GPIO. */
    PORTD->PCR[GREEN_PIN] = PORT_PCR_MUX(1);
    PORTE->PCR[RED_PIN]   = PORT_PCR_MUX(1);

    /* GPIOx_PSOR (GPIO chapter): write 1 sets the output high = LED off.
     * Done before making the pin an output so the LED never flashes on. */
    PTD->PSOR = 1u << GREEN_PIN;
    PTE->PSOR = 1u << RED_PIN;

    /* GPIOx_PDDR: 1 = pin is an output. */
    PTD->PDDR |= 1u << GREEN_PIN;
    PTE->PDDR |= 1u << RED_PIN;
}

/* GPIOx_PCOR: write 1 drives the pin low (LED on).
 * GPIOx_PSOR: write 1 drives the pin high (LED off).
 * GPIOx_PTOR: write 1 flips the pin. */
void led_green_on(void)     { PTD->PCOR = 1u << GREEN_PIN; }
void led_green_off(void)    { PTD->PSOR = 1u << GREEN_PIN; }
void led_green_toggle(void) { PTD->PTOR = 1u << GREEN_PIN; }
void led_red_on(void)       { PTE->PCOR = 1u << RED_PIN; }
void led_red_off(void)      { PTE->PSOR = 1u << RED_PIN; }
