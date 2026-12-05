/* ultrasonic.c - see ultrasonic.h.
 *
 * Register descriptions: KL46 RM chapters "Timer/PWM Module (TPM)", "System
 * Integration Module (SIM)", "Port Control and Interrupts (PORT)" and
 * "General-Purpose Input/Output (GPIO)".
 * Pin mux checked in NXP's pin data for MKL46Z256VLL4 (MCUXpresso Config Tools,
 * ~/.nxp/mcu_data_25.06/.../signal_configuration.xml):
 *   PTB2 ALT3 = TPM2_CH0, PTB3 ALT1 = GPIO.
 *
 * ISR <-> task sharing (PLAN.md "Tasks and concurrency"): TPM2_IRQHandler
 * only writes the capture variables below; the task reads/resets them with
 * interrupts off. No locks in the ISR.
 */
#include "ultrasonic.h"
#include "../common/config.h"
#include "../common/protocol.h"
#include "../common/fault.h"
#include "../common/timebase.h"
#include "MKL46Z4.h"

#define TRIG_PIN   3u    /* PTB3 */
#define ECHO_PIN   2u    /* PTB2 */
#define TRIG_US   10u
#define NO_RISE_MS 30u   /* no rising edge this long after a ping: sensor didn't answer */

/* Written by TPM2_IRQHandler. */
static volatile uint16_t rise_count;     /* TPM2 count at the rising edge */
static volatile uint32_t rise_ms;
static volatile bool     waiting_fall;   /* saw the rising edge, falling edge not yet */
static volatile bool     echo_done;      /* a complete pulse is in echo_us */
static volatile uint16_t echo_us;

/* Task-only state. */
static bool     ping_out;                /* trigger sent, result not collected yet */
static uint32_t ping_ms;
static uint32_t last_ping_ms;
static uint16_t distance = DISTANCE_NONE;
static uint32_t distance_ms;
static bool     f08_logged;
static ultra_stats_t stats;

static void inc16(uint16_t *c) { if (*c != 0xFFFFu) (*c)++; }

void ultrasonic_init(void)
{
    /* SIM_SCGC5 PORTB=1, SIM_SCGC6 TPM2=1 (SIM chapter): clock gates on, so
     * the PORTB and TPM2 registers can be written. */
    SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK;
    SIM->SCGC6 |= SIM_SCGC6_TPM2_MASK;

    /* SIM_SOPT2 TPMSRC=2 (SIM chapter): all TPMs count OSCERCLK, the 8 MHz
     * crystal. servo.c sets the same value; set here too so this module stands alone. */
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    /* SIM_SOPT4 TPM2CH0SRC=0 (SIM chapter, its reset value): TPM2 channel 0
     * captures the TPM2_CH0 pin, not the analog comparator output. */
    SIM->SOPT4 &= ~SIM_SOPT4_TPM2CH0SRC_MASK;

    /* Trig, PTB3: PORTB_PCR3 MUX=1 (PORT chapter) = GPIO. GPIOB_PCOR bit 3
     * drives it low first, then GPIOB_PDDR bit 3 = 1 makes it an output (GPIO chapter). */
    PORTB->PCR[TRIG_PIN] = PORT_PCR_MUX(1);
    PTB->PCOR = 1u << TRIG_PIN;
    PTB->PDDR |= 1u << TRIG_PIN;

    /* TPM2_SC = 0 (TPM chapter): CMOD=0, counter stopped while we configure. */
    TPM2->SC = 0u;
    /* TPM2_CNT: any write resets the counter to 0. */
    TPM2->CNT = 0u;
    /* TPM2_MOD = 0xFFFF: free-running 16-bit counter, wraps every 65.536 ms. */
    TPM2->MOD = 0xFFFFu;
    /* TPM2_C0SC (TPM chapter): MSB=0, MSA=0, ELSB=1, ELSA=1 = input capture on
     * both edges (CnV gets the counter value at each edge); CHIE=1 = interrupt
     * on each capture. */
    TPM2->CONTROLS[0].CnSC = TPM_CnSC_ELSB_MASK | TPM_CnSC_ELSA_MASK | TPM_CnSC_CHIE_MASK;
    /* TPM2_STATUS: write 1 to clear any stale channel 0 / overflow flag. */
    TPM2->STATUS = TPM_STATUS_CH0F_MASK | TPM_STATUS_TOF_MASK;

    NVIC_ClearPendingIRQ(TPM2_IRQn);     /* IRQ 19 */
    NVIC_EnableIRQ(TPM2_IRQn);

    /* TPM2_SC: CMOD=1 count every TPM clock, PS=3 prescale /8: 8 MHz / 8 =
     * 1 MHz, so 1 count = 1 us. TOIE=0: no overflow interrupt needed. */
    TPM2->SC = TPM_SC_CMOD(1) | TPM_SC_PS(3);

    /* Echo, PTB2: PORTB_PCR2 MUX=3 (PORT chapter) = ALT3 = TPM2_CH0. No
     * pull-up/down: the divider defines the level. */
    PORTB->PCR[ECHO_PIN] = PORT_PCR_MUX(3);
}

void TPM2_IRQHandler(void)
{
    /* TPM2_STATUS CH0F (TPM chapter): channel 0 captured an edge into C0V. */
    if (TPM2->STATUS & TPM_STATUS_CH0F_MASK) {
        uint16_t t = (uint16_t)TPM2->CONTROLS[0].CnV;   /* counter value at the edge */
        TPM2->STATUS = TPM_STATUS_CH0F_MASK;              /* write 1 to clear CH0F */

        /* GPIOB_PDIR bit 2 (GPIO chapter): the Echo pin's level right now.
         * High = that edge was the rising one. (The pulse is >= ~100 us long,
         * so it can't have changed again within the few us we take to get here.) */
        if (PTB->PDIR & (1u << ECHO_PIN)) {
            rise_count = t;
            rise_ms = millis();
            waiting_fall = true;
        } else if (waiting_fall) {
            echo_us = (uint16_t)(t - rise_count);   /* 16-bit subtraction handles the wrap */
            waiting_fall = false;
            echo_done = true;
        }
    }
}

static void timeout(uint32_t now)
{
    ping_out = false;
    distance = DISTANCE_NONE;
    inc16(&stats.timeouts);
    if (!f08_logged) {                   /* once per loss of readings, not every 50 ms */
        fault_log(FAULT_F08_ULTRASONIC_TIMEOUT, now);
        f08_logged = true;
    }
}

static void trigger(uint32_t now)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    echo_done = false;                   /* forget anything left from the last ping */
    waiting_fall = false;
    __set_PRIMASK(primask);

    /* GPIOB_PSOR / PCOR bit 3 (GPIO chapter): Trig high, wait 10+ us, Trig low.
     * The wait counts TPM2 ticks (1 us each). */
    PTB->PSOR = 1u << TRIG_PIN;
    uint16_t start = (uint16_t)TPM2->CNT;
    while ((uint16_t)((uint16_t)TPM2->CNT - start) <= TRIG_US) {
    }
    PTB->PCOR = 1u << TRIG_PIN;

    ping_out = true;
    ping_ms = now;
    last_ping_ms = now;
    inc16(&stats.pings);
}

void ultrasonic_task(uint32_t now)
{
    bool done, waiting;
    uint16_t width;
    uint32_t rms;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    done = echo_done;
    echo_done = false;
    width = echo_us;
    waiting = waiting_fall;
    rms = rise_ms;
    __set_PRIMASK(primask);

    if (ping_out) {
        if (done) {
            ping_out = false;
            stats.last_echo_us = width;
            if (width <= ULTRA_TIMEOUT_US) {
                distance = ultrasonic_us_to_mm(width);
                distance_ms = now;
                f08_logged = false;
                inc16(&stats.echoes);
            } else {
                timeout(now);            /* echo longer than 30 ms: nothing in range */
            }
        } else if (waiting && (uint32_t)(now - rms) > ULTRA_TIMEOUT_US / 1000u) {
            primask = __get_PRIMASK();
            __disable_irq();
            waiting_fall = false;        /* ignore that pulse's falling edge when it comes */
            __set_PRIMASK(primask);
            timeout(now);
        } else if (!waiting && (uint32_t)(now - ping_ms) > NO_RISE_MS) {
            timeout(now);                /* sensor never answered */
        }
    }

    if (distance != DISTANCE_NONE && (uint32_t)(now - distance_ms) > ULTRA_STALE_MS) {
        distance = DISTANCE_NONE;
    }

    if (!ping_out && (uint32_t)(now - last_ping_ms) >= ULTRA_PERIOD_MS) {
        /* GPIOB_PDIR bit 2: don't ping while Echo is still high from the last
         * one (some clones hold it ~150 ms when nothing echoes). */
        if (!(PTB->PDIR & (1u << ECHO_PIN))) {
            trigger(now);
        } else if ((uint32_t)(now - last_ping_ms) >= 4u * ULTRA_PERIOD_MS) {
            last_ping_ms = now;          /* Echo stuck high: count it, try again later */
            timeout(now);
        }
    }
}

uint16_t ultrasonic_distance_mm(void)
{
    return distance;
}

void ultrasonic_get_stats(ultra_stats_t *out)
{
    *out = stats;
}
