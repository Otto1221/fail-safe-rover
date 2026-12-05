/* servo.c - TPM1 edge-aligned PWM for the two wheel servos. See servo.h.
 *
 * Register descriptions: KL46 RM chapter "Timer/PWM Module (TPM)", plus the
 * SIM and PORT chapters.
 * Pin mux: PTA12 = TPM1_CH0 and PTA13 = TPM1_CH1 on ALT3. NXP's FRDM-KL46Z pin
 * data confirms TPM1_CH0/CH1 are functions of these pins (J1[8]/D3, J2[2]/D8)
 * but does not list the ALT number. ALT3 is from the KL46 pinout table:
 * check KL46 RM chapter "Signal Multiplexing and Signal Descriptions",
 * rows PTA12/PTA13, column ALT3. If the wheels never respond, check this first.
 */
#include "servo.h"
#include "../common/config.h"
#include "MKL46Z4.h"

#define CH_LEFT   0u   /* TPM1 channel 0 */
#define CH_RIGHT  1u   /* TPM1 channel 1 */

static uint16_t neutral_us[2] = {SERVO_L_NEUTRAL_US, SERVO_R_NEUTRAL_US};
static uint16_t pulse_us[2];

static uint16_t clamp_pulse(int32_t us)
{
    if (us < (int32_t)SERVO_MIN_US) return SERVO_MIN_US;
    if (us > (int32_t)SERVO_MAX_US) return SERVO_MAX_US;
    return (uint16_t)us;
}

static int32_t clamp100(int32_t v)
{
    if (v > 100) return 100;
    if (v < -100) return -100;
    return v;
}

static void set_pulse(uint8_t side, uint16_t us)
{
    pulse_us[side] = us;
    /* TPM1_CnV: channel value = pulse width in counts (1 count = 1 us). In PWM
     * mode the hardware loads it when the counter wraps, so a period is never cut short. */
    TPM1->CONTROLS[side == SERVO_LEFT ? CH_LEFT : CH_RIGHT].CnV = us;
}

void servo_init(void)
{
    pulse_us[SERVO_LEFT] = neutral_us[SERVO_LEFT];
    pulse_us[SERVO_RIGHT] = neutral_us[SERVO_RIGHT];

    /* SIM_SOPT2 TPMSRC=2 (SIM chapter): every TPM counts OSCERCLK = the 8 MHz
     * crystal (clock_init() set OSC0_CR ERCLKEN=1 so it is available). */
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    /* SIM_SCGC6 TPM1=1: clock gate on, so TPM1 registers can be written.
     * SIM_SCGC5 PORTA=1: so we can set the PTA12/PTA13 pin mux. */
    SIM->SCGC6 |= SIM_SCGC6_TPM1_MASK;
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;

    /* TPM1_SC = 0 (TPM chapter): CMOD=0 counter stopped while we configure. */
    TPM1->SC = 0u;

    /* TPM1_CNT: any write resets the counter to 0. */
    TPM1->CNT = 0u;

    /* TPM1_MOD: counter runs 0..MOD then wraps: 19999 + 1 counts at 1 MHz = 20 ms = 50 Hz. */
    TPM1->MOD = SERVO_PERIOD_US - 1u;

    /* TPM1_C0SC / C1SC: MSB=1, MSA=0, ELSB=1, ELSA=0 = edge-aligned PWM with
     * high-true pulses: output high from counter 0 until it reaches CnV, then low. */
    TPM1->CONTROLS[CH_LEFT].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM1->CONTROLS[CH_RIGHT].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM1->CONTROLS[CH_LEFT].CnV = pulse_us[SERVO_LEFT];
    TPM1->CONTROLS[CH_RIGHT].CnV = pulse_us[SERVO_RIGHT];

    /* TPM1_SC: CMOD=1 count every TPM counter clock, PS=3 prescale /8:
     * 8 MHz / 8 = 1 MHz, so 1 count = 1 us. CPWMS=0 up-counting (edge-aligned). */
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(3);

    /* PORTA_PCR12/13 (PORT chapter): MUX=3 (ALT3) connects the pins to
     * TPM1_CH0/CH1. Done last, so the first pulse the servos ever see is neutral. */
    PORTA->PCR[12] = PORT_PCR_MUX(3);
    PORTA->PCR[13] = PORT_PCR_MUX(3);
}

void servo_neutral(void)
{
    set_pulse(SERVO_LEFT, neutral_us[SERVO_LEFT]);
    set_pulse(SERVO_RIGHT, neutral_us[SERVO_RIGHT]);
}

void servo_drive(int8_t speed, int8_t steer)
{
    int32_t left = clamp100((int32_t)speed + steer);
    int32_t right = clamp100((int32_t)speed - steer);

    set_pulse(SERVO_LEFT,
              clamp_pulse((int32_t)neutral_us[SERVO_LEFT] + SERVO_L_DIR * left * SERVO_SPAN_US / 100));
    set_pulse(SERVO_RIGHT,
              clamp_pulse((int32_t)neutral_us[SERVO_RIGHT] + SERVO_R_DIR * right * SERVO_SPAN_US / 100));
}

bool servo_set_neutral_us(uint8_t side, uint16_t us)
{
    if (side > SERVO_RIGHT || us < SERVO_NEUTRAL_MIN_US || us > SERVO_NEUTRAL_MAX_US) {
        return false;
    }
    neutral_us[side] = us;
    return true;
}

uint16_t servo_neutral_us(uint8_t side)
{
    return neutral_us[side > SERVO_RIGHT ? SERVO_RIGHT : side];
}

uint16_t servo_pulse_us(uint8_t side)
{
    return pulse_us[side > SERVO_RIGHT ? SERVO_RIGHT : side];
}

uint32_t servo_us_until_applied(void)
{
    /* TPM1_CNT (TPM chapter): the counter, 0..MOD, 1 count = 1 us. In edge-aligned
     * PWM a new CnV is loaded when the counter wraps MOD -> 0 (TPM chapter,
     * "CnV register update"), so it takes effect after MOD + 1 - CNT more counts. */
    uint32_t cnt = TPM1->CNT & TPM_CNT_COUNT_MASK;
    return SERVO_PERIOD_US - cnt;
}
