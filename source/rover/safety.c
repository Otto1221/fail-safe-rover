/* safety.c - see safety.h. No peripheral registers here: it reads the link and
 * tells servo.c what to do. Pure enough that host_tests/test_safety.c runs it on
 * the laptop with fake link/servo/uart functions. */
#include "safety.h"
#include "../common/config.h"
#include "../common/protocol.h"
#include "../common/fault.h"
#include "../common/uart0.h"
#include "link.h"
#include "servo.h"
#include "ultrasonic.h"

#define CRC_SLOTS     10u    /* 10 x 100 ms = the 1 s window for F02 */
#define CRC_SLOT_MS  100u

static uint8_t  state;
static uint8_t  active_fault;
static cmd_t    drive_cmd;        /* what DRIVING passes to the wheels */
static bool     arm_released;     /* ARM seen OFF since entering DISARMED */
static bool     hb_was_valid;     /* heartbeat state at the previous step */
static bool     healthy_run;      /* SAFE_STOP: link healthy since healthy_since */
static uint32_t healthy_since;
static uint32_t turn_start_ms;    /* OBSTACLE_TURN: when the spin started */
static bool     boot_wdog;        /* this boot follows a watchdog reset */

static uint16_t crc_hist[CRC_SLOTS];   /* link_crc_errors() sampled every 100 ms */
static uint8_t  crc_slot;              /* oldest sample = next one to overwrite */
static uint32_t crc_slot_ms;

static uint16_t seq_logged;            /* link_seq_errors() when F03 was last logged */
static uint32_t seq_log_ms;
static uint32_t hw_logged;             /* UART hw_errors when F06 was last logged */
static uint32_t hw_log_ms;

static int abs8(int8_t v) { return v < 0 ? -(int)v : (int)v; }

static void enter_disarmed(void)
{
    servo_neutral();
    state = STATE_DISARMED;
    active_fault = FAULT_NONE;
    arm_released = false;      /* operator must release ARM and press it again */
}

/* Stop now, and report how long the stop took. condition_ms = when the fault
 * condition became true; cmd_ms = last valid CMD (have_cmd false: none yet). */
static void enter_safe_stop(uint8_t code, uint32_t now, uint32_t condition_ms,
                            bool have_cmd, uint32_t cmd_ms)
{
    servo_neutral();
    /* The new (neutral) pulse width reaches the pins at the start of the next
     * 20 ms PWM period, not instantly: count that wait in the latency. */
    uint32_t stop_ms = now + (servo_us_until_applied() + 999u) / 1000u;

    state = STATE_SAFE_STOP;
    active_fault = code;
    healthy_run = false;
    fault_log(code, now);

    uint32_t latency = stop_ms - condition_ms;
    uint32_t since_cmd = have_cmd ? stop_ms - cmd_ms : 0xFFFFu;
    uint8_t d[4];
    put_u16_be(&d[0], latency > 0xFFFFu ? 0xFFFFu : (uint16_t)latency);
    put_u16_be(&d[2], since_cmd > 0xFFFFu ? 0xFFFFu : (uint16_t)since_cmd);
    (void)link_send(ID_LATENCY, d, sizeof d);
}

static void enter_latched(uint8_t code, uint32_t now)
{
    servo_neutral();
    state = STATE_LATCHED_FAULT;
    active_fault = code;
    fault_log(code, now);
}

/* Bad frames counted in the last ~1 s. */
static uint16_t crc_errors_last_second(uint32_t now)
{
    uint16_t count = link_crc_errors();
    if ((uint32_t)(now - crc_slot_ms) >= CRC_SLOT_MS) {
        crc_slot_ms = now;
        crc_hist[crc_slot] = count;
        crc_slot = (uint8_t)((crc_slot + 1u) % CRC_SLOTS);
    }
    return (uint16_t)(count - crc_hist[crc_slot]);
}

/* F03 / F06 are logged, at most once per FAULT_REPEAT_MS each, so a noisy
 * link can't flush the 16-entry log. */
static void log_link_faults(uint32_t now)
{
    uint16_t seq = link_seq_errors();
    if (seq != seq_logged && (uint32_t)(now - seq_log_ms) >= FAULT_REPEAT_MS) {
        fault_log(FAULT_F03_SEQ_GAP, now);
        seq_logged = seq;
        seq_log_ms = now;
    }

    uart0_stats_t st;
    uart0_get_stats(&st);
    if (st.hw_errors != hw_logged && (uint32_t)(now - hw_log_ms) >= FAULT_REPEAT_MS) {
        fault_log(FAULT_F06_UART_HW_ERROR, now);
        hw_logged = st.hw_errors;
        hw_log_ms = now;
    }
}

void safety_init(uint32_t now_ms, bool watchdog_reset)
{
    uart0_stats_t st;
    uart0_get_stats(&st);

    state = STATE_BOOT;
    boot_wdog = watchdog_reset;
    active_fault = FAULT_NONE;
    drive_cmd.speed = 0;
    drive_cmd.steer = 0;
    drive_cmd.flags = 0u;
    arm_released = false;
    hb_was_valid = false;
    healthy_run = false;

    for (uint8_t i = 0; i < CRC_SLOTS; i++) {
        crc_hist[i] = link_crc_errors();
    }
    crc_slot = 0u;
    crc_slot_ms = now_ms;
    seq_logged = link_seq_errors();
    seq_log_ms = now_ms - FAULT_REPEAT_MS;   /* the first one is logged at once */
    hw_logged = st.hw_errors;
    hw_log_ms = now_ms - FAULT_REPEAT_MS;
}

void safety_step(uint32_t now)
{
    cmd_t cmd;
    uint32_t cmd_ms = 0u;
    bool have_cmd = link_get_cmd(&cmd, &cmd_ms);
    bool hb_valid = have_cmd && (uint32_t)(now - cmd_ms) < HB_TIMEOUT_MS;
    uint32_t deadline = cmd_ms + HB_TIMEOUT_MS;
    uint32_t gap_deadline;
    bool late = link_take_hb_gap(&gap_deadline);   /* a CMD came in just after a missed deadline */
    if (hb_valid && late) {
        deadline = gap_deadline;
    }
    /* Heartbeat lost: it was valid at the last step and is stale now, or a
     * deadline was missed between two steps. */
    bool lost_hb = hb_was_valid && (!hb_valid || late);
    bool crc_burst = crc_errors_last_second(now) > CRC_BURST_MAX;
    hb_was_valid = hb_valid;

    /* DISTANCE_NONE (no reading) is not near. */
    uint16_t dist = ultrasonic_distance_mm();
    bool near = dist != DISTANCE_NONE && dist < OBSTACLE_TURN_MM;

    log_link_faults(now);

    if (state == STATE_BOOT) {
        if (boot_wdog) {
            enter_latched(FAULT_F05_WATCHDOG_RESET, now);   /* the code hung last time: stay stopped */
        } else {
            enter_disarmed();
        }
    }

    /* Highest priority first. */
    if (state != STATE_LATCHED_FAULT && hb_valid && (cmd.flags & CMD_FLAG_ESTOP)) {
        enter_latched(FAULT_F09_ESTOP, now);
        return;
    }

    bool live = (state == STATE_DISARMED || state == STATE_DRIVING || state == STATE_OBSTACLE_TURN);
    if (live && lost_hb) {
        enter_safe_stop(FAULT_F01_HB_TIMEOUT, now, deadline, true, deadline - HB_TIMEOUT_MS);
        return;
    }
    if (live && crc_burst) {
        enter_safe_stop(FAULT_F02_CRC_ERRORS, now, now, have_cmd, cmd_ms);
        return;
    }

    switch (state) {
    case STATE_DISARMED:
        if (hb_valid) {
            if (!(cmd.flags & CMD_FLAG_ARM)) {
                arm_released = true;
            } else if (arm_released && abs8(cmd.speed) <= ARM_MAX_START
                       && abs8(cmd.steer) <= ARM_MAX_START) {
                drive_cmd = cmd;
                state = STATE_DRIVING;
            }
        }
        break;

    case STATE_DRIVING:
        /* hb_valid is true here: a lost heartbeat was handled above. */
        if (!(cmd.flags & CMD_FLAG_ARM)) {
            enter_disarmed();
        } else {
            drive_cmd = cmd;
            if (near && cmd.speed > 0) {
                /* The control task starts the spin at its next run (<= 20 ms). */
                state = STATE_OBSTACLE_TURN;
                turn_start_ms = now;
                active_fault = FAULT_F04_OBSTACLE;
                fault_log(FAULT_F04_OBSTACLE, now);
            }
        }
        break;

    case STATE_OBSTACLE_TURN:
        /* Heartbeat loss, CRC burst and ESTOP were handled above, so they still
         * stop the spin at once. The operator's speed/steer are ignored here. */
        if (!(cmd.flags & CMD_FLAG_ARM)) {
            enter_disarmed();
        } else if ((uint32_t)(now - turn_start_ms) >= TURN_MS) {
            drive_cmd = cmd;              /* back to driving: still < 10 cm and forward = turn again */
            state = STATE_DRIVING;
            active_fault = FAULT_NONE;
        }
        break;

    case STATE_SAFE_STOP:
        if (hb_valid && !crc_burst) {
            if (!healthy_run) {
                healthy_run = true;
                healthy_since = now;
            } else if ((uint32_t)(now - healthy_since) >= SAFE_STOP_RECOVER_MS) {
                enter_disarmed();
            }
        } else {
            healthy_run = false;
        }
        break;

    case STATE_LATCHED_FAULT:
        if (hb_valid && (cmd.flags & CMD_FLAG_CLEAR_FAULT) && !(cmd.flags & CMD_FLAG_ESTOP)) {
            enter_disarmed();
        }
        break;

    default:
        break;
    }
}

bool safety_output(int8_t *speed, int8_t *steer)
{
    if (state == STATE_DRIVING) {
        *speed = drive_cmd.speed;
        *steer = drive_cmd.steer;
        return true;
    }
    if (state == STATE_OBSTACLE_TURN) {
        *speed = 0;                       /* spin in place, ~180 degrees */
        *steer = TURN_STEER;
        return true;
    }
    return false;
}

uint8_t safety_state(void)
{
    return state;
}

uint8_t safety_active_fault(void)
{
    return active_fault;
}
