/* test_safety.c - runs rover/safety.c on the laptop against a fake link,
 * fake servos and a fake clock. No hardware. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "protocol.h"
#include "fault.h"
#include "uart0.h"
#include "../source/rover/link.h"
#include "../source/rover/servo.h"
#include "../source/rover/safety.h"
#include "../source/rover/ultrasonic.h"

static int failures;
#define CHECK(cond, what) do { if (!(cond)) { failures++; printf("FAIL line %d: %s\n", __LINE__, what); } } while (0)

/* ---- fake link (same heartbeat-gap rule as link.c) ---- */
static bool     f_have_cmd;
static cmd_t    f_cmd;
static uint32_t f_cmd_ms;
static bool     f_gap;
static uint32_t f_gap_deadline;
static uint16_t f_crc_errors, f_seq_errors;
static uint8_t  f_last_tx[8];
static uint16_t f_last_tx_id;
static int      f_latency_frames;

bool link_get_cmd(cmd_t *cmd, uint32_t *rx_ms)
{
    if (!f_have_cmd) return false;
    *cmd = f_cmd;
    *rx_ms = f_cmd_ms;
    return true;
}
bool link_take_hb_gap(uint32_t *deadline_ms)
{
    if (!f_gap) return false;
    f_gap = false;
    *deadline_ms = f_gap_deadline;
    return true;
}
bool link_send(uint16_t id, const uint8_t *data, uint8_t len)
{
    f_last_tx_id = id;
    memcpy(f_last_tx, data, len);
    if (id == ID_LATENCY) f_latency_frames++;
    return true;
}
uint16_t link_crc_errors(void) { return f_crc_errors; }
uint16_t link_seq_errors(void) { return f_seq_errors; }

/* ---- fake servos / uart ---- */
static int      f_neutral_calls;
static uint32_t f_until_us = 12000u;   /* pretend the PWM period has 12 ms left */
void servo_neutral(void) { f_neutral_calls++; }
uint32_t servo_us_until_applied(void) { return f_until_us; }
void uart0_get_stats(uart0_stats_t *out) { memset(out, 0, sizeof *out); }

/* ---- fake ultrasonic ---- */
static uint16_t f_distance = DISTANCE_NONE;
uint16_t ultrasonic_distance_mm(void) { return f_distance; }

/* ---- fake time ---- */
static uint32_t now_ms;

static void cmd_arrives(int8_t speed, int8_t steer, uint8_t flags)
{
    if (f_have_cmd && now_ms - f_cmd_ms >= HB_TIMEOUT_MS) {
        f_gap = true;
        f_gap_deadline = f_cmd_ms + HB_TIMEOUT_MS;
    }
    f_cmd.speed = speed;
    f_cmd.steer = steer;
    f_cmd.flags = flags;
    f_cmd_ms = now_ms;
    f_have_cmd = true;
}

/* Run for ms milliseconds: CMD every 20 ms if sending, safety step every 5 ms. */
static void run(uint32_t ms, bool sending, int8_t speed, int8_t steer, uint8_t flags)
{
    for (uint32_t i = 0; i < ms; i++) {
        now_ms++;
        if (sending && now_ms % 20u == 0u) cmd_arrives(speed, steer, flags);
        if (now_ms % SAFETY_PERIOD_MS == 0u) safety_step(now_ms);
    }
}

static void reset_all(void)
{
    memset(&f_cmd, 0, sizeof f_cmd);
    f_have_cmd = f_gap = false;
    f_crc_errors = f_seq_errors = 0;
    f_latency_frames = f_neutral_calls = 0;
    f_distance = DISTANCE_NONE;
    now_ms = 1000u;
    (void)fault_init();
    fault_clear();
    safety_init(now_ms, false);
}

/* Fresh rover with the laptop connected, ARM off, then armed and DRIVING. */
static void to_driving(void)
{
    reset_all();
    run(100, true, 0, 0, 0);
    run(100, true, 0, 0, CMD_FLAG_ARM);
}

int main(void)
{
    int8_t sp, st;

    /* Boot, no laptop: DISARMED and stays there (no F01 without a link). */
    reset_all();
    CHECK(safety_state() == STATE_BOOT, "starts in BOOT");
    run(5, false, 0, 0, 0);
    CHECK(safety_state() == STATE_DISARMED, "BOOT -> DISARMED at the first step");
    run(3000, false, 0, 0, 0);
    CHECK(safety_state() == STATE_DISARMED && f_latency_frames == 0, "no laptop: stays DISARMED, no SAFE_STOP");
    CHECK(!safety_output(&sp, &st), "DISARMED: no drive output");

    /* ARM already on in the first CMD: must see ARM off first. */
    reset_all();
    run(300, true, 0, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DISARMED, "ARM held from the start: stays DISARMED (must re-arm)");
    run(100, true, 0, 0, 0);
    run(100, true, 0, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "ARM off -> on with speed 0: DRIVING");

    /* No lurch: ARM with speed or steer far from 0 does not arm. */
    reset_all();
    run(100, true, 0, 0, 0);
    run(300, true, 50, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DISARMED, "ARM with speed 50: stays DISARMED");
    run(300, true, 0, -30, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DISARMED, "ARM with steer -30: stays DISARMED");
    run(100, true, 5, -5, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "ARM with speed 5, steer -5: DRIVING");

    /* DRIVING follows the CMD; ARM released -> DISARMED + neutral. */
    to_driving();
    run(100, true, 40, -20, CMD_FLAG_ARM);
    CHECK(safety_output(&sp, &st) && sp == 40 && st == -20, "DRIVING passes speed/steer through");
    f_neutral_calls = 0;
    run(25, true, 40, -20, 0);
    CHECK(safety_state() == STATE_DISARMED && f_neutral_calls > 0, "ARM released: DISARMED, servos neutral");
    CHECK(!safety_output(&sp, &st), "after disarm: no drive output");

    /* Heartbeat loss while driving: SAFE_STOP F01 within one safety period, LATENCY sent. */
    to_driving();
    run(100, true, 40, 0, CMD_FLAG_ARM);
    uint32_t last_cmd = f_cmd_ms;
    f_neutral_calls = 0;
    uint32_t t = 0;
    while (safety_state() == STATE_DRIVING && t < 500u) { run(1, false, 0, 0, 0); t++; }
    uint32_t detect = now_ms - last_cmd;
    CHECK(safety_state() == STATE_SAFE_STOP, "heartbeat loss -> SAFE_STOP");
    CHECK(detect >= HB_TIMEOUT_MS && detect < HB_TIMEOUT_MS + SAFETY_PERIOD_MS, "detected 100..104 ms after the last CMD");
    CHECK(safety_active_fault() == FAULT_F01_HB_TIMEOUT && f_neutral_calls > 0, "F01 active, servos neutral");
    CHECK(f_latency_frames == 1 && f_last_tx_id == ID_LATENCY, "one LATENCY frame");
    uint16_t lat = get_u16_be(&f_last_tx[0]), since = get_u16_be(&f_last_tx[2]);
    CHECK(lat == (detect - HB_TIMEOUT_MS) + 12u, "stop latency = detection delay + 12 ms PWM wait");
    CHECK(since == detect + 12u, "since_cmd = last CMD -> neutral pulse");
    printf("  heartbeat loss: detected %u ms after the last CMD, stop_latency %u ms, since_cmd %u ms\n",
           (unsigned)detect, (unsigned)lat, (unsigned)since);
    { uint8_t c[4]; CHECK(fault_recent(c, 4) >= 1 && c[0] == FAULT_F01_HB_TIMEOUT, "F01 in the fault log"); }

    /* SAFE_STOP -> DISARMED only after 500 ms of heartbeat; then must re-arm. */
    run(400, true, 0, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_SAFE_STOP, "400 ms of heartbeat: still SAFE_STOP");
    run(150, true, 0, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DISARMED && safety_active_fault() == FAULT_NONE, "after 500 ms: DISARMED, fault cleared");
    run(500, true, 0, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DISARMED, "ARM still held: no automatic re-arm");
    run(60, true, 0, 0, 0);
    run(60, true, 0, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "ARM off -> on: DRIVING again");

    /* A gap of 102 ms that falls between two 5 ms safety steps is still caught. */
    to_driving();
    run(100, true, 20, 0, CMD_FLAG_ARM);
    while (now_ms % SAFETY_PERIOD_MS != 1u) run(1, true, 20, 0, CMD_FLAG_ARM);  /* line up the gap */
    cmd_arrives(20, 0, CMD_FLAG_ARM);           /* last CMD at a step boundary + 1 */
    uint32_t base = now_ms;
    while (now_ms < base + 102u) { now_ms++; if (now_ms % SAFETY_PERIOD_MS == 0u) safety_step(now_ms); }
    CHECK(safety_state() == STATE_DRIVING, "(setup) 102 ms gap not yet seen by a step");
    cmd_arrives(20, 0, CMD_FLAG_ARM);           /* CMD 102 ms late, before the next step */
    run(5, false, 0, 0, 0);
    CHECK(safety_state() == STATE_SAFE_STOP && safety_active_fault() == FAULT_F01_HB_TIMEOUT,
          "late CMD (102 ms gap between steps) -> SAFE_STOP F01");

    /* ESTOP latches from any state; CLEAR only works without ESTOP. */
    to_driving();
    run(40, true, 30, 0, CMD_FLAG_ARM | CMD_FLAG_ESTOP);
    CHECK(safety_state() == STATE_LATCHED_FAULT && safety_active_fault() == FAULT_F09_ESTOP, "ESTOP -> LATCHED_FAULT F09");
    CHECK(!safety_output(&sp, &st), "LATCHED: no drive output");
    run(300, true, 0, 0, CMD_FLAG_ESTOP | CMD_FLAG_CLEAR_FAULT);
    CHECK(safety_state() == STATE_LATCHED_FAULT, "CLEAR together with ESTOP: stays latched");
    run(1000, false, 0, 0, 0);
    CHECK(safety_state() == STATE_LATCHED_FAULT, "heartbeat loss while latched: stays latched");
    run(40, true, 0, 0, CMD_FLAG_CLEAR_FAULT);
    CHECK(safety_state() == STATE_DISARMED, "CLEAR_FAULT -> DISARMED");
    reset_all();
    run(40, true, 0, 0, CMD_FLAG_ESTOP);
    CHECK(safety_state() == STATE_LATCHED_FAULT, "ESTOP while DISARMED latches too");

    /* CRC burst: 5 bad frames in 1 s is tolerated, 6 is F02. */
    to_driving();
    f_crc_errors += 5;
    run(1500, true, 10, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "5 bad frames in 1 s: keeps driving");
    f_crc_errors += 3; run(300, true, 10, 0, CMD_FLAG_ARM);
    f_crc_errors += 3; run(10, true, 10, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_SAFE_STOP && safety_active_fault() == FAULT_F02_CRC_ERRORS, "6 bad frames in 1 s -> SAFE_STOP F02");
    run(600, true, 0, 0, 0);
    CHECK(safety_state() == STATE_SAFE_STOP, "burst still inside the 1 s window: stays SAFE_STOP");
    run(1000, true, 0, 0, 0);
    CHECK(safety_state() == STATE_DISARMED, "window clean + 500 ms heartbeat: DISARMED");

    /* Sequence gaps are logged as F03, at most once per second. */
    reset_all();
    run(100, true, 0, 0, 0);
    for (int i = 0; i < 15; i++) { f_seq_errors++; run(100, true, 0, 0, 0); }
    uint8_t codes[4];
    uint8_t n = fault_recent(codes, 4);
    int f03 = 0;
    for (uint8_t i = 0; i < n; i++) f03 += (codes[i] == FAULT_F03_SEQ_GAP);
    CHECK(n == 2 && f03 == 2, "15 gaps in 1.5 s -> F03 logged twice (rate-limited)");
    CHECK(safety_state() == STATE_DISARMED, "sequence gaps alone don't change state");

    /* Distance math: 1166 us echo = 199 mm, 1749 us = 299 mm, 10 cm = ~584 us. */
    CHECK(ultrasonic_us_to_mm(1166) == 199 && ultrasonic_us_to_mm(1749) == 299
          && ultrasonic_us_to_mm(583) == 99 && ultrasonic_us_to_mm(584) == 100
          && ultrasonic_us_to_mm(30000) == 5145, "echo us -> mm");

    /* Obstacle turn-around: < 10 cm while driving forward -> timed spin, then DRIVING. */
    to_driving();
    f_distance = 150;
    run(100, true, 40, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "obstacle at 150 mm (> 10 cm): keeps driving");
    run(40, true, 0, 20, CMD_FLAG_ARM);        /* latest CMD no longer forward before it gets close */
    f_distance = 80;
    run(100, true, 0, 20, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "obstacle at 80 mm, not moving forward: stays DRIVING");
    run(100, true, -30, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "obstacle at 80 mm, reversing: stays DRIVING");
    t = 0;
    while (safety_state() == STATE_DRIVING && t < 100u) { run(1, true, 40, -10, CMD_FLAG_ARM); t++; }
    uint32_t turn_at = now_ms;
    CHECK(safety_state() == STATE_OBSTACLE_TURN && safety_active_fault() == FAULT_F04_OBSTACLE,
          "forward with obstacle at 80 mm -> OBSTACLE_TURN F04");
    CHECK(safety_output(&sp, &st) && sp == 0 && st == TURN_STEER,
          "OBSTACLE_TURN: spins in place (speed 0, steer TURN_STEER)");
    { uint8_t c[4]; CHECK(fault_recent(c, 4) >= 1 && c[0] == FAULT_F04_OBSTACLE, "F04 in the fault log"); }
    f_distance = 1000;                         /* the spin points the sensor away */
    run(TURN_MS / 2u, true, -60, -60, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_OBSTACLE_TURN && safety_output(&sp, &st) && sp == 0 && st == TURN_STEER,
          "mid-turn: operator speed/steer ignored, a clear path doesn't end it early");
    while (safety_state() == STATE_OBSTACLE_TURN && now_ms - turn_at < TURN_MS + 100u) {
        run(1, true, 40, 0, CMD_FLAG_ARM);
    }
    uint32_t spun = now_ms - turn_at;
    CHECK(spun >= TURN_MS && spun < TURN_MS + SAFETY_PERIOD_MS, "spin lasts TURN_MS");
    CHECK(safety_state() == STATE_DRIVING && safety_active_fault() == FAULT_NONE, "after the spin: DRIVING, F04 cleared");
    run(20, true, 40, 0, CMD_FLAG_ARM);
    CHECK(safety_output(&sp, &st) && sp == 40 && st == 0, "after the spin: follows the CMD again");
    printf("  obstacle turn: spun %u ms (TURN_MS %u, steer %d)\n",
           (unsigned)spun, (unsigned)TURN_MS, TURN_STEER);

    /* Still < 10 cm after a spin (a corner) and still forward: turns again. */
    f_distance = 60;
    run(10, true, 40, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_OBSTACLE_TURN, "still < 10 cm going forward after a spin: turns again");
    f_neutral_calls = 0;
    run(25, true, 0, 0, 0);
    CHECK(safety_state() == STATE_DISARMED && f_neutral_calls > 0 && !safety_output(&sp, &st),
          "ARM released mid-turn -> DISARMED, servos neutral");

    /* Heartbeat loss and ESTOP still win during the spin. */
    to_driving();
    f_distance = 80;
    run(25, true, 40, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_OBSTACLE_TURN, "(setup) turning");
    f_neutral_calls = 0;
    run(300, false, 0, 0, 0);
    CHECK(safety_state() == STATE_SAFE_STOP && safety_active_fault() == FAULT_F01_HB_TIMEOUT
          && f_neutral_calls > 0, "heartbeat lost mid-turn -> SAFE_STOP F01, servos neutral");
    CHECK(!safety_output(&sp, &st), "SAFE_STOP: no drive output");
    to_driving();
    f_distance = 80;
    run(25, true, 40, 0, CMD_FLAG_ARM);
    run(25, true, 40, 0, CMD_FLAG_ARM | CMD_FLAG_ESTOP);
    CHECK(safety_state() == STATE_LATCHED_FAULT && safety_active_fault() == FAULT_F09_ESTOP,
          "ESTOP mid-turn -> LATCHED_FAULT F09");
    CHECK(!safety_output(&sp, &st), "LATCHED: no drive output");

    /* Watchdog-reset boot: LATCHED_FAULT F05 at the first step, even with a
     * healthy link and ARM held; it stays there until CLEAR_FAULT. */
    reset_all();
    fault_log(FAULT_F01_HB_TIMEOUT, 500u);   /* an entry from before the reset */
    safety_init(now_ms, true);
    run(5, false, 0, 0, 0);
    CHECK(safety_state() == STATE_LATCHED_FAULT && safety_active_fault() == FAULT_F05_WATCHDOG_RESET,
          "watchdog reset boot -> LATCHED_FAULT F05");
    n = fault_recent(codes, 4);
    CHECK(n == 2 && codes[0] == FAULT_F05_WATCHDOG_RESET && codes[1] == FAULT_F01_HB_TIMEOUT,
          "F05 logged on top of the entries from before the reset");
    run(500, true, 0, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_LATCHED_FAULT && !safety_output(&sp, &st),
          "after a watchdog reset, ARM does not drive");
    run(100, true, 0, 0, 0);
    CHECK(safety_state() == STATE_LATCHED_FAULT, "heartbeat alone does not clear F05");
    run(50, true, 0, 0, CMD_FLAG_CLEAR_FAULT);
    CHECK(safety_state() == STATE_DISARMED, "CLEAR_FAULT -> DISARMED");
    run(100, true, 0, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "then a fresh ARM drives");

    /* No reading never starts a turn. */
    to_driving();
    run(200, true, 40, 0, CMD_FLAG_ARM);
    CHECK(safety_state() == STATE_DRIVING, "no reading while driving: keeps driving");

    /* Fault log order: newest first, 16 entries max. */
    fault_clear();
    for (uint8_t i = 1; i <= 20; i++) fault_log(i, i);
    n = fault_recent(codes, 4);
    CHECK(n == 4 && codes[0] == 20 && codes[1] == 19 && codes[3] == 17, "fault_recent newest first");
    CHECK(fault_init(), "fault_init keeps an intact log (as after a reset)");

    if (failures) {
        printf("test_safety: %d FAILED\n", failures);
        return 1;
    }
    printf("test_safety: all passed\n");
    return 0;
}
