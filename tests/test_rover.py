"""On-board tests: the laptop injects the fault,
the rover has to detect it and react. See conftest.py for how to run them.

Tests 1-5 use only speed 0 or -1 (3 us from the stop pulse, and backwards so the
distance sensor can't interfere), so the wheels don't visibly move. Test 6 drives
the wheels: put the rover on a box first.
"""
import statistics
import time

import pytest

import protocol as P
from conftest import arm, fault, fault_log, state, wait_for, wheels_stopped

F01, F02, F03, F04, F05 = 1, 2, 3, 4, 5


def test_1_link(rover, record):
    """1. Link: STATUS arrives at 10 Hz, 0 CRC errors over 10 s"""
    n0 = rover.n_status
    crc_rover0 = rover.status["crc_errors"]
    crc_laptop0 = rover.parser.crc_errors
    worst = 0.0
    end = time.monotonic() + 10.0
    while time.monotonic() < end:
        worst = max(worst, rover.link_age())
        time.sleep(0.01)
    n = rover.n_status - n0
    crc_rover = rover.status["crc_errors"] - crc_rover0
    crc_laptop = rover.parser.crc_errors - crc_laptop0
    record("%d STATUS in 10 s, longest gap %d ms (laptop clock); CRC errors: rover %d, laptop %d"
           % (n, worst * 1000, crc_rover, crc_laptop))
    assert n >= 95, "STATUS rate too low: %d in 10 s" % n
    assert worst < 0.25, "STATUS gap of %d ms" % (worst * 1000)
    assert crc_rover == 0 and crc_laptop == 0, "CRC errors: rover %d, laptop %d" % (crc_rover, crc_laptop)


def test_2_heartbeat_loss(rover, record, request):
    """2. Heartbeat loss (laptop stops sending CMD while driving): SAFE_STOP, F01, neutral PWM < 100 ms after the deadline"""
    runs = request.config.getoption("--loss-runs")
    lat, since, problems = [], [], []
    for run in range(runs):
        if not arm(rover, speed=-1):
            problems.append("run %d: could not arm (%s)" % (run + 1, state(rover)))
            rover.set_cmd(0, 0, 0)
            wait_for(lambda: state(rover) == "DISARMED", 3.0)
            continue
        time.sleep(0.15)
        n_lat = len(rover.latencies)
        rover.heartbeat = False                       # the "cable pulled" moment
        got = wait_for(lambda: len(rover.latencies) > n_lat and state(rover) == "SAFE_STOP", 1.0)
        time.sleep(0.15)                              # one more SERVO_ECHO
        if not got:
            problems.append("run %d: no SAFE_STOP/LATENCY (%s)" % (run + 1, state(rover)))
        else:
            l = rover.latencies[-1][1]
            lat.append(l["stop_latency_ms"])
            since.append(l["since_cmd_ms"])
            if fault(rover) != F01:
                problems.append("run %d: fault %d, not F01" % (run + 1, fault(rover)))
            if not wheels_stopped(rover):
                problems.append("run %d: wheels not at the stop pulse" % (run + 1))
        rover.heartbeat = True
        rover.set_cmd(0, 0, 0)
        if not wait_for(lambda: state(rover) == "DISARMED", 3.0):
            problems.append("run %d: did not recover to DISARMED" % (run + 1))
    if lat:
        record("%d/%d runs stopped; deadline -> stop pulse: min %d / mean %.1f / max %d ms; "
               "last CMD -> stop pulse: min %d / mean %.1f / max %d ms (includes the 100 ms timeout)"
               % (len(lat), runs, min(lat), statistics.mean(lat), max(lat),
                  min(since), statistics.mean(since), max(since)))
    assert not problems, "; ".join(problems[:3])
    assert max(lat) < 100, "stop latency %d ms" % max(lat)


def test_3_bad_crc(rover, record):
    """3. Bad CRC: corrupted frames are counted and never acted on; a burst (>5 in 1 s) stops the rover (F02)"""
    time.sleep(1.2)                                   # the rover's 1 s CRC window starts clean
    crc0 = rover.status["crc_errors"]
    states = set()
    for _ in range(10):                               # 10 corrupted E-STOP+ARM frames, 0.3 s apart
        rover.send_corrupt_cmd(speed=50, steer=0, flags=P.FLAG_ESTOP | P.FLAG_ARM)
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            states.add(state(rover))
            time.sleep(0.005)
    time.sleep(0.15)
    spaced = rover.status["crc_errors"] - crc0
    acted = states - {"DISARMED"}

    time.sleep(1.2)
    assert arm(rover, speed=0), "rover must be DRIVING before the CRC burst"
    crc1 = rover.status["crc_errors"]
    for _ in range(10):                               # burst: 10 in 0.1 s
        rover.send_corrupt_cmd()
        time.sleep(0.01)
    stopped = wait_for(lambda: state(rover) == "SAFE_STOP", 0.5)
    time.sleep(0.15)
    burst_fault = fault(rover)
    burst = rover.status["crc_errors"] - crc1
    rover.set_cmd(0, 0, 0)
    t0 = time.monotonic()
    recovered = wait_for(lambda: state(rover) == "DISARMED", 3.0)
    took = time.monotonic() - t0
    record("10 corrupted E-STOP frames 0.3 s apart: crc_errors +%d, states seen %s; "
           "10 in 0.1 s while driving: crc_errors +%d, %s F%02d, back to DISARMED after %.1f s (laptop clock)"
           % (spaced, "/".join(sorted(states)), burst, "SAFE_STOP" if stopped else "no stop",
              burst_fault, took))
    assert spaced == 10, "rover counted %d of 10 bad frames" % spaced
    assert not acted, "rover acted on corrupted frames: %s" % acted
    assert stopped and burst_fault == F02, "burst: state %s, fault %d" % (state(rover), burst_fault)
    assert burst == 10
    assert recovered


def test_4_sequence_gap(rover, record):
    """4. Sequence gap: SEQ jumps by 5, rover counts it and logs F03"""
    time.sleep(1.1)                                   # F03 is logged at most once per second
    seq0 = rover.status["seq_errors"]
    rover.skip_seq(5)
    time.sleep(0.3)
    d = rover.status["seq_errors"] - seq0
    log = fault_log(rover)
    record("seq_errors +%d, fault log newest first %s, state %s" % (d, log, state(rover)))
    assert d == 1
    assert log[:1] == [F03]
    assert state(rover) == "DISARMED"


def test_5_watchdog(rover, record):
    """5. Watchdog: INJ_HANG while driving -> COP reset -> boots into LATCHED_FAULT with F05"""
    silences, problems = [], []
    for run in range(3):
        if run:
            rover.set_cmd(0, 0, P.FLAG_CLEAR_FAULT)
            wait_for(lambda: state(rover) == "DISARMED", 1.0)
            rover.set_cmd(0, 0, 0)
        if not arm(rover, speed=-1):
            problems.append("run %d: could not arm" % (run + 1))
            continue
        time.sleep(0.2)
        n_before, last_before = rover.n_status, rover.status_time
        rover.inj_hang()
        if not wait_for(lambda: rover.link_age() > 0.25, 1.0):
            problems.append("run %d: rover kept answering after INJ_HANG" % (run + 1))
        if not wait_for(lambda: rover.n_status > n_before and rover.link_age() < 0.05, 3.0):
            problems.append("run %d: rover did not come back" % (run + 1))
            continue
        silences.append((rover.status_time - last_before) * 1000)
        if not wait_for(lambda: state(rover) == "LATCHED_FAULT" and fault(rover) == F05, 1.0):
            problems.append("run %d: came back as %s F%02d" % (run + 1, state(rover), fault(rover)))
        time.sleep(0.5)                               # ARM is still being sent
        if state(rover) != "LATCHED_FAULT":
            problems.append("run %d: left LATCHED_FAULT without CLEAR" % (run + 1))
        if not wheels_stopped(rover):
            problems.append("run %d: wheels not at the stop pulse after the reset" % (run + 1))
        if fault_log(rover)[:1] != [F05]:
            problems.append("run %d: newest logged fault is not F05" % (run + 1))
    rover.set_cmd(0, 0, P.FLAG_CLEAR_FAULT)
    cleared = wait_for(lambda: state(rover) == "DISARMED", 1.0)
    rover.set_cmd(0, 0, 0)
    if silences:
        record("%d runs: silent (hang + 256 ms COP + reboot + first STATUS) min %d / mean %d / max %d ms "
               "(laptop clock); each time LATCHED_FAULT F05, ARM ignored, wheels at stop, F05 newest in log; "
               "CLEAR -> DISARMED"
               % (len(silences), min(silences), statistics.mean(silences), max(silences)))
    assert not problems, "; ".join(problems[:3])
    assert cleared, "CLEAR_FAULT did not leave LATCHED_FAULT"


def test_6_obstacle_turn(rover, record, request, capsys):
    """6. Obstacle (manual): driving forward, hand < 10 cm in front -> F04, spin ~180 degrees, back to DRIVING"""
    if not request.config.getoption("--manual"):
        pytest.skip("manual test: run with --manual (rover on a box, servo pack on)")
    with capsys.disabled():
        print("\n\n  TEST 6: rover on a box, servo pack ON. It now drives forward at speed 30.")
        print("  Hold your hand < 10 cm in front of the sensor (within 30 s),")
        print("  then take it away once the wheels start spinning the other way.\n")
    assert arm(rover, speed=30), "could not arm"
    saw = wait_for(lambda: state(rover) == "OBSTACLE_TURN", 30.0)
    t0 = time.monotonic()
    dist = rover.status["distance_mm"] if rover.status else None   # None = no reading
    log = fault_log(rover) if saw else []
    time.sleep(0.3)
    s = rover.servo
    spinning = s is not None and s["pulse_l"] != s["neutral_l"] and s["pulse_r"] != s["neutral_r"]
    back = saw and wait_for(lambda: state(rover) == "DRIVING", 6.0)
    took = time.monotonic() - t0
    rover.set_cmd(0, 0, 0)
    if saw:
        record("OBSTACLE_TURN at %s mm, F04 logged %s, spun %.1f s (laptop clock; TURN_MS 3000), then %s"
               % (dist, "yes" if log[:1] == [F04] else "NO %s" % log, took, "DRIVING" if back else state(rover)))
    assert saw, "no OBSTACLE_TURN within 30 s"
    assert log[:1] == [F04]
    assert spinning, "wheels not turning during OBSTACLE_TURN"
    assert back and 2.5 < took < 4.0, "turn took %.1f s" % took
