"""Step 3 check: the rover's safety state machine, over the real serial link.

Only "dead-band" commands are used (speed -1 = 3 us from the stop pulse; reverse,
so an object in front of the ultrasonic sensor can't change the result), so the
wheels shouldn't visibly turn even with the servo pack on. Keep the robot on a
box anyway.

    .venv/bin/python tools/safety_check.py [--port /dev/cu.usbmodem...] [--loss-runs 20]

Checks: no-lurch arming, ARM release, heartbeat loss -> SAFE_STOP + F01 +
LATENCY (repeated, min/mean/max), must re-arm after recovery, E-STOP latch and
clear, CRC burst -> F02, sequence gap -> F03.
"""
import argparse
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import protocol as P  # noqa: E402
from rover_link import RoverLink  # noqa: E402

ARM = P.FLAG_ARM
results = []


def report(ok: bool, what: str) -> bool:
    results.append(ok)
    print("PASS" if ok else "FAIL", "-", what)
    return ok


def state(link: RoverLink) -> str:
    return link.status["state_name"] if link.status else "none"


def wait_for(cond, timeout: float) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return cond()


def wait_state(link: RoverLink, name: str, timeout: float) -> bool:
    return wait_for(lambda: state(link) == name, timeout)


def faults(link: RoverLink):
    link.faults = None
    link.request_faults()
    wait_for(lambda: link.faults is not None, 0.5)
    return link.faults or []


def disarm_and_wait(link: RoverLink) -> None:
    link.heartbeat = True
    link.set_cmd(0, 0, 0)
    wait_for(lambda: state(link) == "DISARMED", 3.0)


def arm(link: RoverLink) -> bool:
    link.set_cmd(0, 0, 0)
    time.sleep(0.1)
    link.set_cmd(0, 0, ARM)
    return wait_state(link, "DRIVING", 0.5)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--loss-runs", type=int, default=20)
    args = ap.parse_args()

    link = RoverLink(args.port)
    try:
        time.sleep(0.6)
        report(link.status is not None, "STATUS arriving (port %s)" % link.port)
        if link.status is None:
            return 1
        st = link.status["state_name"]
        if st == "LATCHED_FAULT":
            link.set_cmd(0, 0, P.FLAG_CLEAR_FAULT)
            time.sleep(0.2)
        disarm_and_wait(link)
        report(state(link) == "DISARMED", "rover DISARMED with heartbeat, ARM off (was %s)" % st)

        # No lurch: ARM while speed/steer are commanded does nothing.
        link.set_cmd(6, 0, ARM)
        time.sleep(0.4)
        s = link.servo
        report(state(link) == "DISARMED" and s["pulse_l"] == s["neutral_l"] and s["pulse_r"] == s["neutral_r"],
               "ARM with speed 6: stays DISARMED, wheels at stop pulse")
        link.set_cmd(0, 6, ARM)
        time.sleep(0.3)
        report(state(link) == "DISARMED", "ARM with steer 6: stays DISARMED")

        # Arm properly and drive inside the dead band.
        link.set_cmd(0, 0, ARM)
        report(wait_state(link, "DRIVING", 0.3), "ARM with speed 0: DRIVING")
        link.set_cmd(-1, 0, ARM)
        time.sleep(0.3)
        s = link.servo
        dl, dr = s["pulse_l"] - s["neutral_l"], s["pulse_r"] - s["neutral_r"]
        report(abs(dl) == 3 and abs(dr) == 3, "DRIVING speed -1 -> pulses move 3 us (L %+d, R %+d)" % (dl, dr))
        link.set_cmd(-1, 0, 0)
        ok = wait_state(link, "DISARMED", 0.3)
        time.sleep(0.15)
        s = link.servo
        report(ok and s["pulse_l"] == s["neutral_l"] and s["pulse_r"] == s["neutral_r"],
               "ARM released: DISARMED, wheels at stop pulse")

        # Heartbeat loss, repeated.
        lat, since, bad = [], [], 0
        for run in range(args.loss_runs):
            if not arm(link):
                bad += 1
                disarm_and_wait(link)
                continue
            link.set_cmd(-1, 0, ARM)
            time.sleep(0.15)
            n_lat = len(link.latencies)
            link.heartbeat = False
            got = wait_for(lambda: len(link.latencies) > n_lat and state(link) == "SAFE_STOP", 1.0)
            if not got:
                bad += 1
            else:
                l = link.latencies[-1][1]
                lat.append(l["stop_latency_ms"])
                since.append(l["since_cmd_ms"])
                if link.status["fault_name"] != P.FAULT_NAMES[1]:
                    bad += 1
            if run == 0:
                # Recovery with ARM still held: back to DISARMED after 500 ms, and NOT driving.
                link.heartbeat = True
                t0 = time.monotonic()
                ok = wait_state(link, "DISARMED", 2.0)
                took = time.monotonic() - t0
                time.sleep(0.6)
                report(ok and 0.45 < took < 0.9 and state(link) == "DISARMED",
                       "heartbeat back: DISARMED after %.0f ms (expect ~500-600), no auto re-arm with ARM held" % (took * 1000))
                report(faults(link)[:1] == [1], "fault log newest = F01 HB_TIMEOUT")
            disarm_and_wait(link)
        report(bad == 0 and len(lat) == args.loss_runs,
               "heartbeat loss x%d -> SAFE_STOP + F01 + LATENCY every time (%d bad)" % (args.loss_runs, bad))
        if lat:
            report(max(lat) < 100, "stop latency < 100 ms: min %d / mean %.1f / max %d ms (deadline -> neutral pulse)"
                   % (min(lat), statistics.mean(lat), max(lat)))
            print("     last CMD -> neutral pulse: min %d / mean %.1f / max %d ms (includes the 100 ms timeout)"
                  % (min(since), statistics.mean(since), max(since)))

        # E-STOP latch and clear.
        arm(link)
        link.set_cmd(0, 0, ARM | P.FLAG_ESTOP)
        report(wait_state(link, "LATCHED_FAULT", 0.3) and link.status["fault"] == 9, "E-STOP -> LATCHED_FAULT F09")
        link.set_cmd(0, 0, P.FLAG_ESTOP | P.FLAG_CLEAR_FAULT)
        time.sleep(0.3)
        report(state(link) == "LATCHED_FAULT", "CLEAR while ESTOP still sent: stays latched")
        link.set_cmd(0, 0, 0)
        time.sleep(1.0)
        report(state(link) == "LATCHED_FAULT", "ESTOP released, no CLEAR: stays latched")
        link.set_cmd(0, 0, P.FLAG_CLEAR_FAULT)
        report(wait_state(link, "DISARMED", 0.3), "CLEAR_FAULT -> DISARMED")
        link.set_cmd(0, 0, 0)

        # CRC burst -> F02.
        arm(link)
        time.sleep(1.2)                      # let the rover's 1 s CRC window clear
        crc0 = link.status["crc_errors"]
        for _ in range(10):
            link.send_corrupt_cmd()
            time.sleep(0.01)
        ok = wait_state(link, "SAFE_STOP", 0.5)
        time.sleep(0.15)
        report(ok and link.status["fault"] == 2, "10 bad CRCs in 0.1 s -> SAFE_STOP F02")
        report(link.status["crc_errors"] - crc0 == 10, "rover crc_errors +%d (expect +10)" % (link.status["crc_errors"] - crc0))
        link.set_cmd(0, 0, 0)
        report(wait_state(link, "DISARMED", 3.0), "recovers to DISARMED once the 1 s window is clean")

        # Sequence gap -> F03 logged, no state change.
        time.sleep(1.1)                      # F03 is logged at most once per second
        seq0 = link.status["seq_errors"]
        link.skip_seq(5)
        time.sleep(0.3)
        report(link.status["seq_errors"] - seq0 == 1, "SEQ jump of 5 -> seq_errors +1")
        report(faults(link)[:1] == [3] and state(link) == "DISARMED", "F03 SEQ_GAP logged, still DISARMED")
    finally:
        link.close()
    print("ALL PASS" if all(results) else "SOME FAILED (%d)" % results.count(False))
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
