"""Step 5 check: the rover's COP watchdog, over the real serial link.

Uses only speed 0, so the wheels stay still. The servo pack can be on or off.

    .venv/bin/python tools/watchdog_check.py [--port /dev/cu.usbmodem...] [--runs 3]

Checks:
  1. normal running: 5 s with no reset (STATUS keeps coming, never a gap > 0.25 s)
  2. INJ_HANG: the rover goes silent (its code is stuck), then the watchdog
     resets it and it comes back in LATCHED_FAULT with F05. Prints how long
     it was silent.
  3. the fault log's newest entry is F05
  4. ARM does not drive while latched
  5. CLEAR_FAULT -> DISARMED, then a fresh ARM -> DRIVING (speed 0)
Steps 2-5 repeat --runs times.
"""
import argparse
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import protocol as P  # noqa: E402
from rover_link import RoverLink  # noqa: E402

F05 = 5        # FAULT_F05_WATCHDOG_RESET
results = []


def report(ok: bool, what: str) -> bool:
    results.append(ok)
    print("PASS" if ok else "FAIL", "-", what)
    return ok


def state(link: RoverLink) -> str:
    return link.status["state_name"] if link.status else "none"


def fault(link: RoverLink) -> int:
    return link.status["fault"] if link.status else -1


def wait_for(cond, timeout: float) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return cond()


def fault_log(link: RoverLink):
    link.faults = None
    link.request_faults()
    wait_for(lambda: link.faults is not None, 0.5)
    return link.faults or []


def to_disarmed(link: RoverLink) -> bool:
    """From any state to DISARMED with ARM off (clears a latched fault)."""
    link.set_cmd(0, 0, 0)
    if state(link) == "LATCHED_FAULT":
        link.set_cmd(0, 0, P.FLAG_CLEAR_FAULT)
        time.sleep(0.3)
        link.set_cmd(0, 0, 0)
    return wait_for(lambda: state(link) == "DISARMED", 3.0)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--runs", type=int, default=3)
    args = ap.parse_args()

    link = RoverLink(args.port)
    silences = []
    try:
        time.sleep(0.6)
        if not report(link.status is not None, "STATUS arriving (port %s)" % link.port):
            return 1
        report(to_disarmed(link), "rover DISARMED to start (state %s)" % state(link))

        # 1. No reset while running normally.
        worst, start_pings = 0.0, (link.ultra or {}).get("pings", 0)
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            worst = max(worst, link.link_age())
            time.sleep(0.01)
        pings = (link.ultra or {}).get("pings", 0)
        report(worst < 0.25 and state(link) == "DISARMED" and pings >= start_pings,
               "5 s of normal running: no reset (longest STATUS gap %d ms, pings %d -> %d)"
               % (worst * 1000, start_pings, pings))

        for run in range(1, args.runs + 1):
            print("--- run %d of %d" % (run, args.runs))
            to_disarmed(link)

            # 2. Hang the rover's code.
            n_before = link.n_status
            last_before = link.status_time
            link.inj_hang()
            went_silent = wait_for(lambda: link.link_age() > 0.25, 1.0)
            report(went_silent, "INJ_HANG: the rover stops sending STATUS (its code is stuck)")
            came_back = wait_for(lambda: link.n_status > n_before and link.link_age() < 0.05, 3.0)
            silent = link.status_time - last_before
            if report(came_back, "it comes back on its own (silent for %d ms)" % (silent * 1000)):
                silences.append(silent)
            report(wait_for(lambda: state(link) == "LATCHED_FAULT" and fault(link) == F05, 1.0),
                   "boots into LATCHED_FAULT with F05 (state %s, fault %s)"
                   % (state(link), link.status["fault_name"] if link.status else "-"))

            # 3. Fault log.
            log = fault_log(link)
            report(bool(log) and log[0] == F05, "fault log newest first: %s" % (log,))

            # 4. Latched: ARM is ignored.
            link.set_cmd(0, 0, P.FLAG_ARM)
            time.sleep(0.5)
            report(state(link) == "LATCHED_FAULT", "ARM while latched: still LATCHED_FAULT (%s)" % state(link))
            link.set_cmd(0, 0, 0)
            time.sleep(0.1)

            # 5. Clear, re-arm.
            link.set_cmd(0, 0, P.FLAG_CLEAR_FAULT)
            ok = wait_for(lambda: state(link) == "DISARMED", 1.0)
            link.set_cmd(0, 0, 0)
            report(ok, "CLEAR_FAULT -> DISARMED")
            time.sleep(0.1)
            link.set_cmd(0, 0, P.FLAG_ARM)
            report(wait_for(lambda: state(link) == "DRIVING", 0.5), "fresh ARM -> DRIVING (speed 0)")
            link.set_cmd(0, 0, 0)
            wait_for(lambda: state(link) == "DISARMED", 0.5)
    finally:
        link.set_cmd(0, 0, 0)
        time.sleep(0.1)
        link.close()

    if silences:
        ms = [s * 1000 for s in silences]
        print("silent during hang + reset + boot: min %d / mean %d / max %d ms over %d runs"
              % (min(ms), statistics.mean(ms), max(ms), len(ms)))
    passed = sum(results)
    print("%d/%d passed" % (passed, len(results)))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
