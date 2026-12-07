"""pytest setup for the on-board tests.

    .venv/bin/python -m pytest tests -v                 # tests 1-5 (wheels stay still)
    .venv/bin/python -m pytest tests -v --manual        # + test 6, needs a hand and moving wheels

Options: --port /dev/cu.usbmodem...  (default: the first OpenSDA port)
         --loss-runs N               heartbeat-loss repeats in test 2 (default 20)
         --manual                    also run test 6 (obstacle turn)

A full run rewrites tests/results.md with one row per test, for the website
(a run with -k, or one test by name, leaves it alone).
"""
import datetime
import os
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
import protocol as P  # noqa: E402
from rover_link import RoverLink  # noqa: E402

RESULTS_MD = os.path.join(HERE, "results.md")
_rows = {}          # nodeid -> (title, outcome, measured, failure)
_port = [None]
_partial = [False]   # some tests were deselected (-k): don't rewrite results.md


def pytest_addoption(parser):
    parser.addoption("--port", default=None, help="rover serial port (default: first OpenSDA port)")
    parser.addoption("--loss-runs", type=int, default=20, help="heartbeat-loss repeats in test 2")
    parser.addoption("--manual", action="store_true",
                     help="also run test 6 (obstacle turn): needs a person and moving wheels")


# ---- helpers shared by the tests ---------------------------------------------
def state(link):
    return link.status["state_name"] if link.status else "none"


def fault(link):
    return link.status["fault"] if link.status else -1


def wait_for(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return cond()


def fault_log(link):
    """The rover's fault log, newest first ([] if it didn't answer)."""
    link.faults = None
    link.request_faults()
    wait_for(lambda: link.faults is not None, 0.5)
    return link.faults or []


def to_disarmed(link):
    """Any state -> DISARMED, heartbeat on, ARM off (clears a latched fault)."""
    link.heartbeat = True
    link.set_cmd(0, 0, 0)
    wait_for(lambda: link.status is not None, 1.0)
    if state(link) == "LATCHED_FAULT":
        link.set_cmd(0, 0, P.FLAG_CLEAR_FAULT)
        time.sleep(0.3)
        link.set_cmd(0, 0, 0)
    return wait_for(lambda: state(link) == "DISARMED", 3.0)


def arm(link, speed=0):
    """DISARMED -> DRIVING (ARM off, then on with speed 0), then set speed."""
    link.set_cmd(0, 0, 0)
    time.sleep(0.1)
    link.set_cmd(0, 0, P.FLAG_ARM)
    ok = wait_for(lambda: state(link) == "DRIVING", 0.5)
    link.set_cmd(speed, 0, P.FLAG_ARM)
    return ok


def wheels_stopped(link):
    s = link.servo
    return s is not None and s["pulse_l"] == s["neutral_l"] and s["pulse_r"] == s["neutral_r"]


# ---- fixtures -----------------------------------------------------------------
@pytest.fixture(scope="session")
def link(request):
    l = RoverLink(request.config.getoption("--port"))
    _port[0] = l.port
    if not wait_for(lambda: l.status is not None, 2.0):
        l.close()
        pytest.exit("no STATUS from the rover on %s: is it flashed and plugged in?" % l.port)
    yield l
    l.heartbeat = True
    l.set_cmd(0, 0, 0)
    time.sleep(0.1)
    l.close()


@pytest.fixture
def rover(link):
    """Each test starts with the rover DISARMED, heartbeat on, ARM off."""
    assert to_disarmed(link), "could not get the rover to DISARMED (state %s)" % state(link)
    yield link
    link.heartbeat = True
    link.set_cmd(0, 0, 0)
    wait_for(lambda: state(link) in ("DISARMED", "LATCHED_FAULT"), 1.0)


@pytest.fixture
def record(request):
    """record("what was measured") -> the 'Measured' column of results.md."""
    def _record(text):
        request.node.user_properties.append(("measured", text))
    return _record


# ---- results.md ---------------------------------------------------------------
def pytest_deselected(items):
    if items:
        _partial[0] = True


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    doc = getattr(item.function, "__doc__", None) or item.name
    rep.test_title = doc.strip().splitlines()[0]


def pytest_runtest_logreport(report):
    if report.when == "call" or (report.when == "setup" and not report.passed):
        measured = "; ".join(v for k, v in report.user_properties if k == "measured")
        failure = ""
        if report.failed:
            crash = getattr(report.longrepr, "reprcrash", None)
            failure = crash.message.splitlines()[0] if crash else str(report.longrepr).splitlines()[-1]
        elif report.skipped:
            failure = report.longrepr[2] if isinstance(report.longrepr, tuple) else ""
        _rows[report.nodeid] = (getattr(report, "test_title", report.nodeid), report.outcome, measured, failure)


def _firmware_rev():
    try:
        return subprocess.check_output(["git", "-C", HERE, "describe", "--always", "--dirty"],
                                       text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return "?"


def pytest_sessionfinish(session, exitstatus):
    if not _rows or _partial[0] or len(_rows) < session.testscollected:
        print("\n(partial run: tests/results.md not rewritten)")
        return
    word = {"passed": "PASS", "failed": "**FAIL**", "skipped": "skipped"}
    lines = [
        "# On-board test results",
        "",
        "Run %s on the FRDM-KL46Z over USB serial (%s), code %s." % (
            datetime.datetime.now().strftime("%Y-%m-%d %H:%M"), _port[0] or "?", _firmware_rev()),
        "Generated by `tests/test_rover.py`. Manual obstacle test %s." % (
            "enabled" if session.config.getoption("--manual") else "disabled"),
        "All timings are measured on the board (ms timestamps) unless they say laptop.",
        "",
        "| Test | Result | Measured |",
        "|---|---|---|",
    ]
    for title, outcome, measured, failure in _rows.values():
        text = measured
        if failure:
            text = (text + "; " if text else "") + failure
        lines.append("| %s | %s | %s |" % (title, word.get(outcome, outcome), text.replace("|", "/")))
    with open(RESULTS_MD, "w") as f:
        f.write("\n".join(lines) + "\n")
