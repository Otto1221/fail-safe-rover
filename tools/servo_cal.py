"""Step 2: wheel servo spin test and stop-point (neutral) calibration.

Wheels OFF the ground (robot on a box). Turn the servo pack ON only after the
board is running the step 2 firmware.

Interactive (in a Terminal window):
    cd ~/mcuxpresso/3140-final-project
    .venv/bin/python tools/servo_cal.py

Non-interactive narrated spin test:
    .venv/bin/python tools/servo_cal.py --sequence

The tool only sends what you ask for; the board decides. If this program stops
(Ctrl-C, crash, cable pulled) the board stops both wheels within ~0.1 s on its own.
"""
import argparse
import os
import select
import sys
import termios
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import protocol as P  # noqa: E402
from rover_link import RoverLink  # noqa: E402

SPEED = 30          # test speed, % of SERVO_SPAN_US (30 -> +-90 us from the stop pulse)
MOVE_SECONDS = 2.0
STEP_US = 5         # stop-point trim per key press

MOVES = {
    "f": ("both wheels FORWARD", SPEED, 0),
    "b": ("both wheels BACKWARD", -SPEED, 0),
    "l": ("spin LEFT in place", 0, -SPEED),
    "r": ("spin RIGHT in place", 0, SPEED),
    "1": ("LEFT wheel only, FORWARD", SPEED // 2, SPEED // 2),
    "2": ("LEFT wheel only, BACKWARD", -(SPEED // 2), -(SPEED // 2)),
    "9": ("RIGHT wheel only, FORWARD", SPEED // 2, -(SPEED // 2)),
    "0": ("RIGHT wheel only, BACKWARD", -(SPEED // 2), SPEED // 2),
}
SEQUENCE = ["1", "2", "9", "0", "f", "b", "r", "l"]

HELP = """Keys:
  t        spin test sequence (narrated)
  f / b    both wheels forward / backward (2 s)
  l / r    spin left / right in place (2 s)
  1 / 2    LEFT wheel only forward / backward (2 s)
  9 / 0    RIGHT wheel only forward / backward (2 s)
  a / z    LEFT  stop point +5 / -5 us   (use when the left wheel creeps at rest)
  k / m    RIGHT stop point +5 / -5 us
  space    stop now
  q        quit and print the values for config.h
"""


def pulses(link: RoverLink) -> str:
    s = link.servo
    if s is None:
        return "no SERVO_ECHO yet (is step 2 flashed?)"
    return "L pulse %4d us (stop %4d)   R pulse %4d us (stop %4d)" % (
        s["pulse_l"], s["neutral_l"], s["pulse_r"], s["neutral_r"])


def run_move(link: RoverLink, key: str, seconds: float = MOVE_SECONDS) -> None:
    what, speed, steer = MOVES[key]
    print("\n>>> %s for %.0f s  (speed %d, steer %d)" % (what, seconds, speed, steer))
    link.set_cmd(speed, steer)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        time.sleep(0.25)
    print("    %s" % pulses(link))
    link.set_cmd(0, 0)
    time.sleep(1.0)


def run_sequence(link: RoverLink) -> None:
    print("\nSpin test. Watch each wheel and note which way it turns.")
    print("Wheels should be STILL now (stop pulse):", pulses(link))
    time.sleep(3)
    for key in SEQUENCE:
        run_move(link, key)
    print("\nDone. If a wheel turned only part of a turn and then stopped while the")
    print("step was still running, that servo is positional, not continuous rotation.")


def print_config(link: RoverLink) -> None:
    s = link.servo
    if s:
        print("\nPut these in source/common/config.h (then rebuild + flash):")
        print("#define SERVO_L_NEUTRAL_US     %du" % s["neutral_l"])
        print("#define SERVO_R_NEUTRAL_US     %du" % s["neutral_r"])


def interactive(link: RoverLink) -> None:
    print(HELP)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    move_end = 0.0
    doing = "stopped"
    try:
        last_print = 0.0
        while True:
            now = time.monotonic()
            if move_end and now >= move_end:
                link.set_cmd(0, 0)
                move_end = 0.0
                doing = "stopped"
            if now - last_print > 0.25:
                last_print = now
                age = link.link_age()
                link_txt = "link ok" if age < 0.5 else "NO STATUS FROM BOARD"
                sys.stdout.write("\r%s | %s | %-26s" % (pulses(link), link_txt, doing))
                sys.stdout.flush()
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if not ready:
                continue
            ch = sys.stdin.read(1).lower()
            if ch == "q":
                break
            if ch == " ":
                link.set_cmd(0, 0)
                move_end, doing = 0.0, "stopped"
            elif ch in MOVES:
                what, speed, steer = MOVES[ch]
                link.set_cmd(speed, steer)
                move_end, doing = time.monotonic() + MOVE_SECONDS, what
            elif ch in "azkm" and link.servo:
                side = 0 if ch in "az" else 1
                key = "neutral_l" if side == 0 else "neutral_r"
                new = link.servo[key] + (STEP_US if ch in "ak" else -STEP_US)
                link.set_neutral(side, new)
                print("\n%s stop point -> %d us" % ("LEFT" if side == 0 else "RIGHT", new))
            elif ch == "t":
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
                run_sequence(link)
                tty.setcbreak(fd)
            elif ch in "h?":
                print("\n" + HELP)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        link.set_cmd(0, 0)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--sequence", action="store_true", help="run the narrated spin test and exit")
    args = ap.parse_args()

    link = RoverLink(args.port)
    print("port:", link.port)
    time.sleep(0.5)                      # heartbeat with ARM off first: the rover needs ARM off -> on
    if link.link_age() > 1.0:
        print("No STATUS from the board. Is the firmware flashed and the SDA cable in?")
    # From step 3 the rover only moves the wheels in DRIVING: hold ARM (speed 0
    # when idle). Every move still goes through the rover's safety checks.
    link.set_cmd(0, 0, P.FLAG_ARM)
    time.sleep(0.2)
    if link.status and link.status["state_name"] not in ("DRIVING", "DISARMED"):
        print("Rover state is %s (%s): moves won't work until it's cleared."
              % (link.status["state_name"], link.status["fault_name"]))
    try:
        if args.sequence:
            run_sequence(link)
        else:
            interactive(link)
        print_config(link)
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
