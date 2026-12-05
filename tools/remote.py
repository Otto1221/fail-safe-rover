"""Step 3: drive the rover from the laptop.

    cd ~/mcuxpresso/3140-final-project
    .venv/bin/python tools/remote.py

Keys (click the window first so it has keyboard focus):
    arrow keys   hold to drive: up/down = forward/back, left/right = turn
                 (left/right alone spins in place). Let go = speed 0.
    A            ARM on/off. The rover arms only if no arrow is held.
    space        E-STOP: rover latches (LATCHED_FAULT, F09) until C.
    C            clear the e-stop / latched fault (then press A again).
    H            pause / resume the heartbeat (simulates link loss -> SAFE_STOP).
    F            read the rover's fault log (newest first).
    W            watchdog test: the rover's code hangs on purpose; its watchdog
                 resets it and it comes back latched with F05 (then C, then A).
    - / =        slower / faster.
    Q or Esc     quit (the rover stops on its own when the heartbeat ends).

This program is only the input device. Every rule (arming, timeouts, e-stop,
when the wheels may move) is enforced by the board; the window just shows what
the board reports in its STATUS frames.

Uses pygame for the window: Apple's built-in Tk 8.5 hangs on this macOS.
"""
import argparse
import os
import sys
import time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import protocol as P  # noqa: E402
from rover_link import RoverLink  # noqa: E402

LEVELS = [20, 30, 40, 60, 80, 100]   # drive speed, % of full
DEFAULT_LEVEL = 3                     # 60 % (was 30 %, doubled 2026-12-05)
CLEAR_PULSE_S = 0.3                   # CLEAR_FAULT flag is sent for this long
UI_TIMEOUT_S = 0.25                   # window frozen this long -> stop the heartbeat
W, H = 660, 500

WHITE, BLACK, GREY = (255, 255, 255), (20, 20, 20), (110, 110, 110)
GREEN, ORANGE, RED, BLUE = (0, 140, 60), (220, 120, 0), (200, 0, 0), (30, 80, 200)
STATE_COLOURS = {"DRIVING": GREEN, "DISARMED": BLUE, "SAFE_STOP": ORANGE,
                 "LATCHED_FAULT": RED, "OBSTACLE_TURN": ORANGE, "BOOT": GREY}

HELP = ["arrows: drive (hold)   A: arm   space: E-STOP   C: clear fault",
        "H: pause heartbeat   F: fault log   - / =: speed   Q: quit"]


class Remote:
    def __init__(self, link: RoverLink, level: int):
        self.link = link
        self.level = level
        self.arm = False
        self.estop = False
        self.clear_until = 0.0
        self.message = "Press A to arm (arrows released)."
        self.last_state = None
        self.arm_pressed_at = 0.0
        self.n_latency_seen = 0

    # ---- operator input -> what we send --------------------------------------
    def key(self, k: int) -> bool:
        """Handle a key press. Returns False to quit."""
        now = time.monotonic()
        if k in (pygame.K_q, pygame.K_ESCAPE):
            return False
        if k == pygame.K_SPACE:
            self.estop, self.arm = True, False
            self.message = "E-STOP sent. Press C to clear, then A to arm."
        elif k == pygame.K_c:
            self.estop, self.arm = False, False
            self.clear_until = now + CLEAR_PULSE_S
            self.message = "CLEAR_FAULT sent. Press A to arm."
        elif k == pygame.K_a:
            if self.estop:
                self.message = "E-stop is on: press C first."
            else:
                self.arm = not self.arm
                self.arm_pressed_at = now
                self.message = "ARM on." if self.arm else "ARM off."
        elif k == pygame.K_h:
            self.link.heartbeat = not self.link.heartbeat
            self.message = ("Heartbeat RESUMED." if self.link.heartbeat else
                            "Heartbeat PAUSED: rover should go SAFE_STOP within ~0.1 s.")
        elif k == pygame.K_f:
            self.link.request_faults()
            self.message = "Fault log requested."
        elif k == pygame.K_w:
            self.arm = False
            self.link.inj_hang()
            self.message = "Watchdog test: rover hangs, should reset and latch F05. Then C, then A."
        elif k in (pygame.K_MINUS, pygame.K_KP_MINUS):
            self.level = max(0, self.level - 1)
        elif k in (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_KP_PLUS):
            self.level = min(len(LEVELS) - 1, self.level + 1)
        return True

    def drive(self) -> None:
        """Arrow keys held right now -> speed/steer; flags from the toggles."""
        keys = pygame.key.get_pressed()
        focused = pygame.key.get_focused()
        lvl = LEVELS[self.level]
        fwd = focused and keys[pygame.K_UP]
        back = focused and keys[pygame.K_DOWN]
        left = focused and keys[pygame.K_LEFT]
        right = focused and keys[pygame.K_RIGHT]
        speed = lvl * (int(fwd) - int(back))
        turn = int(right) - int(left)
        steer = turn * (lvl // 2 if speed else lvl)   # gentle turn while moving, full spin in place
        flags = 0
        if self.arm:
            flags |= P.FLAG_ARM
        if self.estop:
            flags |= P.FLAG_ESTOP
        if time.monotonic() < self.clear_until:
            flags |= P.FLAG_CLEAR_FAULT
        self.link.set_cmd(speed, steer, flags)

    # ---- what the rover reports -------------------------------------------
    def follow_rover(self) -> None:
        st = self.link.status
        state = st["state_name"] if st else None
        # The rover stopped being armed (safe stop, e-stop, fault): show ARM off
        # here too, so one press of A re-arms (the rover requires ARM off -> on).
        # OBSTACLE_TURN is still armed: the rover drives again after the spin.
        armed = ("DRIVING", "OBSTACLE_TURN")
        if self.last_state in armed and state not in armed and self.arm:
            self.arm = False
            self.message = "Rover stopped (%s). Press A to re-arm." % (st["fault_name"] if st else "?")
        if state == "OBSTACLE_TURN" and self.last_state != "OBSTACLE_TURN":
            self.message = "OBSTACLE < 10 cm: rover is turning around (arrows ignored)."
        elif state == "DRIVING" and self.last_state == "OBSTACLE_TURN":
            self.message = "Turn done: driving again."
        if self.arm and state == "DISARMED" and time.monotonic() - self.arm_pressed_at > 0.4:
            self.message = "Rover won't arm while moving is commanded: release the arrows."
        self.last_state = state
        while self.n_latency_seen < len(self.link.latencies):
            _, lat = self.link.latencies[self.n_latency_seen]
            self.n_latency_seen += 1
            print("SAFE_STOP #%d: stop_latency %d ms (deadline -> neutral pulse), %s ms since last CMD"
                  % (self.n_latency_seen, lat["stop_latency_ms"], lat["since_cmd_ms"]))

    # ---- drawing --------------------------------------------------------------
    def draw(self, screen, font, big, small) -> None:
        screen.fill(WHITE)
        y = 12

        def line(text, colour=BLACK, f=font, gap=6):
            nonlocal y
            screen.blit(f.render(text, True, colour), (16, y))
            y += f.get_linesize() + gap

        line("Rover remote   %s" % self.link.port, GREY, small)
        st = self.link.status
        if self.link.link_age() > 0.5 or st is None:
            line("NO STATUS FROM ROVER", RED, big)
        else:
            line(st["state_name"], STATE_COLOURS.get(st["state_name"], BLACK), big)
            line("active fault: %s" % st["fault_name"], RED if st["fault"] else BLACK)
            dist = st["distance_mm"]
            line("link errors: crc %d   seq %d      distance: %s"
                 % (st["crc_errors"], st["seq_errors"], "-" if dist is None else "%d mm" % dist))
        lat = self.link.latency
        if lat:
            line("last stop: %d ms after the deadline (%s ms after the last CMD)   stops: %d"
                 % (lat["stop_latency_ms"], lat["since_cmd_ms"], len(self.link.latencies)))
        else:
            line("last stop: -")
        u = self.link.ultra
        if u:
            line("ultrasonic: last echo %d us   pings %d   echoes %d   timeouts %d"
                 % (u["last_echo_us"], u["pings"], u["echoes"], u["timeouts"]), GREY)
        s = self.link.servo
        if s:
            line("wheel pulses: L %d us   R %d us   (stop L %d, R %d)"
                 % (s["pulse_l"], s["pulse_r"], s["neutral_l"], s["neutral_r"]), GREY)
        y += 6
        names = [n for b, n in ((P.FLAG_ARM, "ARM"), (P.FLAG_ESTOP, "ESTOP"),
                                (P.FLAG_CLEAR_FAULT, "CLEAR")) if self.link.flags & b]
        line("sending: speed %+4d  steer %+4d  [%s]   level %d%%"
             % (self.link.speed, self.link.steer, " ".join(names) or "-", LEVELS[self.level]))
        line("heartbeat: %s" % ("ON (50 Hz)" if self.link.heartbeat else "PAUSED"),
             BLACK if self.link.heartbeat else ORANGE)
        if self.link.faults is not None:
            line("fault log (newest first): %s"
                 % (", ".join(P.FAULT_NAMES.get(c, "F%02d" % c) for c in self.link.faults) or "empty"))
        y += 6
        line(self.message, BLUE)
        y = H - 2 * (small.get_linesize() + 4) - 8
        for h in HELP:
            line(h, GREY, small, 4)
        pygame.display.flip()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--level", type=int, default=LEVELS[DEFAULT_LEVEL], choices=LEVELS,
                    help="starting drive speed in %% (default %(default)s)")
    args = ap.parse_args()

    link = RoverLink(args.port, ui_timeout=UI_TIMEOUT_S)
    remote = Remote(link, LEVELS.index(args.level))
    pygame.init()
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("Rover remote")
    font, big, small = pygame.font.Font(None, 26), pygame.font.Font(None, 56), pygame.font.Font(None, 22)
    clock = pygame.time.Clock()
    print("port:", link.port, "- click the window, then use the keys shown at the bottom.")
    try:
        running = True
        while running:
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    running = False
                elif e.type == pygame.KEYDOWN:
                    running = remote.key(e.key) and running
            remote.drive()
            remote.follow_rover()
            remote.draw(screen, font, big, small)
            link.touch()
            clock.tick(50)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()          # speed 0, then the heartbeat stops
        pygame.quit()
    return 0


if __name__ == "__main__":
    sys.exit(main())
