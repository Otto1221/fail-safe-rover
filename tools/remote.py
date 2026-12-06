"""Drive the rover from the laptop: a full-screen dashboard.

    cd ~/mcuxpresso/3140-final-project
    .venv/bin/python tools/remote.py              # full screen
    .venv/bin/python tools/remote.py --window     # in a normal (resizable) window
    .venv/bin/python tools/remote.py --level 30   # start at 30 % speed

Keys:
    arrow keys   hold to drive: up/down = forward/back, left/right = turn
                 (left/right alone spins in place). Let go = speed 0.
    A            ARM on/off. One press is enough even after a stop: if the
                 heartbeat is paused, A resumes it, then the remote waits until
                 the rover is DISARMED (0.5 s of good link), sends ARM off, then
                 ARM on. The rover still enforces both rules itself.
                 It arms only if no arrow is held.
    space        E-STOP: rover latches (LATCHED_FAULT, F09) until C.
    C            clear the e-stop / latched fault (then press A again).
    H            pause / resume the heartbeat (simulates link loss -> SAFE_STOP, F01).
    F            read the rover's fault log (newest first).
    W            watchdog test: the rover's code hangs on purpose; its watchdog
                 resets it and it comes back latched with F05 (then C, then A).
    X            one corrupted E-STOP frame (bad CRC): the rover must ignore it.
    B            burst of 10 corrupted frames in 0.1 s: SAFE_STOP with F02.
    G            skip 5 sequence numbers: seq errors +1, F03 in the fault log.
    - / =        slower / faster.
    Q or Esc     quit (the rover stops on its own when the heartbeat ends).

This program is only the input device. Every rule (arming, timeouts, e-stop,
when the wheels may move) is enforced by the board; the window just shows what
the board reports in its STATUS frames.

Uses pygame for the window: Apple's built-in Tk 8.5 hangs on this macOS.
"""
import argparse
import math
import os
import sys
import time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402
import pygame.freetype as ft  # noqa: E402
import pygame.gfxdraw as gfx  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import protocol as P  # noqa: E402
from rover_link import RoverLink  # noqa: E402

LEVELS = [20, 30, 40, 60, 80, 100]   # drive speed, % of full
DEFAULT_LEVEL = 3                     # 60 % (was 30 %, doubled 2026-12-05)
CLEAR_PULSE_S = 0.3                   # CLEAR_FAULT flag is sent for this long
UI_TIMEOUT_S = 0.25                   # window frozen this long -> stop the heartbeat
WINDOW_SIZE = (1280, 800)             # --window
BURST_FRAMES, BURST_GAP_S = 10, 0.01  # B key: 10 corrupted frames in ~0.1 s
FAULT_READ_DELAY_S = 0.3              # G key: read the fault log this long after the gap
KEY_FLASH_S = 0.35                    # a key cap lights up this long after a press
ARM_OFF_FIRST_S = 0.1                 # send ARM off this long in DISARMED before ARM on
ARM_RETRY_S = 0.5                     # ARM sent but still DISARMED this long: off, then try again
OBSTACLE_MM = 100                     # the rover turns below this (config.h OBSTACLE_TURN_MM)
DIST_BAR_MM = 1000                    # distance bar full scale
DIST_SEGMENTS = 25                    # 40 mm per segment

# ---- look ---------------------------------------------------------------------
BG, PANEL, PANEL2, BORDER = (10, 14, 24), (18, 24, 37), (27, 34, 51), (37, 46, 66)
TEXT, MUTED, FAINT, WHITE = (233, 237, 244), (140, 150, 170), (86, 97, 120), (255, 255, 255)
GREEN, BLUE, ORANGE, RED = (34, 197, 94), (59, 130, 246), (249, 115, 22), (239, 68, 68)
PURPLE, AMBER, SLATE, CYAN = (168, 85, 247), (234, 179, 8), (100, 116, 139), (34, 211, 238)

STATE_STYLE = {
    "DRIVING": (GREEN, "Hold the arrow keys to drive"),
    "DISARMED": (BLUE, "Press A to arm (arrow keys released)"),
    "OBSTACLE_TURN": (PURPLE, "Obstacle closer than 10 cm: turning around"),
    "SAFE_STOP": (ORANGE, "Stopped. Press A: it re-arms after 0.5 s of good link"),
    "LATCHED_FAULT": (RED, "Latched: press C to clear, then A"),
    "BOOT": (SLATE, "Starting up"),
}
NO_LINK_STYLE = (SLATE, "No STATUS from the rover: check the USB cable")

FAULT_TEXT = {1: "Heartbeat timeout", 2: "CRC errors", 3: "Sequence gap", 4: "Obstacle",
              5: "Watchdog reset", 6: "UART hardware error", 8: "Ultrasonic timeout", 9: "E-STOP"}
FAULT_COLOUR = {1: ORANGE, 2: ORANGE, 3: AMBER, 4: PURPLE, 5: RED, 6: AMBER, 8: AMBER, 9: RED}

KEY_ROWS = [
    [("A", "arm"), ("←↑→↓", "drive (hold)"), ("Space", "E-STOP"),
     ("C", "clear fault"), ("- =", "speed"), ("F", "fault log"), ("Q", "quit")],
    [("H", "link loss · F01"), ("X", "1 bad CRC"), ("B", "CRC burst · F02"),
     ("G", "SEQ gap · F03"), ("W", "watchdog · F05")],
]
KEY_LABEL = {pygame.K_a: "A", pygame.K_SPACE: "Space", pygame.K_c: "C", pygame.K_MINUS: "- =",
             pygame.K_KP_MINUS: "- =", pygame.K_EQUALS: "- =", pygame.K_PLUS: "- =",
             pygame.K_KP_PLUS: "- =", pygame.K_f: "F", pygame.K_h: "H", pygame.K_x: "X",
             pygame.K_b: "B", pygame.K_g: "G", pygame.K_w: "W"}

AVENIR = "/System/Library/Fonts/Avenir Next.ttc"
MENLO = "/System/Library/Fonts/Menlo.ttc"
FACES = {"heavy": (AVENIR, 8), "bold": (AVENIR, 0), "demi": (AVENIR, 2),   # font file, face index
         "medium": (AVENIR, 5), "regular": (AVENIR, 7), "mono": (MENLO, 1)}


def mix(a, b, t):
    """Colour between a (t=0) and b (t=1)."""
    return tuple(int(a[i] + (b[i] - a[i]) * t) for i in range(3))


class Face:
    """One font at one size, with its rendered strings cached."""

    def __init__(self, face, px):
        path, index = FACES[face]
        try:
            self.f = ft.Font(path, px, font_index=index)
        except (OSError, IOError):            # other Mac without these fonts
            self.f = ft.Font(None, px)
        self.f.pad = True                     # line-height boxes, so text lines up
        self.f.kerning = True
        self.descender = -self.f.get_sized_descender()
        self.cache = {}

    def size(self, s):
        if not s:
            return 0, self.f.get_sized_height()
        r = self.f.get_rect(s)
        return r.width, r.height

    def render(self, s, colour):
        key = (s, colour)
        img = self.cache.get(key)
        if img is None:
            if len(self.cache) > 400:
                self.cache.clear()
            img = self.f.render(s or " ", colour)[0]
            self.cache[key] = img
        return img


class Theme:
    """Fonts for one screen size, all loaded up front: loading a font mid-drive
    could stall a frame past UI_TIMEOUT_S and pause the heartbeat."""
    SIZES = {  # name: (face, size in units of 1 % of the screen height)
        "state": ("heavy", 8.4), "title": ("demi", 2.3), "sub": ("regular", 1.65),
        "pill": ("demi", 1.85), "port": ("regular", 1.6), "label": ("demi", 1.55),
        "big": ("bold", 6.2), "unit": ("medium", 2.5), "hint": ("medium", 2.4),
        "time": ("medium", 1.8), "body": ("medium", 2.1), "small": ("regular", 1.75),
        "chip": ("demi", 1.5), "num": ("mono", 2.2), "tile": ("bold", 2.7),
        "toast": ("demi", 2.2), "key": ("mono", 1.95), "keyact": ("medium", 1.8),
        "fname": ("demi", 2.3), "logname": ("medium", 1.9),
    }

    def __init__(self, size):
        self.w, self.h = size
        self.u = min(self.h / 100.0, self.w / 160.0)
        self.f = {name: Face(face, max(9, int(k * self.u))) for name, (face, k) in self.SIZES.items()}
        self.gradients = {}

    def gradient(self, size, c1, c2, radius):
        """Rounded rectangle, colour c1 on the left fading to c2 on the right (cached)."""
        key = (size, c1, c2)
        img = self.gradients.get(key)
        if img is None:
            w, h = size
            img = pygame.Surface(size, pygame.SRCALPHA)
            for x in range(w):
                pygame.draw.line(img, mix(c1, c2, x / max(1, w - 1)), (x, 0), (x, h))
            mask = pygame.Surface(size, pygame.SRCALPHA)
            pygame.draw.rect(mask, (255, 255, 255, 255), mask.get_rect(), border_radius=int(radius))
            img.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MIN)
            self.gradients[key] = img
        return img


def fit(face, s, max_w):
    """Cut s with an ellipsis so it is at most max_w pixels wide."""
    if max_w is None or face.size(s)[0] <= max_w:
        return s
    while s and face.size(s + "…")[0] > max_w:
        s = s[:-1]
    return s + "…"


def text(surf, face, s, pos, colour, anchor="topleft", max_w=None):
    img = face.render(fit(face, s, max_w), colour)
    r = img.get_rect(**{anchor: (int(pos[0]), int(pos[1]))})
    surf.blit(img, r)
    return r


def rrect(surf, colour, rect, radius, width=0):
    pygame.draw.rect(surf, colour, rect, width=width, border_radius=int(radius))


def dot(surf, colour, centre, r):
    x, y, r = int(centre[0]), int(centre[1]), max(1, int(r))
    gfx.filled_circle(surf, x, y, r, colour)
    gfx.aacircle(surf, x, y, r, colour)


def chip(surf, t, label, x, y, colour, on=True):
    """Small rounded tag; returns its right edge."""
    f = t.f["chip"]
    tw, th = f.size(label)
    r = pygame.Rect(int(x), int(y), int(tw + 1.8 * t.u), int(th + 0.5 * t.u))
    if on:
        rrect(surf, colour, r, r.h / 2)
        text(surf, f, label, r.center, WHITE, "center")
    else:
        rrect(surf, BORDER, r, r.h / 2, max(1, int(t.u * 0.14)))
        text(surf, f, label, r.center, FAINT, "center")
    return r.right


class Remote:
    def __init__(self, link: RoverLink, level: int):
        self.link = link
        self.level = level
        self.arm = False
        self.estop = False
        self.clear_until = 0.0
        self.message = "Press A to arm (arrow keys released)."
        self.last_state = None
        self.arm_pressed_at = 0.0
        self.n_latency_seen = 0
        self.status_counts = []        # (laptop time, link.n_status) over the last second
        self.fault_read_at = None
        self.held = (False, False, False, False)   # up, down, left, right
        self.flash = {}                # key cap label -> time of the last press
        self.shown_state = None        # what the banner shows, and since when
        self.shown_since = time.monotonic()
        # A pressed: arm as soon as the rover allows it (see the A key in the docstring).
        self.arm_wanted = False
        self.arm_off_since = time.monotonic()   # when we last started sending ARM off
        self.state_since = time.monotonic()     # when the rover's reported state last changed

    # ---- operator input -> what we send --------------------------------------
    def key(self, k: int) -> bool:
        """Handle a key press. Returns False to quit."""
        now = time.monotonic()
        if k in KEY_LABEL:
            self.flash[KEY_LABEL[k]] = now
        if k in (pygame.K_q, pygame.K_ESCAPE):
            return False
        if k == pygame.K_SPACE:
            self.estop, self.arm, self.arm_wanted = True, False, False
            self.message = "E-STOP sent. Press C to clear, then A to arm."
        elif k == pygame.K_c:
            self.estop, self.arm, self.arm_wanted = False, False, False
            self.clear_until = now + CLEAR_PULSE_S
            self.message = "CLEAR_FAULT sent. Press A to arm."
        elif k == pygame.K_a:
            if self.estop:
                self.message = "E-stop is on: press C first."
            elif self.rover_armed() or self.arm_wanted or self.arm_in_flight(now):
                self.arm = self.arm_wanted = False     # driving, or arming right now: A = disarm
                self.message = "ARM off."
            else:
                self.arm, self.arm_wanted = False, True   # follow_rover() arms when the rover is ready
                if not self.link.heartbeat:
                    self.link.heartbeat = True
                    self.message = "Heartbeat resumed. Arming once the rover is back to DISARMED."
                else:
                    self.message = "Arming..."
        elif k == pygame.K_h:
            self.link.heartbeat = not self.link.heartbeat
            self.message = ("Heartbeat resumed." if self.link.heartbeat else
                            "Heartbeat paused: the rover should SAFE_STOP within ~0.1 s.")
        elif k == pygame.K_f:
            self.link.request_faults()
            self.message = "Fault log requested."
        elif k == pygame.K_x:
            self.link.send_corrupt_cmd(flags=self.link.flags | P.FLAG_ESTOP)
            self.message = "1 E-STOP frame with a bad CRC: the rover must ignore it (CRC +1, no stop)."
        elif k == pygame.K_b:
            for _ in range(BURST_FRAMES):
                self.link.send_corrupt_cmd()
                time.sleep(BURST_GAP_S)
            self.message = "10 bad-CRC frames in 0.1 s: the rover should SAFE_STOP with F02 (2 red blinks)."
        elif k == pygame.K_g:
            self.link.skip_seq(5)
            self.fault_read_at = now + FAULT_READ_DELAY_S
            self.message = "SEQ jumped by 5: SEQ errors +1, F03 logged (see the fault log)."
        elif k == pygame.K_w:
            self.arm = self.arm_wanted = False
            self.link.inj_hang()
            self.message = "Watchdog test: the rover hangs, resets, and latches F05. Then C, then A."
        elif k in (pygame.K_MINUS, pygame.K_KP_MINUS):
            self.level = max(0, self.level - 1)
        elif k in (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_KP_PLUS):
            self.level = min(len(LEVELS) - 1, self.level + 1)
        return True

    def rover_armed(self) -> bool:
        st = self.link.status
        return bool(st) and self.link.link_age() <= 0.5 and st["state_name"] in ("DRIVING", "OBSTACLE_TURN")

    def arm_in_flight(self, now: float) -> bool:
        """ARM just sent and the rover hasn't reported DRIVING yet (STATUS is 10 Hz)."""
        st = self.link.status
        return (self.arm and bool(st) and st["state_name"] == "DISARMED"
                and now - self.arm_pressed_at < ARM_RETRY_S)

    def drive(self) -> None:
        """Arrow keys held right now -> speed/steer; flags from the toggles."""
        keys = pygame.key.get_pressed()
        focused = pygame.key.get_focused()
        lvl = LEVELS[self.level]
        fwd = focused and keys[pygame.K_UP]
        back = focused and keys[pygame.K_DOWN]
        left = focused and keys[pygame.K_LEFT]
        right = focused and keys[pygame.K_RIGHT]
        self.held = (bool(fwd), bool(back), bool(left), bool(right))
        speed = lvl * (int(fwd) - int(back))
        turn = int(right) - int(left)
        steer = turn * (lvl // 2 if speed else lvl)   # gentle turn while moving, full spin in place
        flags = 0
        if self.arm:
            flags |= P.FLAG_ARM
            self.arm_off_since = None
        elif self.arm_off_since is None:
            self.arm_off_since = time.monotonic()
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
            self.message = "Obstacle under 10 cm: the rover is turning around (arrow keys ignored)."
        elif state == "DRIVING" and self.last_state == "OBSTACLE_TURN":
            self.message = "Turn done: driving again."
        now = time.monotonic()
        if state != self.last_state:
            self.state_since = now
        if self.arm and state == "DISARMED" and now - self.arm_pressed_at > ARM_RETRY_S:
            self.arm, self.arm_wanted = False, True   # rover didn't take it: ARM off, then again
        if self.arm_wanted:
            if state == "LATCHED_FAULT":
                self.arm_wanted = False
                self.message = "Latched fault: press C to clear it first, then A."
            elif state in ("DRIVING", "OBSTACLE_TURN"):
                self.arm_wanted = False
            elif state == "DISARMED":
                if any(self.held):
                    self.message = "Release the arrow keys to arm (the rover refuses to arm while moving is commanded)."
                elif (self.arm_off_since is not None and now - self.arm_off_since >= ARM_OFF_FIRST_S
                      and now - self.state_since >= ARM_OFF_FIRST_S):
                    self.arm, self.arm_wanted = True, False
                    self.arm_pressed_at = now
                    self.message = "ARM on."
            else:
                self.message = "Waiting for the rover: SAFE_STOP clears after 0.5 s of good link, then it arms."
        self.last_state = state
        if self.fault_read_at is not None and time.monotonic() >= self.fault_read_at:
            self.fault_read_at = None
            self.link.request_faults()
        while self.n_latency_seen < len(self.link.latencies):
            _, lat = self.link.latencies[self.n_latency_seen]
            self.n_latency_seen += 1
            print("SAFE_STOP #%d: stop_latency %d ms (deadline -> neutral pulse), %s ms since last CMD"
                  % (self.n_latency_seen, lat["stop_latency_ms"], lat["since_cmd_ms"]))

    def status_rate(self) -> float:
        """STATUS frames per second over the last second (laptop clock)."""
        now = time.monotonic()
        self.status_counts.append((now, self.link.n_status))
        while self.status_counts and now - self.status_counts[0][0] > 1.0:
            self.status_counts.pop(0)
        (t0, n0), (t1, n1) = self.status_counts[0], self.status_counts[-1]
        return (n1 - n0) / (t1 - t0) if t1 - t0 > 0.5 else 0.0

    # ---- drawing --------------------------------------------------------------
    def draw(self, screen, t: Theme) -> None:
        u, W, H = t.u, t.w, t.h
        m, gap = 2.2 * u, 1.8 * u
        now = time.monotonic()
        screen.fill(BG)
        st = self.link.status
        linked = st is not None and self.link.link_age() <= 0.5
        rate = self.status_rate()
        name = st["state_name"] if linked else "NO LINK"
        if name != self.shown_state:
            self.shown_state, self.shown_since = name, now
        pulse = 0.5 + 0.5 * math.sin(now * 2 * math.pi * 1.2)

        self.top_bar(screen, t, m, linked, rate, pulse)

        # Hero row: state (2/3) + active fault (1/3).
        y = m + 7.2 * u
        col = (W - 2 * m - 2 * gap) / 3
        hero_h = 21 * u
        state_r = pygame.Rect(int(m), int(y), int(2 * col + gap), int(hero_h))
        fault_r = pygame.Rect(int(state_r.right + gap), int(y), int(W - m - state_r.right - gap), int(hero_h))
        self.state_panel(screen, t, state_r, name, linked, now, pulse)
        self.card_fault(screen, t, fault_r, st, linked, now)

        # Row 2: distance, command, link.
        y = state_r.bottom + gap
        row2 = [pygame.Rect(int(m + c * (col + gap)), int(y), int(col), int(23 * u)) for c in range(3)]
        self.card_distance(screen, t, row2[0], st, linked)
        self.card_drive(screen, t, row2[1])
        self.card_link(screen, t, row2[2], st, linked, rate)

        # Row 3: last safe stop (1/3) + fault log (2/3).
        y = row2[0].bottom + gap
        stop_r = pygame.Rect(int(m), int(y), int(col), int(21 * u))
        log_r = pygame.Rect(int(stop_r.right + gap), int(y), int(W - m - stop_r.right - gap), int(21 * u))
        self.card_stop(screen, t, stop_r)
        self.card_log(screen, t, log_r)

        # Message toast.
        toast = pygame.Rect(int(m), int(stop_r.bottom + gap), int(W - 2 * m), int(5.2 * u))
        rrect(screen, PANEL, toast, 1.2 * u)
        stripe = pygame.Rect(toast.x, toast.y, int(0.6 * u), toast.h)
        rrect(screen, BLUE, stripe, 0.3 * u)
        text(screen, t.f["toast"], self.message, (toast.x + 2.2 * u, toast.centery), TEXT, "midleft",
             max_w=toast.w - 4 * u)

        # Key caps, two rows at the bottom.
        kh = 4.2 * u
        ky = H - m - 2 * kh - 1.0 * u
        for row in KEY_ROWS:
            x = m
            for label, action in row:
                lit = now - self.flash.get(label, -9.0) < KEY_FLASH_S
                if label.startswith("←"):
                    lit = any(self.held)
                x = self.keycap(screen, t, x, ky, kh, label, action, lit)
            ky += kh + 1.0 * u
        pygame.display.flip()

    def top_bar(self, screen, t, m, linked, rate, pulse):
        u, W = t.u, t.w
        # Logo: a tiny rover in a rounded tile.
        tile = pygame.Rect(int(m), int(m), int(5 * u), int(5 * u))
        screen.blit(t.gradient(tile.size, BLUE, PURPLE, 1.2 * u), tile)
        body = pygame.Rect(0, 0, int(3 * u), int(1.5 * u))
        body.center = (tile.centerx, int(tile.centery - 0.3 * u))
        rrect(screen, WHITE, body, 0.4 * u)
        for dx in (-0.95, 0.95):
            dot(screen, WHITE, (tile.centerx + dx * u, tile.centery + 0.95 * u), 0.55 * u)
            dot(screen, BLUE, (tile.centerx + dx * u, tile.centery + 0.95 * u), 0.25 * u)
        text(screen, t.f["title"], "Rover Remote", (tile.right + 1.5 * u, tile.y - 0.2 * u), TEXT)
        text(screen, t.f["sub"], "FRDM-KL46Z  ·  fail-safe drive-by-wire  ·  every rule runs on the board",
             (tile.right + 1.5 * u, tile.bottom + 0.3 * u), MUTED, "bottomleft")

        # Link pill.
        f, fs = t.f["pill"], t.f["port"]
        label = "LINK OK" if linked else "NO LINK"
        if linked:
            sub = "%.1f STATUS/s" % rate
        else:
            sub = "check the USB cable" if self.link.connected else "USB unplugged \u00b7 reconnecting"
        lw, sw = f.size(label)[0], fs.size(sub)[0]
        pill = pygame.Rect(0, 0, int(lw + sw + 6.2 * u), int(4.2 * u))
        pill.topright = (int(W - m), int(m + 0.4 * u))
        c = GREEN if linked else RED
        rrect(screen, mix(BG, c, 0.16), pill, pill.h / 2)
        rrect(screen, mix(BG, c, 0.45), pill, pill.h / 2, max(1, int(0.14 * u)))
        dc = (pill.x + int(1.9 * u), pill.centery)
        dot(screen, mix(BG, c, 0.35 + 0.35 * pulse), dc, 0.95 * u)
        dot(screen, c, dc, 0.55 * u)
        lr = text(screen, f, label, (pill.x + 3.3 * u, pill.centery), c, "midleft")
        text(screen, fs, sub, (lr.right + 1.0 * u, pill.centery), MUTED, "midleft")
        text(screen, fs, self.link.port, (pill.x - 1.6 * u, pill.centery), FAINT, "midright")

    def state_panel(self, screen, t, r, name, linked, now, pulse):
        u = t.u
        colour, hint = STATE_STYLE.get(name, NO_LINK_STYLE) if linked else NO_LINK_STYLE
        if not linked and not self.link.connected:
            hint = "USB unplugged: plug it back in, the remote reconnects by itself"
        elif linked and not self.link.heartbeat:
            hint = "Heartbeat paused: press A to resume and re-arm (or H to just resume)"
        elif linked and self.arm_wanted:
            hint = "Arming as soon as the rover is ready..."
        screen.blit(t.gradient(r.size, colour, mix(colour, BG, 0.62), 1.8 * u), r)
        soft = mix(WHITE, colour, 0.28)
        dc = (r.x + 3.6 * u, r.y + 3.6 * u)
        dot(screen, mix(colour, WHITE, 0.35 + 0.4 * pulse), dc, 0.95 * u)
        dot(screen, WHITE, dc, 0.5 * u)
        text(screen, t.f["label"], "ROVER STATE", (r.x + 5.2 * u, dc[1]), soft, "midleft")
        text(screen, t.f["time"], "for %.1f s" % (now - self.shown_since), (r.right - 3 * u, dc[1]),
             soft, "midright")
        text(screen, t.f["state"], name.replace("_", " "), (r.x + 2.6 * u, r.y + 11.4 * u), WHITE,
             "midleft", max_w=r.w - 5 * u)
        text(screen, t.f["hint"], hint, (r.x + 3 * u, r.bottom - 2.4 * u), mix(WHITE, colour, 0.12),
             "bottomleft", max_w=r.w - 6 * u)

    def card(self, screen, t, r, title, note=None):
        u = t.u
        rrect(screen, PANEL, r, 1.6 * u)
        rrect(screen, BORDER, r, 1.6 * u, max(1, int(0.12 * u)))
        text(screen, t.f["label"], title, (r.x + 2.2 * u, r.y + 2.0 * u), MUTED)
        if note:
            text(screen, t.f["small"], note, (r.right - 2.2 * u, r.y + 2.0 * u), FAINT, "topright")
        return r.x + 2.2 * u, r.y + 5.0 * u, r.w - 4.4 * u     # content x, y, width

    def value(self, screen, t, x, y, num, unit, colour):
        """Big number with a smaller unit on the same baseline."""
        big = t.f["big"]
        a = text(screen, big, num, (x, y), colour)
        if unit:
            base = a.bottom - big.descender
            un = t.f["unit"]
            text(screen, un, unit, (a.right + 0.7 * t.u, base + un.descender), MUTED, "bottomleft")
        return a

    def card_fault(self, screen, t, r, st, linked, now):
        u = t.u
        x, y, w = self.card(screen, t, r, "ACTIVE FAULT")
        if not linked:
            self.value(screen, t, x, y, "—", "", FAINT)
            return
        code, state = st["fault"], st["state_name"]
        if not code:
            self.value(screen, t, x, y, "All clear", "", GREEN)
            text(screen, t.f["body"], "No active fault  ·  red LED off", (x, y + 9.4 * u), MUTED, max_w=w)
            return
        c = FAULT_COLOUR.get(code, RED)
        self.value(screen, t, x, y, "F%02d" % code, "", c)
        text(screen, t.f["fname"], FAULT_TEXT.get(code, "Unknown"), (x, y + 8.6 * u), TEXT, max_w=w)
        ly = y + 13.6 * u
        if state in ("SAFE_STOP", "LATCHED_FAULT"):
            # The board's red LED blinks the fault number: show that many dots.
            for i in range(code):
                dot(screen, RED, (x + 0.8 * u + i * 2.1 * u, ly), 0.75 * u)
            text(screen, t.f["small"], "red LED: %d blink%s, pause, repeat" % (code, "" if code == 1 else "s"),
                 (x + code * 2.1 * u + 0.6 * u, ly), MUTED, "midleft", max_w=w - code * 2.1 * u)
        elif state == "OBSTACLE_TURN":
            text(screen, t.f["small"], "green LED blinks fast while turning", (x, ly), MUTED, "midleft", max_w=w)

    def card_distance(self, screen, t, r, st, linked):
        u = t.u
        us = self.link.ultra
        note = ("ultrasonic  ·  %d of %d pings echoed" % (us["echoes"], us["pings"])) if us else "ultrasonic"
        x, y, w = self.card(screen, t, r, "DISTANCE AHEAD", note)
        d = st["distance_mm"] if linked else None

        def zone(mm):
            return RED if mm < OBSTACLE_MM else AMBER if mm < 3 * OBSTACLE_MM else GREEN
        if d is None:
            self.value(screen, t, x, y, "—", "no echo" if linked else "", FAINT)
        else:
            self.value(screen, t, x, y, "%d" % d, "mm", zone(d))
        # Segmented bar, 0 .. DIST_BAR_MM.
        by, bh = y + 9.6 * u, 1.7 * u
        sg = 0.35 * u
        sw = (w - (DIST_SEGMENTS - 1) * sg) / DIST_SEGMENTS
        step = DIST_BAR_MM / DIST_SEGMENTS
        for i in range(DIST_SEGMENTS):
            lo = i * step
            on = d is not None and d > lo
            seg = pygame.Rect(int(x + i * (sw + sg)), int(by), max(1, int(sw)), int(bh))
            rrect(screen, zone(lo) if on else PANEL2, seg, 0.35 * u)
        mx = x + w * OBSTACLE_MM / DIST_BAR_MM - sg / 2
        pygame.draw.polygon(screen, RED, [(mx - 0.7 * u, by - 1.3 * u), (mx + 0.7 * u, by - 1.3 * u),
                                          (mx, by - 0.3 * u)])
        text(screen, t.f["small"], "turns around under %d mm" % OBSTACLE_MM, (x, by + bh + 1.0 * u), RED)
        text(screen, t.f["small"], "1 m", (x + w, by + bh + 1.0 * u), FAINT, "topright")

    def card_drive(self, screen, t, r):
        u = t.u
        x, y, w = self.card(screen, t, r, "YOU ARE SENDING", "level %d %%  (- / =)" % LEVELS[self.level])
        # Arrow pad (inverted T), lit while held.
        k, kg = 3.1 * u, 0.4 * u
        pad_w = 3 * k + 2 * kg
        px, py = x + w - pad_w, y + 0.4 * u
        up, down, left, right = self.held
        for (cx, cy, on, glyph) in ((px + k + kg, py, up, "↑"), (px, py + k + kg, left, "←"),
                                    (px + k + kg, py + k + kg, down, "↓"),
                                    (px + 2 * (k + kg), py + k + kg, right, "→")):
            kr = pygame.Rect(int(cx), int(cy), int(k), int(k))
            rrect(screen, BLUE if on else PANEL2, kr, 0.7 * u)
            text(screen, t.f["key"], glyph, kr.center, WHITE if on else MUTED, "center")
        # Speed and steer: bars from the centre, -100 .. +100.
        bw = w - pad_w - 2.5 * u
        for i, (label, v, c) in enumerate((("SPEED", self.link.speed, BLUE), ("STEER", self.link.steer, CYAN))):
            ry = y + i * 5.4 * u
            text(screen, t.f["label"], label, (x, ry), MUTED)
            text(screen, t.f["num"], "%+d" % v, (x + bw, ry - 0.3 * u), TEXT if v else FAINT, "topright")
            track = pygame.Rect(int(x), int(ry + 2.9 * u), int(bw), int(1.1 * u))
            rrect(screen, PANEL2, track, track.h / 2)
            half = bw / 2
            if v:
                fw = max(int(track.h), int(half * min(abs(v), 100) / 100))
                fx = track.centerx if v > 0 else track.centerx - fw
                rrect(screen, c, pygame.Rect(int(fx), track.y, fw, track.h), track.h / 2)
            pygame.draw.line(screen, FAINT, (track.centerx, track.y - int(0.3 * u)),
                             (track.centerx, track.bottom + int(0.3 * u)), max(1, int(0.15 * u)))
        cy = y + 10.6 * u
        flags = self.link.flags
        cx = chip(screen, t, "ARM", x, cy, GREEN, bool(flags & P.FLAG_ARM)) + 0.8 * u
        cx = chip(screen, t, "E-STOP", cx, cy, RED, bool(flags & P.FLAG_ESTOP)) + 0.8 * u
        cx = chip(screen, t, "CLEAR", cx, cy, BLUE, bool(flags & P.FLAG_CLEAR_FAULT)) + 0.8 * u
        if not self.link.heartbeat:
            chip(screen, t, "HEARTBEAT PAUSED", cx, cy, ORANGE)
        s = self.link.servo
        if s:
            text(screen, t.f["small"], "wheel pulses  L %d µs  ·  R %d µs   (stop %d / %d)"
                 % (s["pulse_l"], s["pulse_r"], s["neutral_l"], s["neutral_r"]),
                 (x, r.bottom - 1.5 * u), FAINT, "bottomleft", max_w=w)

    def card_link(self, screen, t, r, st, linked, rate):
        u = t.u
        x, y, w = self.card(screen, t, r, "LINK HEALTH", "USB serial · 115200")
        if not linked:
            self.value(screen, t, x, y, "—", "", FAINT)
            text(screen, t.f["body"], "no STATUS for %.1f s" % min(self.link.link_age(), 99.9),
                 (x, y + 9.4 * u), RED)
            return
        self.value(screen, t, x, y, "%.1f" % rate, "STATUS / s", GREEN if rate >= 9 else AMBER)
        # Three tiles: CRC errors, SEQ errors, heartbeat.
        ty, th = y + 9.2 * u, 7.6 * u
        tw = (w - 2 * 1.0 * u) / 3
        hb = self.link.heartbeat
        tiles = (("CRC ERRORS", "%d" % st["crc_errors"], GREEN if not st["crc_errors"] else AMBER),
                 ("SEQ ERRORS", "%d" % st["seq_errors"], GREEN if not st["seq_errors"] else AMBER),
                 ("HEARTBEAT", "50 Hz" if hb else "paused", TEXT if hb else ORANGE))
        for i, (label, val, c) in enumerate(tiles):
            tr = pygame.Rect(int(x + i * (tw + 1.0 * u)), int(ty), int(tw), int(th))
            rrect(screen, PANEL2, tr, 1.0 * u)
            text(screen, t.f["chip"], label, (tr.x + 1.2 * u, tr.y + 0.9 * u), MUTED)
            text(screen, t.f["tile"], val, (tr.x + 1.2 * u, tr.bottom - 0.5 * u), c, "bottomleft",
                 max_w=tr.w - 2 * u)

    def card_stop(self, screen, t, r):
        u = t.u
        x, y, w = self.card(screen, t, r, "LAST SAFE STOP", "measured on the board")
        lat = self.link.latency
        if not lat:
            self.value(screen, t, x, y, "—", "", FAINT)
            text(screen, t.f["body"], "Press H while driving to test", (x, y + 8.8 * u), MUTED, max_w=w)
            return
        self.value(screen, t, x, y, "%d" % lat["stop_latency_ms"], "ms", TEXT)
        text(screen, t.f["body"], "after the 100 ms heartbeat deadline", (x, y + 8.2 * u), MUTED, max_w=w)
        text(screen, t.f["small"], "%s ms after the last command  ·  %d stop%s"
             % (lat["since_cmd_ms"], len(self.link.latencies), "" if len(self.link.latencies) == 1 else "s"),
             (x, r.bottom - 1.5 * u), FAINT, "bottomleft", max_w=w)

    def card_log(self, screen, t, r):
        u = t.u
        x, y, w = self.card(screen, t, r, "FAULT LOG  ·  NEWEST FIRST", "F to refresh")
        fl = self.link.faults
        if fl is None:
            text(screen, t.f["body"], "Press F to read the log from the rover", (x, y + 0.6 * u), MUTED, max_w=w)
            return
        if not fl:
            text(screen, t.f["body"], "Empty: no faults since the log was cleared", (x, y + 0.6 * u), GREEN)
            return
        n, tg = 4, 1.2 * u
        tw = (w - (n - 1) * tg) / n
        for i, code in enumerate(fl[:n]):
            c = FAULT_COLOUR.get(code, SLATE)
            tr = pygame.Rect(int(x + i * (tw + tg)), int(y + 0.2 * u), int(tw), int(r.bottom - y - 2.2 * u))
            rrect(screen, PANEL2, tr, 1.1 * u)
            if i == 0:
                rrect(screen, c, tr, 1.1 * u, max(2, int(0.22 * u)))
            chip(screen, t, "F%02d" % code, tr.x + 1.2 * u, tr.y + 1.2 * u, c)
            text(screen, t.f["logname"], FAULT_TEXT.get(code, "Unknown"), (tr.x + 1.2 * u, tr.bottom - 1.2 * u),
                 TEXT if i == 0 else MUTED, "bottomleft", max_w=tr.w - 2.4 * u)

    def keycap(self, screen, t, x, y, h, label, action, lit):
        u = t.u
        f = t.f["key"]
        kw = max(h * 1.15, f.size(label)[0] + 1.8 * u)
        kr = pygame.Rect(int(x), int(y), int(kw), int(h))
        edge = kr.move(0, int(0.35 * u))                       # key "depth"
        rrect(screen, mix(BLUE, BG, 0.4) if lit else (8, 11, 19), edge, 0.8 * u)
        rrect(screen, BLUE if lit else PANEL2, kr, 0.8 * u)
        rrect(screen, mix(BLUE, WHITE, 0.3) if lit else BORDER, kr, 0.8 * u, max(1, int(0.12 * u)))
        text(screen, f, label, kr.center, WHITE if lit else TEXT, "center")
        a = text(screen, t.f["keyact"], action, (kr.right + 1.0 * u, kr.centery), MUTED, "midleft")
        return a.right + 2.4 * u


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--level", type=int, default=LEVELS[DEFAULT_LEVEL], choices=LEVELS,
                    help="starting drive speed in %% (default %(default)s)")
    ap.add_argument("--window", action="store_true", help="a normal window instead of full screen")
    args = ap.parse_args()

    # Window and fonts first: the heartbeat starts with the link, and a slow
    # first frame (> UI_TIMEOUT_S) would pause it and log a needless F01.
    pygame.init()
    ft.init()
    if args.window:
        screen = pygame.display.set_mode(WINDOW_SIZE, pygame.RESIZABLE)
    else:
        screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
    pygame.display.set_caption("Rover remote")
    theme = Theme(screen.get_size())

    link = RoverLink(args.port, ui_timeout=UI_TIMEOUT_S)
    remote = Remote(link, LEVELS.index(args.level))
    remote.draw(screen, theme)          # first frame: gradients and text get cached
    link.touch()
    clock = pygame.time.Clock()
    print("port:", link.port, "- Q or Esc quits.")
    try:
        running = True
        while running:
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    running = False
                elif e.type == pygame.KEYDOWN:
                    running = remote.key(e.key) and running
            screen = pygame.display.get_surface()
            if screen.get_size() != (theme.w, theme.h):     # window resized
                theme = Theme(screen.get_size())
            remote.drive()
            remote.follow_rover()
            remote.draw(screen, theme)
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
