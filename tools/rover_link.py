"""Shared laptop-side link to the rover: heartbeat sender + frame reader threads.

The laptop is only the input device: it sends what the operator wants
(speed, steer, flags) and shows what the rover reports. All decisions are made
on the board.
"""
import glob
import sys
import threading
import time
from typing import Optional

import serial  # pyserial

import protocol as P

CMD_PERIOD_S = 0.02  # 50 Hz heartbeat
RECONNECT_S = 0.5    # USB unplugged: try to reopen the port this often


def find_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        sys.exit("No /dev/cu.usbmodem* port. Is the board's SDA USB port plugged into this Mac?")
    return ports[0]


class RoverLink:
    def __init__(self, port: Optional[str] = None, baud: int = 115200,
                 ui_timeout: Optional[float] = None):
        self.port = port or find_port()
        self.baud = baud
        self.ser = serial.Serial(self.port, baud, timeout=0.01)
        # USB cable pulled: the port disappears. Both threads keep running; the
        # sender reopens the same port every RECONNECT_S until it is back.
        self.connected = True
        self.reconnects = 0
        self._next_try = 0.0
        self.parser = P.Parser()
        self._lock = threading.Lock()
        self._seq = 0
        # What the operator wants. The sender thread reads these every 20 ms.
        self.speed = 0
        self.steer = 0
        self.flags = 0
        self.heartbeat = True      # False = stop sending CMD (simulated link loss)
        # Dead-man for GUI tools: if the UI hasn't called touch() for ui_timeout
        # seconds (window frozen), stop the heartbeat instead of repeating the
        # last command. The rover then stops on its own (heartbeat timeout).
        self.ui_timeout = ui_timeout
        self._ui_touch = time.monotonic()
        # Latest things the rover told us.
        self.status = None
        self.status_time = 0.0
        self.servo = None
        self.ultra = None          # ultrasonic debug counters
        self.latency = None        # last LATENCY frame, decoded
        self.latencies = []        # every LATENCY frame since start: (laptop time, decoded)
        self.faults = None         # last FAULT_RESP: fault codes, newest first
        self.faults_time = 0.0
        self.n_status = 0
        self._stop = threading.Event()
        self._tx = threading.Thread(target=self._tx_loop, daemon=True)
        self._rx = threading.Thread(target=self._rx_loop, daemon=True)
        self._tx.start()
        self._rx.start()

    # ---- sending ----------------------------------------------------------
    def send(self, frame_id: int, data: bytes = b"") -> None:
        with self._lock:
            if self._write(P.encode(frame_id, self._seq, data)):
                self._seq = (self._seq + 1) & 0xFF

    def _write(self, raw: bytes) -> bool:
        """Write while holding self._lock. False if the port is gone."""
        if not self.connected:
            return False
        try:
            self.ser.write(raw)
            return True
        except (serial.SerialException, OSError):
            self._drop()
            return False

    def _drop(self) -> None:
        """The USB device went away (cable pulled). Call with self._lock held."""
        self.connected = False
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass
        self._next_try = time.monotonic() + RECONNECT_S

    def _reconnect(self) -> None:
        """Sender thread, while unplugged: reopen the same port every RECONNECT_S."""
        with self._lock:
            if self.connected or time.monotonic() < self._next_try:
                return
            self._next_try = time.monotonic() + RECONNECT_S
            try:
                ser = serial.Serial(self.port, self.baud, timeout=0.01)
            except (serial.SerialException, OSError):
                return
            self.ser = ser
            self.parser = P.Parser()
            self.connected = True
            self.reconnects += 1

    def set_cmd(self, speed: int, steer: int, flags: Optional[int] = None) -> None:
        self.speed, self.steer = int(speed), int(steer)
        if flags is not None:
            self.flags = flags

    def set_neutral(self, side: int, pulse_us: int) -> None:
        self.send(P.ID_SET_NEUTRAL, P.set_neutral_payload(side, pulse_us))

    def send_corrupt_cmd(self, speed: Optional[int] = None, steer: Optional[int] = None,
                         flags: Optional[int] = None) -> None:
        """Test only: one CMD with a broken CRC (by default carrying the current
        speed/steer/flags). Doesn't use up a SEQ number, because the rover drops
        it before its SEQ check."""
        sp = self.speed if speed is None else speed
        st = self.steer if steer is None else steer
        fl = self.flags if flags is None else flags
        with self._lock:
            raw = bytearray(P.encode(P.ID_CMD, self._seq, P.cmd_payload(sp, st, fl)))
            raw[-1] ^= 0x01
            self._write(bytes(raw))

    def skip_seq(self, n: int) -> None:
        """Test only: jump the SEQ counter (the rover should count one sequence error)."""
        with self._lock:
            self._seq = (self._seq + n) & 0xFF

    def touch(self) -> None:
        """GUI tools: call every frame (see ui_timeout)."""
        self._ui_touch = time.monotonic()

    def inj_hang(self) -> None:
        """Test only: the rover's code hangs on purpose. Its watchdog should reset
        it ~0.25 s later, and it comes back in LATCHED_FAULT with F05."""
        self.send(P.ID_INJ_HANG)

    def request_faults(self) -> None:
        """Ask for the fault log; the answer lands in self.faults."""
        self.send(P.ID_FAULT_REQ)

    def _tx_loop(self) -> None:
        next_t = time.monotonic()
        while not self._stop.is_set():
            ui_ok = self.ui_timeout is None or time.monotonic() - self._ui_touch < self.ui_timeout
            if not self.connected:
                self._reconnect()
            elif self.heartbeat and ui_ok:
                self.send(P.ID_CMD, P.cmd_payload(self.speed, self.steer, self.flags))
            next_t += CMD_PERIOD_S
            delay = next_t - time.monotonic()
            if delay < -0.1:               # fell far behind (laptop busy): don't burst
                next_t = time.monotonic()
            self._stop.wait(max(0.0, delay))

    # ---- receiving --------------------------------------------------------
    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            if not self.connected:
                self._stop.wait(0.05)          # the sender thread reconnects
                continue
            ser = self.ser
            try:
                data = ser.read(256)
            except Exception:                  # unplugged (or closed under us): any error here
                with self._lock:
                    if self.ser is ser and self.connected:
                        self._drop()
                continue
            for f in self.parser.feed(data):
                if f.id == P.ID_STATUS:
                    self.status = P.decode_status(f.data)
                    self.status_time = time.monotonic()
                    self.n_status += 1
                elif f.id == P.ID_SERVO_ECHO:
                    self.servo = P.decode_servo_echo(f.data)
                elif f.id == P.ID_ULTRA_ECHO:
                    self.ultra = P.decode_ultra_echo(f.data)
                elif f.id == P.ID_LATENCY:
                    self.latency = P.decode_latency(f.data)
                    self.latencies.append((time.monotonic(), self.latency))
                elif f.id == P.ID_FAULT_RESP:
                    self.faults = P.decode_fault_resp(f.data)
                    self.faults_time = time.monotonic()

    def link_age(self) -> float:
        """Seconds since the last STATUS from the rover."""
        return time.monotonic() - self.status_time if self.status_time else float("inf")

    def close(self) -> None:
        """Stop commanding motion, then stop the heartbeat (the rover stops on its own)."""
        self.set_cmd(0, 0, 0)
        time.sleep(0.1)
        self._stop.set()
        self._tx.join(timeout=1)
        self._rx.join(timeout=1)
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass
