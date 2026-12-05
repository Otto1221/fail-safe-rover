"""Laptop side of the rover link protocol (same format as source/common/protocol.c).

    0xAA | ID_hi | ID_lo | LEN (0..8) | SEQ | DATA[LEN] | CRC16_hi | CRC16_lo

11-bit ID, CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over ID_hi..DATA.
Multi-byte payload fields are big-endian.

Self-test (same vectors as host_tests/test_protocol.c):
    python3 tools/protocol.py --selftest
"""
import struct
import sys
from typing import List, NamedTuple, Optional

SOF = 0xAA
MAX_DATA = 8
ID_MAX = 0x7FF

ID_CMD = 0x100
ID_STATUS = 0x200
ID_LATENCY = 0x210
ID_FAULT_REQ = 0x300
ID_FAULT_RESP = 0x301
ID_INJ_HANG = 0x700
ID_SET_NEUTRAL = 0x701
ID_CMD_ECHO = 0x7F0  # debug: the CMD as the rover decoded it
ID_SERVO_ECHO = 0x7F1  # debug: pulse L, pulse R, neutral L, neutral R (us)
ID_ULTRA_ECHO = 0x7F2  # debug: last echo us, pings, echoes, timeouts

FLAG_ARM = 0x01
FLAG_ESTOP = 0x02
FLAG_CLEAR_FAULT = 0x04

STATE_NAMES = {0: "BOOT", 1: "DISARMED", 2: "DRIVING", 3: "OBSTACLE_TURN",
               4: "SAFE_STOP", 5: "LATCHED_FAULT"}
FAULT_NAMES = {0: "none", 1: "F01 HB_TIMEOUT", 2: "F02 CRC_ERRORS", 3: "F03 SEQ_GAP",
               4: "F04 OBSTACLE", 5: "F05 WATCHDOG_RESET", 6: "F06 UART_HW_ERROR",
               8: "F08 ULTRASONIC_TIMEOUT", 9: "F09 ESTOP"}
DISTANCE_NONE = 0xFFFF


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(frame_id: int, seq: int, data: bytes = b"") -> bytes:
    if not 0 <= frame_id <= ID_MAX:
        raise ValueError("ID must fit in 11 bits")
    if len(data) > MAX_DATA:
        raise ValueError("at most 8 data bytes")
    body = bytes([frame_id >> 8, frame_id & 0xFF, len(data), seq & 0xFF]) + bytes(data)
    c = crc16(body)
    return bytes([SOF]) + body + bytes([c >> 8, c & 0xFF])


class Frame(NamedTuple):
    id: int
    seq: int
    data: bytes


class Parser:
    """Byte-at-a-time parser, same states and resync rules as protocol.c."""
    HUNT, ID_HI, ID_LO, LEN, SEQ, DATA, CRC_HI, CRC_LO = range(8)

    def __init__(self) -> None:
        self.state = self.HUNT
        self.crc_errors = 0
        self.len_errors = 0
        self.frames_ok = 0
        self._body = bytearray()
        self._len = 0
        self._crc_hi = 0

    def _bad_header(self, b: int) -> None:
        self.len_errors += 1
        self.state = self.ID_HI if b == SOF else self.HUNT

    def feed(self, data: bytes) -> List[Frame]:
        out = []
        for b in data:
            frame = self._byte(b)
            if frame is not None:
                out.append(frame)
        return out

    def _byte(self, b: int) -> Optional[Frame]:
        s = self.state
        if s == self.HUNT:
            if b == SOF:
                self.state = self.ID_HI
        elif s == self.ID_HI:
            if b > (ID_MAX >> 8):
                self._bad_header(b)
            else:
                self._body = bytearray([b])
                self.state = self.ID_LO
        elif s == self.ID_LO:
            self._body.append(b)
            self.state = self.LEN
        elif s == self.LEN:
            if b > MAX_DATA:
                self._bad_header(b)
            else:
                self._len = b
                self._body.append(b)
                self.state = self.SEQ
        elif s == self.SEQ:
            self._body.append(b)
            self.state = self.DATA if self._len else self.CRC_HI
        elif s == self.DATA:
            self._body.append(b)
            if len(self._body) >= 4 + self._len:
                self.state = self.CRC_HI
        elif s == self.CRC_HI:
            self._crc_hi = b
            self.state = self.CRC_LO
        elif s == self.CRC_LO:
            self.state = self.HUNT
            if ((self._crc_hi << 8) | b) != crc16(bytes(self._body)):
                self.crc_errors += 1
                return None
            self.frames_ok += 1
            body = bytes(self._body)
            return Frame((body[0] << 8) | body[1], body[3], body[4:])
        return None


# ---- payload helpers -------------------------------------------------------

def cmd_payload(speed: int, steer: int, flags: int) -> bytes:
    speed = max(-100, min(100, int(speed)))
    steer = max(-100, min(100, int(steer)))
    return struct.pack(">bbB", speed, steer, flags & 0xFF)


def decode_status(data: bytes) -> dict:
    state, fault, dist, crc_err, seq_err = struct.unpack(">BBHHH", data[:8])
    return {"state": state, "state_name": STATE_NAMES.get(state, "?%d" % state),
            "fault": fault, "fault_name": FAULT_NAMES.get(fault, "F%02d" % fault),
            "distance_mm": None if dist == DISTANCE_NONE else dist,
            "crc_errors": crc_err, "seq_errors": seq_err}


def decode_servo_echo(data: bytes) -> dict:
    pl, pr, nl, nr = struct.unpack(">HHHH", data[:8])
    return {"pulse_l": pl, "pulse_r": pr, "neutral_l": nl, "neutral_r": nr}


def set_neutral_payload(side: int, pulse_us: int) -> bytes:
    return struct.pack(">BH", side, pulse_us)


def decode_ultra_echo(data: bytes) -> dict:
    echo_us, pings, echoes, timeouts = struct.unpack(">HHHH", data[:8])
    return {"last_echo_us": echo_us, "pings": pings, "echoes": echoes, "timeouts": timeouts}


def decode_latency(data: bytes) -> dict:
    """LATENCY (sent on each SAFE_STOP): stop_latency_ms = fault condition (heartbeat
    deadline, or CRC burst seen) -> first neutral pulse; since_cmd_ms = last CMD -> neutral."""
    lat = struct.unpack(">H", data[:2])[0]
    since = struct.unpack(">H", data[2:4])[0] if len(data) >= 4 else None
    return {"stop_latency_ms": lat, "since_cmd_ms": None if since == 0xFFFF else since}


def decode_fault_resp(data: bytes) -> List[int]:
    """FAULT_RESP: up to 4 fault codes, newest first."""
    return list(data[:4])


def decode_cmd_echo(data: bytes) -> dict:
    speed, steer, flags, rx_seq, ms = struct.unpack(">bbBBI", data[:8])
    return {"speed": speed, "steer": steer, "flags": flags, "rx_seq": rx_seq, "rover_ms": ms}


# ---- self-test ---------------------------------------------------------------

KNOWN_CMD = bytes([0xAA, 0x01, 0x00, 0x03, 0x07, 0x32, 0xF6, 0x01, 0xF4, 0xD3])


def selftest() -> int:
    fails = 0

    def check(cond: bool, what: str) -> None:
        nonlocal fails
        if not cond:
            fails += 1
            print("FAIL:", what)

    check(crc16(b"123456789") == 0x29B1, "CRC check value 0x29B1")
    check(encode(ID_CMD, 7, cmd_payload(50, -10, FLAG_ARM)) == KNOWN_CMD, "known CMD frame bytes (same as C test)")
    p = Parser()
    garbage = bytes([0x00, 0x13, 0xAA, 0xFF, 0x55, 0xAA, 0x01, 0x00, 0xAA, 0x37])
    frames = p.feed(garbage + KNOWN_CMD)
    check(len(frames) == 1 and frames[0] == Frame(ID_CMD, 7, bytes([0x32, 0xF6, 0x01])), "resync after garbage")
    bad = bytearray(KNOWN_CMD)
    bad[-1] ^= 1
    check(p.feed(bytes(bad)) == [] and p.crc_errors == 1, "bad CRC dropped and counted")
    for frame_id in (0, 0x100, 0x7FF):
        for n in range(9):
            data = bytes(((i * 37) & 0xFF) ^ 0xAA for i in range(n))
            got = p.feed(encode(frame_id, n, data))
            check(got == [Frame(frame_id, n, data)], "round trip id=%#x len=%d" % (frame_id, n))
    check(decode_latency(bytes([0, 12, 0, 112])) == {"stop_latency_ms": 12, "since_cmd_ms": 112}, "decode LATENCY")
    check(decode_fault_resp(bytes([9, 1, 3])) == [9, 1, 3], "decode FAULT_RESP")
    print("protocol.py selftest:", "FAIL (%d)" % fails if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    print(__doc__)
