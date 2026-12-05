"""Step 1 check: laptop sends CMD frames, the board answers with STATUS and CMD_ECHO.

Safe at any build step: it only ever sends speed 0, steer 0, flags 0 (never ARM).

    .venv/bin/python tools/link_check.py            # finds /dev/cu.usbmodem* itself
    .venv/bin/python tools/link_check.py --port /dev/cu.usbmodem1102

Checks (all must PASS):
  1. CMD frames at 50 Hz for --seconds: every CMD gets a CMD_ECHO with matching
     speed/steer/flags/SEQ, STATUS arrives at ~10 Hz, rover crc/seq errors stay 0.
  2. 3 CMDs with a corrupted CRC: rover crc_errors goes up by exactly 3, no echo.
  3. A SEQ jump of 5: rover seq_errors goes up by exactly 1.
"""
import argparse
import glob
import sys
import time

import serial  # pyserial

sys.path.insert(0, __file__.rsplit("/", 1)[0])
import protocol as P  # noqa: E402


def find_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        sys.exit("No /dev/cu.usbmodem* port. Is the board's SDA USB port plugged into this Mac?")
    return ports[0]


class Link:
    def __init__(self, port: str):
        self.ser = serial.Serial(port, 115200, timeout=0)
        self.parser = P.Parser()
        self.seq = 0
        self.status = None
        self.n_status = 0
        self.echoes = []

    def send(self, frame_id: int, data: bytes = b"", corrupt_crc: bool = False, seq=None):
        if seq is not None:
            self.seq = seq & 0xFF
        raw = bytearray(P.encode(frame_id, self.seq, data))
        if corrupt_crc:
            raw[-1] ^= 0xFF
        self.ser.write(raw)
        if not corrupt_crc:
            # A corrupted frame never reaches the rover's SEQ check, so it must not
            # use up a SEQ number (otherwise the next good frame looks like a gap).
            self.seq = (self.seq + 1) & 0xFF

    def pump(self, seconds: float = 0.0):
        end = time.monotonic() + seconds
        while True:
            for f in self.parser.feed(self.ser.read(4096)):
                if f.id == P.ID_STATUS:
                    self.status = P.decode_status(f.data)
                    self.n_status += 1
                elif f.id == P.ID_CMD_ECHO:
                    self.echoes.append(P.decode_cmd_echo(f.data))
            if time.monotonic() >= end:
                return
            time.sleep(0.002)

    def wait_status(self, timeout: float = 1.0):
        n = self.n_status
        end = time.monotonic() + timeout
        while self.n_status == n and time.monotonic() < end:
            self.pump(0.01)
        return self.status


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=5.0)
    args = ap.parse_args()
    port = args.port or find_port()
    print("port:", port)
    link = Link(port)
    results = []

    def report(ok: bool, what: str):
        results.append(ok)
        print("PASS" if ok else "FAIL", "-", what)

    link.pump(0.3)                        # let boot output and any old bytes drain
    start = link.wait_status(1.0)
    report(start is not None, "STATUS frames arriving from the board")
    if start is None:
        print("No STATUS in 1 s. Check: right port, board flashed with step 1, green LED blinking.")
        return 1
    print("  first STATUS:", start)
    crc0, seq0 = start["crc_errors"], start["seq_errors"]
    laptop_crc0 = link.parser.crc_errors   # opening the port can land mid-frame; count from here

    # 1. Heartbeat-rate CMDs, all zero.
    link.echoes.clear()
    n_status0 = link.n_status
    sent_seqs = []
    t_end = time.monotonic() + args.seconds
    next_t = time.monotonic()
    while time.monotonic() < t_end:
        sent_seqs.append(link.seq)
        link.send(P.ID_CMD, P.cmd_payload(0, 0, 0))
        next_t += 0.02
        link.pump(max(0.0, next_t - time.monotonic()))
    link.pump(0.3)
    echo_seqs = [e["rx_seq"] for e in link.echoes]
    ok_fields = all(e["speed"] == 0 and e["steer"] == 0 and e["flags"] == 0 for e in link.echoes)
    status_rate = (link.n_status - n_status0) / (args.seconds + 0.3)
    report(echo_seqs == sent_seqs and ok_fields,
           "every CMD echoed back correctly (%d sent, %d echoed)" % (len(sent_seqs), len(echo_seqs)))
    report(8.0 <= status_rate <= 12.0, "STATUS rate %.1f Hz (expect ~10)" % status_rate)
    st = link.wait_status()
    report(st["crc_errors"] == crc0 and st["seq_errors"] == seq0,
           "no new rover crc/seq errors during clean traffic (crc %d, seq %d)" % (st["crc_errors"], st["seq_errors"]))
    report(link.parser.crc_errors == laptop_crc0, "no CRC errors in frames from the board (laptop side)")
    if len(link.echoes) >= 2:
        span_ms = link.echoes[-1]["rover_ms"] - link.echoes[0]["rover_ms"]
        print("  rover clock: %d ms between first and last echo, laptop sent over %.0f ms"
              % (span_ms, 1000 * 0.02 * (len(link.echoes) - 1)))

    # 2. Corrupted CRC: dropped and counted, never acted on.
    link.echoes.clear()
    for _ in range(3):
        link.send(P.ID_CMD, P.cmd_payload(0, 0, 0), corrupt_crc=True)
        link.pump(0.02)
    link.send(P.ID_CMD, P.cmd_payload(0, 0, 0))          # one good frame after
    link.pump(0.2)
    st = link.wait_status()
    report(st["crc_errors"] - crc0 == 3, "3 corrupted frames -> rover crc_errors +%d (expect +3)" % (st["crc_errors"] - crc0))
    report(len(link.echoes) == 1, "corrupted frames not echoed (%d echo, expect 1 for the good frame)" % len(link.echoes))

    # 3. SEQ gap of 5.
    link.send(P.ID_CMD, P.cmd_payload(0, 0, 0))
    link.pump(0.02)
    link.send(P.ID_CMD, P.cmd_payload(0, 0, 0), seq=link.seq + 5)
    link.pump(0.2)
    st = link.wait_status()
    report(st["seq_errors"] - seq0 == 1, "SEQ jump of 5 -> rover seq_errors +%d (expect +1)" % (st["seq_errors"] - seq0))

    print("final STATUS:", st)
    print("ALL PASS" if all(results) else "SOME CHECKS FAILED")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
