"""Serial link and board tests for the Servo PIL board.

    python tools/servo_link.py status
    python tools/servo_link.py check       # SRV-010 ... SRV-016
    python tools/servo_link.py timing      # float and Q15 control step in the interrupt
    python tools/servo_link.py selftest    # no board needed
"""
import argparse
import binascii
import os
import random
import struct
import sys
import time

SOF = 0xA5
MAX_PAYLOAD = 32
CLOCK_HZ = 48_000_000
BAUD = 115200
ST_VID = 0x0483

PING, GET_STATUS, RESET_STATS, CONTROL_STEP, CONTROL_RESET = 0x01, 0x02, 0x03, 0x04, 0x05
CONTROL_Q15 = 0x06
RESPONSE_FLAG, NACK = 0x80, 0xFF

STATUS_FORMAT = "<IHHHHHHHBB"
STATUS_FIELDS = (
    "uptime_ms", "latency_min", "latency_max", "exec_max", "overruns",
    "uart_errors", "dropped", "bad_frames", "clock_source", "version",
)


class LinkError(Exception):
    pass


def encode(msg_type, seq, payload=b""):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload is limited to 32 bytes")
    body = bytes([len(payload), msg_type, seq]) + payload
    return bytes([SOF]) + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


class Link:
    def __init__(self, port):
        self.port = port
        self.seq = 0

    def _read_exact(self, count, deadline):
        data = b""
        while len(data) < count:
            if time.perf_counter() > deadline:
                return None
            data += self.port.read(count - len(data))
        return data

    def receive(self, timeout):
        """Read one frame: (type, seq, payload), or None on timeout."""
        deadline = time.perf_counter() + timeout
        while True:
            start = self._read_exact(1, deadline)
            if start is None:
                return None
            if start[0] != SOF:
                continue
            head = self._read_exact(3, deadline)
            if head is None:
                return None
            if head[0] > MAX_PAYLOAD:
                continue
            tail = self._read_exact(head[0] + 2, deadline)
            if tail is None:
                return None
            payload, crc = tail[:-2], struct.unpack("<H", tail[-2:])[0]
            if binascii.crc_hqx(head + payload, 0xFFFF) != crc:
                raise LinkError("bad CRC from the board")
            return head[1], head[2], payload

    def exchange(self, msg_type, payload=b"", timeout=0.5):
        """Send a request; return the reply and the round-trip time."""
        self.seq = (self.seq + 1) & 0xFF
        start = time.perf_counter()
        self.port.write(encode(msg_type, self.seq, payload))
        reply = self.receive(timeout)
        elapsed = time.perf_counter() - start
        if reply is None:
            raise LinkError("no response from the board")
        if reply[1] != self.seq:
            raise LinkError("reply has the wrong sequence number")
        return reply[0], reply[2], elapsed

    def request(self, msg_type, payload=b""):
        kind, data, elapsed = self.exchange(msg_type, payload)
        if kind != msg_type | RESPONSE_FLAG:
            raise LinkError(f"unexpected reply: 0x{kind:02X} {data.hex()}")
        return data, elapsed

    def status(self):
        data, _ = self.request(GET_STATUS)
        return dict(zip(STATUS_FIELDS, struct.unpack(STATUS_FORMAT, data)))


def cycles_to_us(cycles):
    return cycles * 1e6 / CLOCK_HZ


def print_status(s):
    print(f"Uptime             : {s['uptime_ms'] / 1000:.3f} s")
    print(f"Clock source       : {'HSE (ST-LINK 8 MHz)' if s['clock_source'] else 'HSI (internal)'}")
    print(f"Interrupt latency  : {cycles_to_us(s['latency_min']):.2f} - {cycles_to_us(s['latency_max']):.2f} µs")
    print(f"Longest tick ISR   : {cycles_to_us(s['exec_max']):.2f} µs")
    print(f"Missed periods     : {s['overruns']}")
    print(f"UART errors / drops: {s['uart_errors']} / {s['dropped']}")
    print(f"Bad frames         : {s['bad_frames']}")


def check(link, seconds):
    results = []

    def report(req, ok, text):
        results.append(ok)
        print(f"[{'PASS' if ok else 'FAIL'}] {req}: {text}")

    link.request(RESET_STATS)
    time.sleep(0.01)

    # Measure timing under continuous traffic. The control steps run inside the
    # tick interrupt; software floating point makes their time depend on the data.
    rng = random.Random(1)
    t0 = time.perf_counter()
    first = link.status()
    t1 = time.perf_counter()
    pings, mismatches, slowest = 0, 0, 0.0
    while time.perf_counter() - t1 < seconds:
        payload = os.urandom(pings % (MAX_PAYLOAD + 1))
        data, elapsed = link.request(PING, payload)
        pings += 1
        mismatches += data != payload
        angles = [rng.uniform(-1, 1) * 10 ** rng.uniform(-6, 0) for _ in range(2)]
        _, elapsed_step = link.request(CONTROL_STEP, struct.pack("<2f", *angles))
        slowest = max(slowest, elapsed, elapsed_step)
    t2 = time.perf_counter()
    last = link.status()
    t3 = time.perf_counter()

    host_ms = ((t2 + t3) / 2 - (t0 + t1) / 2) * 1000
    board_ms = last["uptime_ms"] - first["uptime_ms"]
    error = (board_ms / host_ms - 1) * 100
    report("SRV-010", abs(error) <= 0.5, f"1 kHz rate error {error:+.3f}%")

    jitter = cycles_to_us(last["latency_max"] - last["latency_min"])
    report("SRV-011", jitter <= 5.0, f"jitter {jitter:.2f} µs")
    report("SRV-012", cycles_to_us(last["exec_max"]) <= 500 and last["overruns"] == 0,
           f"ISR time {cycles_to_us(last['exec_max']):.2f} µs, missed periods {last['overruns']}, {pings} control steps")
    report("SRV-015", mismatches == 0 and slowest <= 0.05,
           f"{2 * pings} requests, slowest reply {slowest * 1000:.1f} ms, wrong payloads {mismatches}")

    link.request(CONTROL_RESET)

    # Frames with a bad CRC must be counted and never answered.
    count, answered = 20, 0
    for i in range(count):
        frame = bytearray(encode(PING, i, b"servo"))
        frame[4 + i % 5] ^= 1 << (i % 8)
        link.port.write(bytes(frame))
        answered += link.receive(0.06) is not None
    counted = link.status()["bad_frames"] - last["bad_frames"]
    report("SRV-013", answered == 0 and counted == count,
           f"{count} corrupted frames: {answered} answered, {counted} counted")

    recovered = 0
    whole = encode(PING, 0, b"part")
    for cut in range(1, len(whole)):
        link.port.write(whole[:cut])
        link.port.flush()
        time.sleep(0.05)
        try:
            recovered += link.request(PING, b"ok")[0] == b"ok"
        except LinkError:
            pass
    report("SRV-014", recovered == len(whole) - 1,
           f"recovered from {recovered} of {len(whole) - 1} truncated frames")

    unknown = link.exchange(0x55)[:2]
    bad_length = link.exchange(GET_STATUS, b"x")[:2]
    report("SRV-016", unknown == (NACK, b"\x55\x01") and bad_length == (NACK, b"\x02\x02"),
           "unknown type and bad length were NACKed"
           if unknown[0] == bad_length[0] == NACK else "expected NACK not received")

    final = link.status()
    print()
    print_status(final)
    print(f"\n{sum(results)}/{len(results)} requirements verified")
    return all(results)


def to_q15(angle):
    """Angle in rad to the board's Q15 format (full scale 2 rad)."""
    return max(-32768, min(32767, round(angle * 16384)))


def timing(link, seconds):
    """Compare the interrupt time of the two controllers on the same angles."""
    batch = 6  # requests on the way at once; the board can buffer 128 bytes

    def measure(name, msg_type, make_payload, angles):
        link.request(CONTROL_RESET)
        link.request(RESET_STATS)
        time.sleep(0.01)
        rng = random.Random(1)
        steps, start = 0, time.perf_counter()
        while time.perf_counter() - start < seconds / 6:
            link.port.write(b"".join(
                encode(msg_type, i, make_payload(*angles(rng))) for i in range(batch)))
            for i in range(batch):
                reply = link.receive(0.5)
                if reply is None or reply[:2] != (msg_type | RESPONSE_FLAG, i):
                    raise LinkError(f"unexpected reply during {name}: {reply}")
            steps += batch
        s = link.status()
        print(f"  {name:6s}{steps:6d} steps, ISR at most {cycles_to_us(s['exec_max']):6.2f} µs, "
              f"missed periods {s['overruns']}, UART errors {s['uart_errors']}")
        return s["exec_max"]

    inputs = {
        "zero": lambda rng: (0.0, 0.0),
        "tracking 10 deg": lambda rng: (0.1745, 0.1745 + rng.gauss(0, 0.002)),
        "random +/-0.5 rad": lambda rng: (rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5)),
    }
    worst = {"float": 0, "Q15": 0}
    for title, angles in inputs.items():
        print(title)
        for name, msg_type, pack in (
                ("float", CONTROL_STEP, lambda r, y: struct.pack("<2f", r, y)),
                ("Q15", CONTROL_Q15, lambda r, y: struct.pack("<2h", to_q15(r), to_q15(y)))):
            worst[name] = max(worst[name], measure(name, msg_type, pack, angles))
    link.request(CONTROL_RESET)
    print(f"Worst: float {cycles_to_us(worst['float']):.2f} µs, Q15 {cycles_to_us(worst['Q15']):.2f} µs")


def selftest():
    # The same vector is checked in tests/test_main.c.
    assert binascii.crc_hqx(b"123456789", 0xFFFF) == 0x29B1
    assert encode(PING, 7, b"\x10\x20").hex() == "a50201071020ba81"
    assert struct.calcsize(STATUS_FORMAT) == 20
    print("servo_link selftest: OK")


def find_port():
    from serial.tools import list_ports

    ports = [p.device for p in list_ports.comports() if p.vid == ST_VID]
    if len(ports) != 1:
        found = ", ".join(ports) or "none"
        raise LinkError(f"could not pick an ST-LINK port (found: {found}). Use --port COMx.")
    return ports[0]


def main():
    parser = argparse.ArgumentParser(description="Servo PIL board: link and tests")
    parser.add_argument("command", choices=("status", "check", "timing", "selftest"))
    parser.add_argument("--port", help="e.g. COM9; default: find the ST-LINK")
    parser.add_argument("--seconds", type=float, default=10.0, help="duration of the timing measurement")
    args = parser.parse_args()

    if args.command == "selftest":
        selftest()
        return 0

    import serial

    try:
        with serial.Serial(args.port or find_port(), BAUD, timeout=0.02) as port:
            port.reset_input_buffer()
            link = Link(port)
            if args.command == "status":
                print_status(link.status())
                return 0
            if args.command == "timing":
                timing(link, args.seconds)
                return 0
            return 0 if check(link, args.seconds) else 1
    except (LinkError, serial.SerialException) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
        sys.stderr.reconfigure(encoding="utf-8")
    sys.exit(main())
