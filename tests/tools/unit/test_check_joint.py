"""Runs check_joint against a simulated joint and a simulated supply.

The joint speaks the real packet format, the supply real SCPI over TCP.
"""
import argparse
import cmath
import json
import math
import socketserver
import struct
import threading

import crcmod
import pytest

from bd_tools.bin import check_joint

R = 1.53 / 2  # ohm per phase
TURN = 2 * math.pi


class Bench:
    """Supply, board, motor and encoder, always settled."""

    def __init__(self):
        self.volts, self.limit, self.on = 48.0, 3.0, False
        self.duty = [0.0] * 3
        self.extra = [0.0] * 3  # ohm in series with each phase
        self.rotor = 0.0  # electrical angle
        self.stuck_at = math.inf
        self.short = self.deaf = self.dumb_supply = False
        self.most_volts = 0.0

    def currents(self):
        g = [1 / (R + x) for x in self.extra]
        star = sum(d * k for d, k in zip(self.duty, g)) / sum(g)
        return [
            (d - star) * k * self.volts * self.on for d, k in zip(self.duty, g)
        ]

    def settle(self):
        self.most_volts = max(self.most_volts, self.volts * self.on)
        i = self.currents()
        field = sum(a * cmath.exp(1j * TURN * k / 3) for k, a in enumerate(i))
        if abs(field) > 0.3:
            step = math.remainder(cmath.phase(field) - self.rotor, TURN)
            self.rotor = min(self.rotor + step, self.stuck_at)

    def amps(self):
        if not self.on:
            return 0.0
        if self.short:
            return self.limit
        return 0.08 + sum(d * i for d, i in zip(self.duty, self.currents()))

    def angle(self):
        """Encoder beside the magnet: right only once per half turn."""
        t = self.rotor / check_joint.E_REVS
        return t + math.atan2(
            1.5 * math.sin(2 * t), 3.5 - 1.5 * math.cos(2 * t)
        )


class JointPort:
    """Serial port with the joint behind it."""

    crc = staticmethod(crcmod.predefined.mkCrcFun("crc-16"))

    def __init__(self, bench):
        self.bench, self.out = bench, b""

    def reset_input_buffer(self):
        self.out = b""

    def read(self, n=1):
        data, self.out = self.out[:n], self.out[n:]
        return data

    def write(self, packet):
        b = self.bench
        board, code, addr, count = struct.unpack("<BBHB", packet[7:12])
        assert self.crc(packet[5:-2]) == struct.unpack("<H", packet[-2:])[0]
        data, reply = packet[12:-2], b""
        if b.deaf:
            return
        if code == 1:
            value = {0x3000: b.angle, 0x3004: lambda: b.volts * b.on}[addr]()
            reply = struct.pack("<f", value)
        elif addr == 0x2003:
            assert count == 3
            b.duty = list(struct.unpack("<fff", data))
            b.settle()
        else:
            assert (addr, data) in ((0x2000, b"\1"), (0x1030, b"\xe8\3"))
        body = struct.pack("<BBH", board, code, 0) + reply
        body = struct.pack("<H", len(body)) + body
        head = struct.pack("<BBBH", 0xFF, 0xFE, 1, len(body))
        self.out += head + body + struct.pack("<H", self.crc(body))


class Scpi(socketserver.StreamRequestHandler):
    def handle(self):
        b = self.server.bench
        for line in self.rfile:
            word, _, value = line.decode().strip().partition(" ")
            if word == "OUTP":
                b.on = value == "ON"
                b.settle()
            elif word == "VOLT" and not b.dumb_supply:
                b.volts = float(value)
            elif word == "CURR":
                b.limit = float(value)
            elif word.endswith("?"):
                answer = {
                    "*IDN?": "Simulated supply",
                    "VOLT?": b.volts,
                    "CURR?": b.limit,
                    "OUTP?": int(b.on),
                    "MEAS:VOLT?": b.volts * b.on * (0.1 if b.short else 1),
                    "MEAS:CURR?": round(b.amps(), 3),
                }[word]
                self.wfile.write(f"{answer}\n".encode())


@pytest.fixture
def bench(monkeypatch, tmp_path):
    bench = Bench()
    monkeypatch.setattr(check_joint.time, "sleep", lambda s: None)
    monkeypatch.setattr(
        check_joint.serial, "Serial", lambda **_: JointPort(bench)
    )
    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), Scpi)
    server.daemon_threads = True
    server.bench = bench
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def go():
        log = tmp_path / "log.jsonl"
        args = argparse.Namespace(
            serial="joint",
            supply="127.0.0.1:%d" % server.server_address[1],
            baud_rate=1000000,
            supply_baud=9600,
            volts=12.0,
            amps=0.5,
            log=str(log),
        )
        code = 0
        try:
            check_joint.action(args)
        except SystemExit as e:
            code = e.code
        assert not bench.on, "supply left on"
        assert bench.most_volts <= 12.0, "motor saw more than 12 V"
        row = json.loads(log.read_text())
        assert row["pass"] == (code == 0)
        return row["pass"], row["checks"][-1]

    bench.go = go
    yield bench
    server.shutdown()
    server.server_close()


def test_good_joint_passes(bench):
    passed, last = bench.go()
    assert passed and last[0] == "spin back"
    assert bench.duty == [0.0] * 3


@pytest.mark.parametrize("phase", range(3))
@pytest.mark.parametrize("ohm", (0.3, 1e6))
def test_bad_solder_joint_is_named(bench, phase, ohm):
    bench.extra[phase] = ohm
    passed, last = bench.go()
    assert not passed and last[0] == "phases"
    assert last[2].endswith("joint of " + "ABC"[phase])


def test_small_differences_pass(bench):
    bench.extra = [0.0, 0.03, 0.06]
    assert bench.go()[0]


def test_no_motor(bench):
    bench.extra = [1e6] * 3
    passed, last = bench.go()
    assert not passed and last[0] == "phases"


def test_jammed_gearbox(bench):
    bench.stuck_at = 10 * TURN
    passed, last = bench.go()
    assert not passed and last[0] == "spin"


def test_short_on_the_bus(bench):
    bench.short = True
    passed, last = bench.go()
    assert not passed and "limit" in last[2]


def test_supply_that_ignores_the_voltage_stays_off(bench):
    bench.dumb_supply = True
    passed, last = bench.go()
    assert not passed and "48.0 V" in last[2] and bench.most_volts == 0


def test_silent_joint_gets_no_power(bench):
    bench.deaf = True
    passed, last = bench.go()
    assert not passed and "answer" in last[2] and bench.most_volts == 0


def test_crash_switches_the_supply_off(bench, monkeypatch):
    def crash(self):
        raise KeyboardInterrupt

    monkeypatch.setattr(check_joint.Joint, "volts", crash)
    with pytest.raises(KeyboardInterrupt):
        bench.go()
    assert not bench.on
