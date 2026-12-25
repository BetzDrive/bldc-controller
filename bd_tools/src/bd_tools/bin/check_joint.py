#!/usr/bin/env python3
"""First powered spin of a compact joint, run by the computer (build step 14).

The joint is on USB through the programming probe, a bench supply feeds J1 and
the output is free to turn. The supply is switched on by this script only and
off again at the end, whatever happens.

What the joint firmware has to answer, all in docs/protocol_v3.md: register
read and write (0x01, 0x02) for board ID 0, without enumeration, and the
registers 0x1030 (watchdog), 0x2000 (control mode 1), 0x2003 to 0x2005 (raw
phase duty), 0x3000 (output angle) and 0x3004 (supply voltage).
"""
import argparse
import json
import math
import signal
import sys
import time

import serial

from bd_tools import boards, comms

POLE_PAIRS, GEAR = 7, 4  # GL30 motor, 4:1 planetary, encoder on the output
E_REVS = POLE_PAIRS * GEAR  # electrical turns for one turn of the output
VOLTS, AMPS = 12.0, 0.5  # the GL30 is a 12 V winding
MAX_IDLE = 0.2  # A, board alone
# 1.8 W is 1.25 A in the GL30 (1.53 ohm between phases), rated for 2.1 A
TEST_WATTS = 1.8
MAX_DUTY = 0.3
# A solder joint with 0.2 ohm too much draws 15 % less than the other two
BALANCE = 0.85
STEPS, STEP_TIME = 24, 0.02  # per electrical turn: 13 s for the output turn
JOINT = [0]  # board ID 0 is "whoever is there": USB has one joint on it
ERRORS = (comms.ProtocolError, comms.MalformedPacketError)


class CheckFailed(Exception):
    pass


class Supply:
    """Bench supply with plain SCPI commands, on its selected output.

    address: host:port, a serial port, or /dev/usbtmc0
    """

    def __init__(self, address, baud_rate=9600):
        self._tmc = address.startswith("/dev/usbtmc")
        if self._tmc:
            self._io = open(address, "r+b", buffering=0)
        else:
            url = address if address[0] == "/" else "socket://" + address
            self._io = serial.serial_for_url(url, baud_rate, timeout=1)
        self._limit = 0.0

    def send(self, command):
        self._io.write((command + "\n").encode())

    def ask(self, command):
        self.send(command)
        raw = self._io.read(4096) if self._tmc else self._io.readline()
        if not raw:
            raise CheckFailed(f"supply does not answer {command}")
        return raw.decode().strip()

    def setup(self, volts, amps):
        self.send("OUTP OFF")
        self.send(f"VOLT {volts:.2f}")
        self.send(f"CURR {amps:.2f}")
        # Read back before switching on: a supply that ignores a command may
        # still be set to 48 V.
        got = float(self.ask("VOLT?")), float(self.ask("CURR?"))
        if abs(got[0] - volts) > 0.05 or abs(got[1] - amps) > 0.02:
            raise CheckFailed(f"supply is set to {got[0]} V, {got[1]} A")
        self._limit = amps

    def on(self):
        self.send("OUTP ON")

    def off(self):
        self.send("OUTP OFF")
        return self.ask("OUTP?").upper() in ("0", "OFF")

    def volts(self):
        return float(self.ask("MEAS:VOLT?"))

    def amps(self):
        amps = float(self.ask("MEAS:CURR?"))
        if amps > 0.95 * self._limit:
            raise CheckFailed(f"supply is at its limit, {amps:.2f} A")
        return amps


class Joint:
    def __init__(self, client):
        self._client = client

    def _retry(self, call, *args):
        for _ in range(5):
            try:
                return call(*args)
            except ERRORS as e:
                error = e
                self._client.resetInputBuffer()
        raise CheckFailed(f"joint does not answer: {error}")

    def angle(self):
        return self._retry(self._client.getRotorPosition, JOINT)[0]

    def volts(self):
        return self._retry(self._client.getVoltage, JOINT)[0]

    def watchdog(self, ms):
        self._retry(self._client.setWatchdogTimeout, JOINT, [ms])

    def field(self, turns, duty):
        """Points the motor field at an electrical angle, in turns."""
        duties = [
            duty * (1 + math.cos(2 * math.pi * (turns - k / 3))) / 2
            for k in range(3)
        ]
        self._retry(boards.driveMotor, self._client, JOINT, duties, "phase")


def run(joint, supply, volts=VOLTS, amps=AMPS):
    """Yields (check, passed, text). Stop at the first one that fails."""
    joint.angle()
    joint.watchdog(1000)  # the motor stops when this computer goes away
    joint.field(0, 0)
    yield "joint", True, "answers on USB"

    supply.setup(volts, amps)
    supply.on()
    time.sleep(0.5)
    idle, out = supply.amps(), supply.volts()
    ok = idle < MAX_IDLE and abs(out - volts) < 0.03 * volts
    yield "board", ok, f"{out:.2f} V, {idle:.3f} A with the motor off"

    seen = joint.volts()
    ok = abs(seen - out) < 0.05 * out
    yield "voltage", ok, f"joint reads {seen:.2f} V, supply {out:.2f} V"

    draws, duty = [0.0] * 3, 0.0
    while max(draws) < TEST_WATTS / volts and duty < MAX_DUTY:
        duty += 0.02
        for k in range(3):
            joint.field(k / 3, duty)
            time.sleep(0.3)
            draws[k] = supply.amps() - idle
    ok = max(draws) >= TEST_WATTS / volts
    ok = ok and min(draws) > BALANCE * max(draws)
    text = ", ".join(f"{p} {d:.3f} A" for p, d in zip("ABC", draws))
    if not ok:
        text += f". Check the solder joint of {'ABC'[draws.index(min(draws))]}"
    yield "phases", ok, text

    joint.field(0, duty)
    time.sleep(0.3)
    for name, way in (("spin", 1), ("spin back", -1)):
        last, moves = joint.angle(), []
        for step in range(1, E_REVS * STEPS + 1):
            joint.field(way * step / STEPS, duty)
            time.sleep(STEP_TIME)
            if step % STEPS == 0:
                supply.amps()  # stops at the limit
                now = joint.angle()
                moves.append(math.remainder(now - last, 2 * math.pi))
                last = now
        # The side-mounted encoder is not corrected yet and reads up to 2.5
        # times too fast or too slow, but a whole turn is a whole turn. One
        # skipped pole pair is 0.22 rad.
        pole = 2 * math.pi / E_REVS
        travel, least = abs(sum(moves)), min(map(abs, moves))
        ok = abs(travel - 2 * math.pi) < pole / 2 and least > 0.2 * pole
        yield name, ok, (
            f"output turned {math.degrees(sum(moves)):+.1f} deg, "
            f"slowest pole pair {least / pole:.2f} of nominal"
        )


def action(args):
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    supply = Supply(args.supply, args.supply_baud)
    name = supply.ask("*IDN?")
    print("Supply:", name)
    port = serial.Serial(
        port=args.serial, baudrate=args.baud_rate, timeout=0.1
    )
    joint = Joint(comms.BLDCControllerClient(port))
    log, passed = [], False
    try:
        for check in run(joint, supply, args.volts, args.amps):
            log.append(check)
            print("PASS" if check[1] else "FAIL", *check[::2], sep="  ")
            if not check[1]:
                break
        else:
            passed = True
    except CheckFailed as e:
        log.append(("stopped", False, str(e)))
        print("FAIL  stopped ", e)
    finally:
        # Supply first: it is the one that has to go off.
        off = False
        try:
            off = supply.off()
        finally:
            print(
                "Supply is off." if off else "SWITCH THE SUPPLY OFF BY HAND!"
            )
            try:
                joint.field(0, 0)
            except CheckFailed:
                pass
    if args.log:
        with open(args.log, "a") as f:
            when = time.strftime("%Y-%m-%dT%H:%M:%S")
            row = {"time": when, "supply": name, "pass": passed, "checks": log}
            f.write(json.dumps(row) + "\n")
    print("Joint passed." if passed else "Joint FAILED.")
    if not (passed and off):
        sys.exit(1)


def parser_args():
    parser = argparse.ArgumentParser(
        description="First powered spin of a joint, with a bench supply."
    )
    parser.add_argument("serial", type=str, help="Serial port of the joint")
    parser.add_argument(
        "supply",
        type=str,
        help="Bench supply: host:port, a serial port or /dev/usbtmc0",
    )
    parser.add_argument("--baud_rate", type=int, help="Joint baud rate")
    parser.add_argument("--supply_baud", type=int, help="Supply baud rate")
    parser.add_argument("--volts", type=float, help="Supply voltage, 8 to 15")
    parser.add_argument("--amps", type=float, help="Supply limit, up to 1")
    parser.add_argument("--log", type=str, help="Append the result to a file")
    parser.set_defaults(
        baud_rate=comms.COMM_DEFAULT_BAUD_RATE,
        supply_baud=9600,
        volts=VOLTS,
        amps=AMPS,
    )
    args = parser.parse_args()
    # The cover is off and the motor is a 12 V winding: no 48 V here.
    if not (8 <= args.volts <= 15 and 0.3 <= args.amps <= 1):
        parser.error("allowed are 8 to 15 V and 0.3 to 1 A")
    return args


if __name__ == "__main__":
    action(parser_args())
