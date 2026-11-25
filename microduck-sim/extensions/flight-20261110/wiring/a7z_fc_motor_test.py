#!/usr/bin/env python3
"""Spin the fans one at a time through ArduPilot's motor test (FC disarmed), driven from the A7Z over the MAVLink lead.

    python3 a7z_fc_motor_test.py [A|B|C|D|all] [percent] [seconds]

Runs on the A7Z beside a7z_link_check.py (it reuses that file's framing), pyserial only, /dev/ttyAS4 at 500000 to FC UART1.
Quad-X test order: A = front right, B = rear right, C = rear left, D = front left; "all" runs A to D in turn with a 1 s
gap (the motor test spins one fan at a time; all four together needs arming). Defaults 5 % for 2 s; refuses more than
15 % or 3 s, and refuses when the FC reports under 13 V (no flight battery: the ESC has no power otherwise).
"""
import struct
import sys
import time

import serial

import a7z_link_check as L

L.CRC_EXTRA.update({1: 124, 253: 83})       # SYS_STATUS, STATUSTEXT
NAMES = {'A': '右前 front right', 'B': '右后 rear right', 'C': '左后 rear left', 'D': '左前 front left'}


class Link:
    def __init__(self, port='/dev/ttyAS4', baud=500000):
        self.s, self.seq, self.tail, self.fc = serial.Serial(port, baud, timeout=0.05), 0, b'', 1

    def send(self, msgid, payload):
        self.s.write(L.frame(self.seq, msgid, payload))
        self.seq += 1

    def command(self, cmd, *p):
        p = list(p) + [0.0] * (7 - len(p))
        self.send(76, struct.pack('<7fHBBB', *[float(x) for x in p], cmd, self.fc, 1, 0))

    def heartbeat(self):
        self.send(0, struct.pack('<IBBBBB', 0, 6, 8, 0, 4, 3))

    def read(self, seconds, want):
        """Frames of the wanted ids for up to `seconds`; returns the first match or None; prints STATUSTEXT."""
        t = time.time()
        while time.time() - t < seconds:
            frames, self.tail = L.parse(self.tail + self.s.read(512))
            for msgid, sysid, payload, ok in frames:
                if not ok:
                    continue
                if msgid == 0:
                    self.fc = sysid
                if msgid == 253:
                    print('FC:', payload[1:51].split(b'\0')[0].decode(errors='replace'), flush=True)
                if msgid in want:
                    return msgid, payload
        return None


def main():
    which = (sys.argv[1] if len(sys.argv) > 1 else 'all').upper()
    pct = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    sec = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
    letters = 'ABCD' if which == 'ALL' else which
    if any(c not in NAMES for c in letters) or pct > 15 or sec > 3:
        raise SystemExit('usage: A|B|C|D|all, percent <= 15, seconds <= 3')
    k = Link()
    k.heartbeat()
    if not k.read(3, {0}):
        raise SystemExit('no heartbeat from the FC on the lead: run a7z_link_check.py first')
    k.command(512, 1)                          # MAV_CMD_REQUEST_MESSAGE SYS_STATUS
    r = k.read(3, {1})
    volts = struct.unpack('<H', (r[1] + b'\0' * 16)[14:16])[0] / 1000 if r else 0.0
    print(f'flight battery {volts:.2f} V', flush=True)
    if volts < 13.0:
        raise SystemExit('no flight battery seen (under 13 V): plug the flight battery first')
    for c in letters:
        k.heartbeat()
        # MAV_CMD_DO_MOTOR_TEST: motor (1-based test order), type 0 = throttle percent, throttle, timeout s,
        # motor count 1, order 1 = sequence (A..D)
        k.command(209, 'ABCD'.index(c) + 1, 0, pct, sec, 1, 1)
        ack = k.read(2, {77})
        res = ack[1][2] if ack and len(ack[1]) > 2 else (0 if ack else None)
        print(f'{c} ({NAMES[c]}) {pct:.0f}% {sec:.0f}s ack: {"ACCEPTED" if res == 0 else res}', flush=True)
        k.read(sec + 1.0, set())
    print('done')


if __name__ == '__main__':
    main()
