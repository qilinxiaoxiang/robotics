#!/usr/bin/env python3
"""Spin one fan through ArduPilot's motor test (disarmed), for the direction check in guide step r-spin.

Usage: ../.venv-fc/bin/python fc_motor_test.py A|B|C|D [percent] [seconds]
Quad-X test order: A = front right, B = rear right, C = rear left, D = front left.
Defaults 5 % for 2 s; refuses more than 15 % or 3 s. Needs a flight battery plugged in (the ESC has no power on USB).
"""
import sys
import time

from pymavlink import mavutil

import glob
# the macOS name moves with the hub port (usbmodem101 on 11-23, usbmodem1101 on 11-24); take the one FC port present
_ports = sorted(glob.glob("/dev/cu.usbmodem*"))
PORT = _ports[0] if len(_ports) == 1 else "/dev/cu.usbmodem101"
NAMES = {"A": "右前", "B": "右后", "C": "左后", "D": "左前"}


def main():
    letter = sys.argv[1].upper()
    pct = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    sec = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
    if letter not in NAMES or pct > 15 or sec > 3:
        raise SystemExit("usage: A|B|C|D, percent <= 15, seconds <= 3")
    m = mavutil.mavlink_connection(PORT, baud=115200)
    m.wait_heartbeat(timeout=10)
    m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
    s = m.recv_match(type="SYS_STATUS", blocking=True, timeout=5)
    volts = s.voltage_battery / 1000 if s else 0
    print(f"battery {volts:.2f} V")
    if volts < 13.0:
        raise SystemExit("no flight battery seen (under 13 V): plug the right pack first")
    seq = "ABCD".index(letter) + 1
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST, 0,
                            seq, mavutil.mavlink.MOTOR_TEST_THROTTLE_PERCENT, pct, sec, 1,
                            mavutil.mavlink.MOTOR_TEST_ORDER_SEQUENCE, 0)
    ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    print(f"{letter} ({NAMES[letter]}) {pct:.0f}% {sec:.0f}s ack:", ack.result if ack else "none")
    t0 = time.time()
    while time.time() - t0 < sec + 1.5:
        x = m.recv_match(type=["STATUSTEXT", "SERVO_OUTPUT_RAW"], blocking=True, timeout=1)
        if x and x.get_type() == "STATUSTEXT":
            print("text", x.text)


if __name__ == "__main__":
    main()
