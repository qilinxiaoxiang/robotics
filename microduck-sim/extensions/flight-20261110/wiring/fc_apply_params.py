#!/usr/bin/env python3
"""Write the numeric ArduPilot parameters from wiring.json to the FC, reboot, and read every one back.

Board-dependent values that are not numbers in wiring.json (AHRS_ORIENTATION, SERVO_BLH_POLES) are skipped:
orientation is set once the pack is on the duck, poles after the count. Back up first with fc_dump.py.
"""
import json, sys, time
from pymavlink import mavutil
port = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem101"
rows = json.load(open("wiring.json"))["parameters"]["ArduPilot Copter 4.6.x (MicoAir743v2)"]
want = {r["name"]: float(r["value"]) for r in rows if isinstance(r["value"], (int, float))}

def connect():
    for _ in range(30):
        try:
            m = mavutil.mavlink_connection(port, baud=115200)
            if m.wait_heartbeat(timeout=5): return m
        except Exception: pass
        time.sleep(1)
    raise SystemExit("no heartbeat")

def get(m, name):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    while msg and msg.param_id != name:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    return None if msg is None else msg.param_value

m = connect()
for _round in range(2):            # second round: parameters that appear only after a reboot (e.g. after FRAME_CLASS, FLOW_TYPE)
    for k, v in want.items():
        m.mav.param_set_send(m.target_system, m.target_component, k.encode(), v, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        time.sleep(0.15)
    time.sleep(1)
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
    m.close(); time.sleep(8); m = connect()
bad = {}
for k, v in want.items():
    got = get(m, k)
    if got is None or abs(got - v) > 1e-3 * max(1, abs(v)): bad[k] = (v, got)
print("set", len(want), "mismatch", bad if bad else "none")
