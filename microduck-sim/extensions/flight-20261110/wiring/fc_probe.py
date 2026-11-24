#!/usr/bin/env python3
"""Read-only probe of the flight controller over USB or Bluetooth.

Finds the serial port, waits for a MAVLink heartbeat, and prints the firmware,
vehicle type, battery voltage and attitude. It writes nothing to the board.

Run: ../.venv-fc/bin/python fc_probe.py [port]
"""
import glob
import sys
import time

from pymavlink import mavutil


def find_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*")) + sorted(glob.glob("/dev/cu.MicoAir*"))
    return ports[0] if ports else None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    if not port:
        print("NO PORT: no /dev/cu.usbmodem* or /dev/cu.MicoAir* (cable not data-capable, or not plugged)")
        return 2
    print("port", port)
    m = mavutil.mavlink_connection(port, baud=115200)
    hb = m.wait_heartbeat(timeout=10)
    if hb is None:
        print("NO HEARTBEAT in 10 s: board has no MAVLink firmware (needs ArduPilot) or is in bootloader")
        return 3
    ap = hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
    print("autopilot", "ArduPilot" if ap else hb.autopilot, "type", hb.type,
          "armed", bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 148, 0, 0, 0, 0, 0, 0)
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
    seen = {}
    t0 = time.time()
    while time.time() - t0 < 6:
        msg = m.recv_match(blocking=True, timeout=1)
        if msg is None:
            continue
        t = msg.get_type()
        if t == "STATUSTEXT":
            print("text:", msg.text)
        elif t in ("AUTOPILOT_VERSION", "SYS_STATUS", "ATTITUDE") and t not in seen:
            seen[t] = msg
    v = seen.get("AUTOPILOT_VERSION")
    if v:
        f = v.flight_sw_version
        print("firmware version %d.%d.%d" % (f >> 24 & 255, f >> 16 & 255, f >> 8 & 255))
    s = seen.get("SYS_STATUS")
    if s:
        print("battery voltage %.2f V (USB only reads about 0-5 V)" % (s.voltage_battery / 1000))
    a = seen.get("ATTITUDE")
    if a:
        print("attitude roll %.1f pitch %.1f deg" % (a.roll * 57.3, a.pitch * 57.3))
    return 0


if __name__ == "__main__":
    sys.exit(main())
