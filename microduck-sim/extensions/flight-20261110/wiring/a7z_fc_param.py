#!/usr/bin/env python3
"""Read or set one ArduPilot parameter, and read the FC's attitude, from the A7Z over the UART1 MAVLink lead.

    python3 a7z_fc_param.py get NAME
    python3 a7z_fc_param.py set NAME VALUE        (reboots the FC when NAME is AHRS_ORIENTATION, then reads it back)
    python3 a7z_fc_param.py attitude [seconds]    (roll and pitch in degrees, once a second)

Runs on the A7Z beside a7z_link_check.py and a7z_fc_motor_test.py (shared framing), pyserial only.
"""
import math
import struct
import sys
import time

import a7z_fc_motor_test as M

M.L.CRC_EXTRA.update({20: 214, 22: 220, 23: 168, 30: 39, 66: 148})


def name16(n):
    return n.encode().ljust(16, b'\0')


def get(k, name):
    for _ in range(3):
        k.heartbeat()
        k.send(20, struct.pack('<hBB16s', -1, k.fc, 1, name16(name)))      # PARAM_REQUEST_READ
        t = time.time()
        while time.time() - t < 2:
            r = k.read(2 - (time.time() - t), {22})
            if r:
                p = r[1] + b'\0' * 25
                if p[8:24].rstrip(b'\0').decode(errors='replace') == name:
                    return struct.unpack('<f', p[0:4])[0]
    return None


def attitude(k, seconds):
    k.command(511, 30, 200000)                    # MAV_CMD_SET_MESSAGE_INTERVAL ATTITUDE every 0.2 s
    t, last = time.time(), 0.0
    while time.time() - t < seconds:
        if time.time() - last >= 1.0:
            k.heartbeat()
        r = k.read(0.5, {30})
        if r and time.time() - last >= 1.0:
            p = r[1] + b'\0' * 28
            roll, pitch = struct.unpack('<ff', p[4:12])
            print(f'{time.time() - t:4.0f} s  roll {math.degrees(roll):+6.1f}  pitch {math.degrees(pitch):+6.1f}', flush=True)
            last = time.time()


def main():
    k = M.Link()
    k.heartbeat()
    if not k.read(3, {0}):
        raise SystemExit('no heartbeat from the FC on the lead')
    act = sys.argv[1]
    if act == 'get':
        print(sys.argv[2], get(k, sys.argv[2]))
    elif act == 'set':
        name, val = sys.argv[2], float(sys.argv[3])
        print('before', get(k, name))
        k.send(23, struct.pack('<fBB16sB', val, k.fc, 1, name16(name), 9))  # PARAM_SET, REAL32
        time.sleep(0.5)
        print('after', get(k, name))
        if name == 'AHRS_ORIENTATION':
            k.command(246, 1)                     # MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN: reboot autopilot
            time.sleep(8)
            k.read(5, {0})
            print('after reboot', get(k, name))
    elif act == 'attitude':
        attitude(k, float(sys.argv[2]) if len(sys.argv) > 2 else 6)
    else:
        raise SystemExit(__doc__)


if __name__ == '__main__':
    main()
