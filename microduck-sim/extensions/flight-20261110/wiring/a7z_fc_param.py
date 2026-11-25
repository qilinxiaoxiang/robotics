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
        if name in ('AHRS_ORIENTATION', 'FRAME_TYPE', 'FRAME_CLASS'):
            k.command(246, 1)                     # MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN: reboot autopilot
            time.sleep(8)
            k.read(5, {0})
            print('after reboot', get(k, name))
    elif act == 'flow':                           # is the MTF-01 on UART4 talking? counts OPTICAL_FLOW and DISTANCE_SENSOR
        M.L.CRC_EXTRA.update({100: 175, 132: 85})
        k.command(511, 100, 200000)
        k.command(511, 132, 200000)
        n, last, t = {100: 0, 132: 0}, {}, time.time()
        while time.time() - t < (float(sys.argv[2]) if len(sys.argv) > 2 else 5):
            k.heartbeat()
            r = k.read(1.0, {100, 132})
            if r:
                n[r[0]] += 1
                last[r[0]] = r[1]
        print('OPTICAL_FLOW', n[100], 'DISTANCE_SENSOR', n[132])
        if 132 in last:
            p = last[132] + b'\0' * 14
            print('distance cm', struct.unpack('<H', p[8:10])[0], 'orientation', p[12])
        if 100 in last:
            print('flow quality', (last[100] + b'\0' * 26)[25])
        k.command(512, 1)                         # SYS_STATUS: bit 64 optical flow, bit 256 laser (rangefinder)
        r = k.read(3, {1})
        if r:
            pres, ena, health = struct.unpack('<III', (r[1] + b'\0' * 12)[:12])
            for bit, nm in ((64, 'flow'), (256, 'rangefinder')):
                print(f'{nm}: present {bool(pres & bit)}, enabled {bool(ena & bit)}, healthy {bool(health & bit)}')
        for name in ('SERIAL4_PROTOCOL', 'SERIAL4_BAUD', 'RNGFND1_TYPE', 'RNGFND1_ORIENT', 'FLOW_TYPE'):
            print(name, get(k, name))
    elif act == 'accelcal':                       # simple accel calibration: the airframe held level and still
        k.command(241, 0, 0, 0, 0, 4)             # MAV_CMD_PREFLIGHT_CALIBRATION param5 = 4 (simple accel cal)
        ack = k.read(15, {77})
        res = ack[1][2] if ack and len(ack[1]) > 2 else None
        print('accel cal ack:', {0: 'ACCEPTED (done)', 4: 'FAILED', 5: 'IN_PROGRESS'}.get(res, res))
        k.read(10, set())                         # prints the FC's STATUSTEXT result lines
        attitude(k, 3)
    elif act == 'attitude':
        attitude(k, float(sys.argv[2]) if len(sys.argv) > 2 else 6)
    else:
        raise SystemExit(__doc__)


if __name__ == '__main__':
    main()
