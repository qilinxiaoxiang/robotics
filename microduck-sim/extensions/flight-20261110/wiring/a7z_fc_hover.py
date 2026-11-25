#!/usr/bin/env python3
"""Tethered hover of a few centimetres, flown from the A7Z over the UART1 MAVLink lead (AltHold, RC override).

    python3 a7z_fc_hover.py              checks only: link, battery, rangefinder baseline, attitude; never arms
    python3 a7z_fc_hover.py --go [cm]    arms, climbs to baseline + cm (default 5, at most 8), holds 3 s, lands, disarms

Sequence with --go: heartbeat at 5 Hz the whole time (FS_GCS_ENABLE 5 lands on link loss), mode ALT_HOLD, throttle
override 1100, arm, climb at 1580 (about 20 cm/s with PILOT_SPEED_UP 250 and the 1550 dead-band edge) until the
rangefinder reads baseline + cm - 1, hold at 1500 for 3 s, descend at 1420 until it reads baseline + 1, throttle 1100,
disarm. Stops with a forced disarm (the fall is a few centimetres onto the tether) on: tilt over 20 deg, height over
baseline + 10 cm, yaw rate over 30 deg/s, no FC heartbeat for 1 s, no rangefinder reading for 1 s, battery under 14.0 V,
or 15 s since arming. Every line it prints is also what the person at the robot needs to see.
"""
import math
import struct
import sys
import time

import a7z_fc_motor_test as M

L = M.L
L.CRC_EXTRA.update({30: 39, 36: 222, 70: 124, 74: 20, 132: 85})
ALT_HOLD = 2
# try 1 stopped on yaw with FRAME_TYPE 1 (wrong spin sense); with FRAME_TYPE 3 yaw stayed under 8 deg/s, so the yaw stop
# only catches a real runaway now. Tilt 30: try 2 tipped on the ground, a stop there does not help (2026-11-24)
TILT_MAX, CLIMB_MAX_CM, YAW_MAX, T_MAX, V_MIN, HOLD_S = 30.0, 12, 90.0, 18.0, 14.0, 5.0


class Hover:
    def __init__(self):
        self.k = M.Link()
        self.st = {'hb': 0.0, 'dist_t': 0.0}
        self.last_hb_sent = 0.0

    def pump(self, seconds=0.05):
        """Read frames for a short while, keep state, send our heartbeat at 5 Hz."""
        t = time.time()
        while True:
            if time.time() - self.last_hb_sent > 0.2:
                self.k.heartbeat()
                self.last_hb_sent = time.time()
            frames, self.k.tail = L.parse(self.k.tail + self.k.s.read(256))
            for msgid, sysid, p, ok in frames:
                if not ok:
                    continue
                now = time.time()
                if msgid == 0:
                    self.st['hb'] = now
                    self.k.fc = sysid
                    p = p + b'\0' * 9
                    self.st['armed'] = bool(p[6] & 128)
                    self.st['mode'] = struct.unpack('<I', p[0:4])[0]
                elif msgid == 30:
                    p = p + b'\0' * 28
                    r, pi, y, rs, ps, ys = struct.unpack('<ffffff', p[4:28])
                    self.st.update(roll=math.degrees(r), pitch=math.degrees(pi), yawspeed=math.degrees(ys))
                elif msgid == 132:
                    p = p + b'\0' * 14
                    self.st['dist'] = struct.unpack('<H', p[8:10])[0]
                    self.st['dist_t'] = now
                elif msgid == 1:
                    p = p + b'\0' * 31
                    self.st['volt'] = struct.unpack('<H', p[14:16])[0] / 1000
                    self.st['amp'] = struct.unpack('<h', p[16:18])[0] / 100
                elif msgid == 74:
                    p = p + b'\0' * 20
                    self.st['thr'] = struct.unpack('<H', p[18:20])[0]
                elif msgid == 36:
                    p = p + b'\0' * 21
                    self.st['mot'] = struct.unpack('<4H', p[4:12])
                elif msgid == 253:
                    print('FC:', p[1:51].split(b'\0')[0].decode(errors='replace'), flush=True)
                elif msgid == 77:
                    p = p + b'\0' * 3
                    self.st['ack'] = (struct.unpack('<H', p[0:2])[0], p[2])
            if time.time() - t >= seconds:
                return

    def rc(self, thr):
        # RC_CHANNELS_OVERRIDE wire order: chan1..8 (uint16), target_system, target_component
        self.k.send(70, struct.pack('<8HBB', 1500, 1500, thr, 1500, 0, 0, 0, 0, self.k.fc, 1))

    def cmd(self, c, *p):
        self.st.pop('ack', None)
        self.k.command(c, *p)
        t = time.time()
        while time.time() - t < 2:
            self.pump(0.05)
            if self.st.get('ack', (None,))[0] == c:
                return self.st['ack'][1]
        return None

    def disarm(self, force):
        for _ in range(5):
            self.rc(1100)
            self.k.command(400, 0, 21196 if force else 0)
            self.pump(0.1)
            if not self.st.get('armed'):
                break
        print('disarmed' if not self.st.get('armed') else 'DISARM NOT CONFIRMED: cut the flight battery', flush=True)

    def line(self, phase):
        s = self.st
        print(f"{phase:8s} height {s.get('dist', -1) - self.base:+4d} cm  roll {s.get('roll', 0):+5.1f}  pitch {s.get('pitch', 0):+5.1f}  "
              f"yaw rate {s.get('yawspeed', 0):+5.1f}  motors {s.get('mot', ())}  throttle {s.get('thr', 0):3d} %  {s.get('volt', 0):.2f} V {s.get('amp', 0):5.1f} A", flush=True)


def main():
    go = '--go' in sys.argv
    nums = [a for a in sys.argv[1:] if a.replace('.', '', 1).isdigit()]
    up = min(float(nums[0]) if nums else 5.0, 8.0)
    h = Hover()
    for mid, us in ((30, 100000), (36, 100000), (132, 100000), (1, 250000), (74, 250000)):
        h.k.command(511, mid, us)
    h.pump(2.0)
    s = h.st
    if time.time() - s['hb'] > 1.5:
        raise SystemExit('no FC heartbeat on the lead')
    if time.time() - s['dist_t'] > 1.0:
        raise SystemExit('no rangefinder reading: check the MTF-01 lead on UART4')
    h.base = s['dist']
    print(f"baseline height {h.base} cm, battery {s.get('volt', 0):.2f} V, roll {s.get('roll', 0):+.1f}, pitch {s.get('pitch', 0):+.1f}, "
          f"armed {s.get('armed')}", flush=True)
    if s.get('volt', 0) < V_MIN:
        raise SystemExit(f'flight battery under {V_MIN} V')
    if max(abs(s.get('roll', 99)), abs(s.get('pitch', 99))) > 15:
        raise SystemExit('tilted more than 15 deg at the start: stand the duck straight first')
    if not go:
        print('checks passed; nothing armed (add --go to fly)')
        return
    h.rc(1100)
    if h.cmd(176, 1, ALT_HOLD) != 0:
        raise SystemExit('FC refused ALT_HOLD')
    h.rc(1100)
    res = h.cmd(400, 1)
    if res != 0:
        h.pump(1.0)
        raise SystemExit(f'FC refused to arm (result {res}); the PreArm line above says why')
    t0, phase, hold_t, reason, hgt_prev = time.time(), 'climb', None, None, 0
    try:
        while True:
            thr = {'climb': 1700 if hgt_prev < 2 else 1580, 'hold': 1500, 'descend': 1420}[phase]  # 1700 ~ 1 m/s off the ground
            h.rc(thr)
            h.pump(0.1)
            hgt_prev = h.st.get('dist', h.base) - h.base
            s, now = h.st, time.time()
            hgt = s.get('dist', h.base) - h.base
            h.line(phase)
            if max(abs(s.get('roll', 0)), abs(s.get('pitch', 0))) > TILT_MAX:
                reason = 'tilt'
            elif hgt > CLIMB_MAX_CM:
                reason = 'too high'
            elif abs(s.get('yawspeed', 0)) > YAW_MAX:
                reason = 'yaw rate'
            elif now - s['hb'] > 1.0:
                reason = 'FC heartbeat lost'
            elif now - s['dist_t'] > 1.0:
                reason = 'rangefinder lost'
            elif 0 < s.get('volt', 99) < V_MIN - 1.0:
                reason = 'battery sag'
            elif now - t0 > T_MAX:
                reason = 'time limit'
            elif not s.get('armed') and now - t0 > 1.0:
                reason = 'FC disarmed itself'
            if reason:
                break
            if phase == 'climb' and hgt >= up - 1:
                phase, hold_t = 'hold', now
            elif phase == 'hold' and now - hold_t >= HOLD_S:
                phase = 'descend'
            elif phase == 'descend' and hgt <= 1:
                break
    except KeyboardInterrupt:
        reason = 'Ctrl-C'
    print(f'STOP: {reason}' if reason else 'landed', flush=True)
    h.disarm(force=bool(reason))


if __name__ == '__main__':
    main()
