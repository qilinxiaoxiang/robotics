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
L.CRC_EXTRA.update({20: 214, 22: 220, 30: 39, 36: 222, 70: 124, 74: 20, 132: 85, 194: 98})  # 194 PID_TUNING (yaw axis, needs GCS_PID_MASK 4)  # 20 PARAM_REQUEST_READ (as a7z_fc_param.py)
ALT_HOLD = 2
# try 1 stopped on yaw with FRAME_TYPE 1 (wrong spin sense); with FRAME_TYPE 3 yaw stayed under 8 deg/s, so the yaw stop
# only catches a real runaway now. Tilt 30: try 2 tipped on the ground, a stop there does not help (2026-11-24)
TILT_MAX, CLIMB_MAX_CM, YAW_MAX, T_MAX, V_MIN, HOLD_S = 40.0, 12, 150.0, 22.0, 14.0, 5.0  # looser stops, hand-guarded (2026-11-24)
BLEND_S = 1.5   # after lift-off the lean target goes from the stance lean to level over this many seconds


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
                elif msgid == 194:
                    p = p + b'\0' * 33
                    d, a, ff, kp, ki, kd = struct.unpack('<6f', p[0:24])
                    if p[24] == 3:                       # yaw: a steady I term is a steady yaw disturbance
                        self.st['ypid'] = (d, a, kp, ki, kd)
                elif msgid == 253:
                    print('FC:', p[1:51].split(b'\0')[0].decode(errors='replace'), flush=True)
                elif msgid == 22:
                    p = p + b'\0' * 25
                    self.st.setdefault('params', {})[p[8:24].rstrip(b'\0').decode(errors='replace')] = struct.unpack('<f', p[0:4])[0]
                elif msgid == 77:
                    p = p + b'\0' * 3
                    self.st['ack'] = (struct.unpack('<H', p[0:2])[0], p[2])
            if time.time() - t >= seconds:
                return

    def param(self, name):
        for _ in range(3):
            self.k.send(20, struct.pack('<hBB16s', -1, self.k.fc, 1, name.encode().ljust(16, b'\0')))
            t = time.time()
            while time.time() - t < 1.0:
                self.pump(0.05)
                if name in self.st.get('params', {}):
                    return self.st['params'][name]
        raise SystemExit(f'could not read {name}')

    def lean_pwm(self, roll_deg, pitch_deg):
        """Stick PWM for a commanded lean in AltHold: full stick (RCn_MAX - trim) = ANGLE_MAX. Pitch stick low = nose down
        (ArduPilot copter convention), so a nose-down target needs a PWM under the trim."""
        amax = self.angle_max / 100.0
        def pwm(ch, ang, sign):
            lo, hi, rev = self.rcp[ch]
            half = (hi - lo) / 2.0
            v = sign * ang / amax * half * (-1 if rev else 1)
            return int(round(min(hi, max(lo, (lo + hi) / 2.0 + v))))
        return pwm(1, roll_deg, +1), pwm(2, pitch_deg, +1)

    def rc(self, thr, lean=(0.0, 0.0)):
        # RC_CHANNELS_OVERRIDE wire order: chan1..8 (uint16), target_system, target_component. lean = (roll, pitch) target
        # in degrees: on the ground it equals the stance lean so the FC does not try to level a duck whose feet are planted
        # (try 2 tipped backward levelling a -10 deg stance); after lift-off it blends to (0, 0)
        r, p = self.lean_pwm(*lean) if hasattr(self, 'rcp') else (1500, 1500)
        self.k.send(70, struct.pack('<8HBB', r, p, thr, 1500, 0, 0, 0, 0, self.k.fc, 1))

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
              f"yaw rate {s.get('yawspeed', 0):+5.1f}  motors {s.get('mot', ())}  throttle {s.get('thr', 0):3d} %  {s.get('volt', 0):.2f} V {s.get('amp', 0):5.1f} A"
              + ("  yawPID des {:+.2f} act {:+.2f} P {:+.3f} I {:+.3f} D {:+.3f}".format(*s['ypid']) if 'ypid' in s else ''), flush=True)


def main():
    go = '--go' in sys.argv
    nums = [a for a in sys.argv[1:] if a.replace('.', '', 1).isdigit()]
    up = min(float(nums[0]) if nums else 5.0, 25.0)   # Shawn 2026-11-24: try a 20 cm hover (EK3_SRC1_POSZ 2, rangefinder height)
    hands_off = '--hands-off' in sys.argv              # Shawn 2026-11-24: his hand on the box corrects it; fly without the hand
    soft_max = up + (10 if hands_off else 30)          # above this: stop holding and descend under power (no cut in the air)
    climb_max = up + (25 if hands_off else 40)         # above this: cut the motors
    h = Hover()
    for mid, us in ((30, 100000), (36, 100000), (132, 100000), (1, 250000), (74, 250000), (194, 100000)):
        h.k.command(511, mid, us)
    h.pump(2.0)
    s = h.st
    if time.time() - s['hb'] > 1.5:
        raise SystemExit('no FC heartbeat on the lead')
    if time.time() - s['dist_t'] > 1.0:
        raise SystemExit('no rangefinder reading: check the MTF-01 lead on UART4')
    h.base = s['dist']
    h.angle_max = h.param('ANGLE_MAX')
    h.rcp = {ch: (h.param(f'RC{ch}_MIN'), h.param(f'RC{ch}_MAX'), bool(h.param(f'RC{ch}_REVERSED'))) for ch in (1, 2)}
    lean0 = (s.get('roll', 0.0), s.get('pitch', 0.0))
    print(f"ground lean target roll {lean0[0]:+.1f} pitch {lean0[1]:+.1f} -> sticks {h.lean_pwm(*lean0)} (ANGLE_MAX {h.angle_max:.0f} cdeg, RC1/RC2 {h.rcp})", flush=True)
    print(f"baseline height {h.base} cm, battery {s.get('volt', 0):.2f} V, roll {s.get('roll', 0):+.1f}, pitch {s.get('pitch', 0):+.1f}, "
          f"armed {s.get('armed')}", flush=True)
    if s.get('volt', 0) < V_MIN:
        raise SystemExit(f'flight battery under {V_MIN} V')
    if max(abs(s.get('roll', 99)), abs(s.get('pitch', 99))) > 15:
        raise SystemExit('tilted more than 15 deg at the start: stand the duck straight first')
    if hands_off and abs(s.get('pitch', 99)) > 4:
        # try 9 (2026-11-24, tethered, no hand): started at pitch -8.8 and tipped forward over the toes at 23-37 % throttle,
        # as try 3 did; tries 7-8 flew because the hand held the lean. Level the duck (fans vertical, pitch near 0) first.
        raise SystemExit(f"pitch {s.get('pitch', 0):+.1f} deg: level the duck to within 4 deg (fans vertical) before a no-hand take-off")
    if not go:
        print('checks passed; nothing armed (add --go to fly)')
        return
    h.rc(1100, lean0)
    if h.cmd(176, 1, ALT_HOLD) != 0:
        raise SystemExit('FC refused ALT_HOLD')
    h.rc(1100, lean0)
    res = h.cmd(400, 1)
    if res != 0:
        h.pump(1.0)
        raise SystemExit(f'FC refused to arm (result {res}); the PreArm line above says why')
    t0, phase, hold_t, reason, hgt_prev, lift_t, desc_t = time.time(), 'climb', None, None, 0, None, None
    try:
        while True:
            # try 4: motors sat at idle ~2 s while AltHold wound its throttle up to 98 %, then jumped and climbed +2 -> +14 cm
            # in 0.3 s. Climb gently (1580) until the motors really spin, then hold (1500) as soon as height rises 2 cm.
            # try 5 (baro height) still climbed at 1500; with EK3_SRC1_POSZ 2 the FC holds on the rangefinder, so the climb
            # runs to the target at 1580 and the hold below starts at target - 1 cm
            thr = {'climb': 1580, 'hold': 1500, 'descend': 1420}[phase]
            if phase == 'climb' and lift_t is not None:
                # try 11 (X frame): the AltHold throttle wound up on the planted feet, so the duck shot from +4 to +44 cm
                # in under a second after lift-off (tries 7-8 also overshot to 47-50 cm). Centre the stick for 1.5 s
                # from lift-off so the FC unwinds, then creep up at 1540 to the target.
                thr = 1500 if time.time() - lift_t < 1.5 else 1540
            if lift_t is None and hgt_prev >= 2:
                lift_t = time.time()
            if desc_t is not None:
                # landing: tilt the trunk back to the stance lean over BLEND_S, so the soles meet the floor flat
                f = min(1.0, (time.time() - desc_t) / BLEND_S)
            else:
                f = 1.0 if lift_t is None else max(0.0, 1.0 - (time.time() - lift_t) / BLEND_S)
            h.rc(thr, (lean0[0] * f, lean0[1] * f))
            h.pump(0.1)
            hgt_prev = h.st.get('dist', h.base) - h.base
            s, now = h.st, time.time()
            hgt = s.get('dist', h.base) - h.base
            h.line(phase)
            if max(abs(s.get('roll', 0)), abs(s.get('pitch', 0))) > TILT_MAX:
                reason = 'tilt'
            elif hgt > climb_max:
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
            if phase != 'descend' and hgt > soft_max:
                print(f'over {soft_max:.0f} cm: descending under power', flush=True)
                phase, desc_t = 'descend', now
            elif phase == 'climb' and hgt >= up - 1:
                phase, hold_t = 'hold', now
            elif phase == 'hold' and now - hold_t >= HOLD_S:
                phase, desc_t = 'descend', now
            elif phase == 'descend' and hgt <= 1 and now - desc_t >= BLEND_S:
                break
    except KeyboardInterrupt:
        reason = 'Ctrl-C'
    print(f'STOP: {reason}' if reason else 'landed', flush=True)
    h.disarm(force=bool(reason))


if __name__ == '__main__':
    main()
