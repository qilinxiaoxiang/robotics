#!/usr/bin/env python3
"""R20 return leg of a fetch: walk back to the duck's start spot on dead reckoning and turn to face the caller.

  python3 fetch_home.py --mark-start            # A7Z, brain running: save the start pose before the fetch walks
  python3 fetch_home.py --where                 # print the dead-reckoned pose since the mark (no motion)
  python3 fetch_home.py --go-home [--max-s 60]  # after the pick: turn to the start, walk back, face the caller, look up

Start (--mark-start): the brain's newest row gives the IMU yaw; the start file (/tmp/duck_fetch_start.json) keeps it
with the walk_wired log path and its byte size at that moment. The start spot is the odometry origin.

Odometry: from the mark on, every brain log row is integrated: the command in force (the row's "cmd", what the brain
delivers, so approach.py's, seepick.py's or the app's walking all count) times approach.V_REAL (ground speed at vx
0.25, CURRENT-STATE walk_speed_vx025), half speed during the first V_ONSET_S of a walk as approach.predict assumes, plus
a coast of COAST_M after each stop, along the IMU heading. --go-home first replays the rows written since the mark
(streamed line by line from the saved offset; the log is never loaded whole on the A7Z), then follows the log live.
A different or shorter log than the one at the mark (brain restarted) refuses: the pose is lost.

Return: turn in place toward the start (approach.py's in-place turn: VTH_SPIN, the head held still, stop FACE_SPRING
early, stand and re-measure), walk bursts of at most BURST_M_MAX at VX steering on the IMU toward the start (arc gain
approach.K_TURN within approach.VTH_ARC), stand after each burst and re-close the heading in place when it is off by
more than TURN_TOL. Done when the estimate is within DONE_R of the start (R20 acceptance: about 0.25 m).
Face: the caller from /tmp/duck_caller.json (R19, namecall_look.read_caller: t, bearing world rad = IMU yaw + head yaw, head_pitch rad up, range_m)
only when it is this round's (R21: each round may have a different caller): its round id equals the one --mark-start
saved from the caller file, or, when either has no round id, its t is at or after the mark and no older than
CALLER_MAX_AGE_S. --mark-start runs when the round starts (the call is heard), before the look writes the record. With
range_m the duck
faces the caller's spot from where it stopped, else the stored bearing. Without a fresh caller it faces the start
heading. Then the head looks up toward the stored pitch (namecall units: rad up from the policy default, so head_pitch
= DEFAULT - pitch, within namecall's FACE_PITCH cap), or namecall.LOOK_PITCH without a caller.

It writes only walk commands at zero or VX with vtheta and a head pose (the jaw is never in a command, so a held ball
stays held: walk_wired keeps the jaw goal until a jaw key). It yields without writing again, as approach.py does, when
the brain is not in walk mode, torque is off, or the control file holds a command that is neither its own nor the
brain's for_s stop of it (the app's Stop or drive, another program); stale state while walking writes a stop.
"""
import argparse
import collections
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach as apc  # noqa: E402  (read only: constants, wrap, parse_state, send_file, find_log)

START_FILE = "/tmp/duck_fetch_start.json"
CALLER_FILE = "/tmp/duck_caller.json"
CMD_FILE = "/tmp/duck_cmd.json"

VX = apc.VX
VTH_SPIN = apc.VTH_SPIN
VTH_ARC = apc.VTH_ARC
K_TURN = apc.K_TURN
FACE_SPRING = apc.FACE_SPRING
CMD_PERIOD_S, CMD_FOR_S = apc.CMD_PERIOD_S, apc.CMD_FOR_S
STATE_MAX_AGE_S, STALE_WALK_S = apc.STATE_MAX_AGE_S, apc.STALE_WALK_S
STILL_GYRO = apc.STILL_GYRO
DEFAULT_HEAD = {"head_pitch": apc.DEFAULT_HEAD["head_pitch"], "head_yaw": 0.0}

COAST_M = 0.03          # m the stride carries on after a stop (approach notes: walk61 4-5 cm, the 2026-11-27 policy ~1.5)
# Forward speed while turning in place, as a share of the walking speed. As-built sim, S3 set, 2026-11-28
# (fetch_home_sim spin runs): 90 deg spins at 0.3 rad/s moved the trunk 0.08-0.12 m and 180 deg spins 0.11-0.20 m,
# forward on a small circle, about 0.022 m/s against 0.092 walking. The robot also walks forward in a turn (Shawn
# 2026-11-21 "右转会朝前走", walk_brain spin_boost); its share is not measured, so this sim share is the default.
SPIN_FWD_SHARE = 0.24
MAX_DT = 0.5           # s: a longer gap between rows counts as this much (a stalled log does not teleport the pose)
DONE_R = 0.12           # m: estimate this close to the start ends the walk (acceptance 0.25 leaves room for drift)
AIM_M = 0.05            # m: a burst stops once the estimate after the coast would be this close
BURST_M_MAX = 0.35      # m per burst at most (dead reckoning)
BURST_M_MIN = 0.10
BURST_MAX_S = 5.0
TURN_TOL = math.radians(20)    # heading error to the start beyond which a burst starts with a turn in place
FACE_TOL = math.radians(10)    # final heading error to the caller accepted
TURN_MAX_N = 4                 # in-place turns per target before accepting what it has
TURN_MAX_S = 12.0
TURN_CHECK_S, TURN_MIN_RATE = apc.TURN_CHECK_S, apc.TURN_MIN_RATE
LINE_RATE, WRONG_WAY_S, WRONG_WAY_RATE = apc.LINE_RATE, apc.WRONG_WAY_S, apc.WRONG_WAY_RATE
REST_S = 1.2            # standing after a stop before re-measuring
REST_MAX_S = 3.0        # ... at most, waiting for |gyro| under STILL_GYRO
LOOK_S = 1.5            # holding the look up before reporting done
MAX_LEGS = 16
CALLER_MAX_AGE_S = 900.0
LOOK_PITCH = 1.1        # namecall.LOOK_PITCH (rad up); namecall FACE_PITCH caps it at 1.1
PITCH_UP_MAX = 1.1
PITCH_UP_MIN = 0.0      # only upward of the policy default


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Odometry:
    """Position of the trunk relative to the start spot, world (IMU yaw) frame, from the delivered command."""

    def __init__(self, v_real=None, vx_ref=VX, onset_s=apc.V_ONSET_S, coast_m=COAST_M, spin_fwd=None):
        self.v_real = apc.V_REAL if v_real is None else v_real
        self.spin_fwd = SPIN_FWD_SHARE * self.v_real if spin_fwd is None else spin_fwd
        self.vx_ref, self.onset_s, self.coast_m = vx_ref, onset_s, coast_m
        self.x = self.y = 0.0
        self.path = 0.0
        self.t = self.yaw = None
        self.step_t0 = None     # when the current walk command began
        self.v = 0.0            # speed used for the last interval
        self.coast_left = 0.0   # m of coast still to add

    def update(self, t, yaw, cmd, walking=True):
        if self.t is None:
            self.t, self.yaw = t, yaw
            return
        dt = min(max(0.0, t - self.t), MAX_DT)
        vx = vth = 0.0
        if walking and isinstance(cmd, dict) and cmd.get("mode") == "walk":
            vx = float(cmd.get("vx") or 0.0)
            vth = float(cmd.get("vtheta") or 0.0)
        heading = self.yaw + 0.5 * wrap(yaw - self.yaw)
        if abs(vx) <= 1e-3 and abs(vth) > 1e-3:   # turning in place walks forward on a small circle
            self.step_t0, self.coast_left = None, 0.0
            v = self.spin_fwd
            d = v * dt
        elif abs(vx) > 1e-3:
            if self.step_t0 is None:
                self.step_t0 = self.t
            v = self.v_real * vx / self.vx_ref * (0.5 if self.t - self.step_t0 < self.onset_s else 1.0)
            d = v * dt
            self.coast_left = self.coast_m * (1.0 if v >= 0 else -1.0) * min(1.0, abs(v) / self.v_real)
        else:
            self.step_t0 = None
            v = 0.0
            d = 0.0
            if self.coast_left:   # the stride rests within about a second: coast at the last speed until it is spent
                d = math.copysign(min(abs(self.coast_left), max(abs(self.v), 0.5 * self.v_real) * dt), self.coast_left)
                self.coast_left -= d
                if abs(self.coast_left) < 1e-4:
                    self.coast_left = 0.0
        if v and abs(vx) > 1e-3:
            self.v = v
        self.x += d * math.cos(heading)
        self.y += d * math.sin(heading)
        self.path += abs(d)
        self.t, self.yaw = t, yaw

    def dist(self):
        return math.hypot(self.x, self.y)

    def home_bearing(self):
        return math.atan2(-self.y, -self.x)

    def to_dict(self):
        return dict(x=round(self.x, 3), y=round(self.y, 3), path=round(self.path, 3),
                    yaw=None if self.yaw is None else round(self.yaw, 4))


def spin_shift(h0, dtheta, r):
    """Where an in-place turn of dtheta from heading h0 moves the trunk, turning forward on a circle of radius r."""
    s = 1.0 if dtheta >= 0 else -1.0
    return (s * r * (math.sin(h0 + dtheta) - math.sin(h0)), s * r * (math.cos(h0) - math.cos(h0 + dtheta)))


def caller_round(caller):
    if not isinstance(caller, dict):
        return None
    r = caller.get("round", caller.get("round_id"))
    return None if r is None else str(r)


def caller_ok(caller, start, now):
    """The R19 record is used only when it is this round's (R21): the round id saved at the mark, or, without round
    ids, written at or after the mark and not stale. start: the start record (t = mark time, round = round id or None)."""
    if not isinstance(caller, dict) or caller.get("bearing") is None or caller.get("t") is None:
        return False
    t = float(caller["t"])
    if now - t > CALLER_MAX_AGE_S:
        return False
    r0, r = start.get("round"), caller_round(caller)
    if r0 is not None and r is not None:
        return r == r0
    return t >= float(start["t"])


def face_target(odom, start, caller):
    """(heading rad, head pitch command, source) to end on."""
    if caller is not None:
        b = float(caller["bearing"])
        r = caller.get("range_m")
        if r:   # the caller's spot, seen from where the duck is now (the call was heard at the start spot)
            cx, cy = float(r) * math.cos(b), float(r) * math.sin(b)
            if math.hypot(cx - odom.x, cy - odom.y) > 0.2:
                b = math.atan2(cy - odom.y, cx - odom.x)
        up = caller.get("pitch", caller.get("head_pitch"))   # namecall_look writes head_pitch (rad up)
        up = LOOK_PITCH if up is None else float(up)
        src = "caller"
    else:
        b, up, src = float(start["yaw0"]), LOOK_PITCH, "start heading"
    up = min(PITCH_UP_MAX, max(PITCH_UP_MIN, up))
    return b, round(apc.DEFAULT_HEAD["head_pitch"] - up, 3), src


def for_s_stop(cmd):
    """walk_wired.for_s_stop of a command we wrote: what the brain writes back when its for_s runs out."""
    if not isinstance(cmd, dict) or cmd.get("mode") != "walk" or cmd.get("for_s") is None:
        return None
    stop = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}
    if cmd.get("head"):
        stop["head"] = cmd["head"]
    return stop


def strip(cmd):
    return {k: v for k, v in cmd.items() if k != "quack"} if isinstance(cmd, dict) else cmd


def foreign(file_cmd, ours):
    """The control file holds somebody else's command (None: unreadable or not written yet, not foreign)."""
    if file_cmd is None or ours is None:
        return False
    f = strip(file_cmd)
    return f != strip(ours) and f != for_s_stop(ours)


class GoHome:
    """Controller; state, odometry feed, commands and the control-file reader are injected (robot, sim, tests).

    state() -> dict(t, mode, torque, yaw, ok, gyro) or None; send(cmd) writes the control file; read_cmd() -> the
    control file's command or None. The caller keeps odom updated with every brain row."""

    def __init__(self, odom, start, caller, state, send, read_cmd=lambda: None, now=time.time, log=print, max_s=90.0,
                 spring=FACE_SPRING):
        self.odom, self.start, self.caller = odom, start, caller
        self.state_fn, self.send_fn, self.read_cmd, self.now, self.log = state, send, read_cmd, now, log
        self.max_s, self.spring = max_s, spring   # spring: how far an in-place turn carries on after its stop
        self.t0 = now()
        self.phase, self.t_phase = "start", self.t0
        self.cmd, self.cmd_t = None, -1e9
        self.result = None
        self.legs = 0
        self.turn_target = self.turn_next = self.turn_tol = None
        self.turn_n = 0
        self.spin_dir = self.spin_goal = self.spin_yaw0 = None
        self.burst_p0 = None
        self.walking = False
        self.walk_t0 = None
        self.stale_t = None
        self.yaws = collections.deque(maxlen=400)
        self.look_head = None
        self.goal_xy = (0.0, 0.0)
        self.face_src = None
        self.trace = []

    # --- output ----------------------------------------------------------------------------------------------
    def send(self, cmd, force=False):
        now = self.now()
        changed = cmd != self.cmd and (now - self.cmd_t >= 0.1 or self.cmd is None or
                                       any(self.cmd.get(k) != cmd.get(k) for k in ("mode", "vx")))
        if force or changed or now - self.cmd_t >= CMD_PERIOD_S:
            self.send_fn(cmd)
            self.cmd, self.cmd_t = cmd, now

    def stand(self, head=None):
        stop = self.walking
        self.walking, self.walk_t0 = False, None
        self.send({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0, "head": dict(head or DEFAULT_HEAD)}, force=stop)

    def walk(self, vx, vth):
        if not self.walking:
            self.walking, self.walk_t0 = True, self.now()
            self.yaws.clear()
        self.send({"mode": "walk", "vx": vx, "vy": 0.0, "vtheta": round(vth, 3), "for_s": CMD_FOR_S,
                   "head": dict(DEFAULT_HEAD)})

    def enter(self, phase, why=""):
        self.log(f"[{self.now() - self.t0:6.1f}] {self.phase} -> {phase}{': ' + why if why else ''}")
        self.trace.append(dict(t=round(self.now() - self.t0, 2), phase=phase, why=why, **self.odom.to_dict()))
        self.phase, self.t_phase = phase, self.now()

    def finish(self, ok, why, stop=True, **kw):
        self.result = dict(ok=ok, why=why, dist_m=round(self.odom.dist(), 3), legs=self.legs,
                           s=round(self.now() - self.t0, 1), face=self.face_src, **self.odom.to_dict(), **kw)
        if stop:
            self.walking = True   # forces the zero command out at once
            self.stand(self.look_head)
        self.walking = False
        self.enter("done" if ok else "failed", why)

    # --- checks ----------------------------------------------------------------------------------------------
    def turn_check(self, st, turn):
        """The IMU must follow: an in-place turn shows its direction, a straight walk holds the line."""
        y = st["yaw"] if not self.yaws else self.yaws[-1][1] + wrap(st["yaw"] - self.yaws[-1][1])
        self.yaws.append((st["t"], y))

        def rate(span):
            if self.yaws[0][0] > self.yaws[-1][0] - span:
                return None
            pts = [p for p in self.yaws if p[0] >= self.yaws[-1][0] - span]
            mt, my = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
            den = sum((p[0] - mt) ** 2 for p in pts)
            return sum((p[0] - mt) * (p[1] - my) for p in pts) / den if den > 0 else None
        w = rate(WRONG_WAY_S)
        if w is not None:
            if turn and turn * w < -WRONG_WAY_RATE:
                return f"turning the wrong way: {math.degrees(w):+.0f} deg/s"
            if not turn and abs(w) > LINE_RATE:
                return f"not holding the line: {math.degrees(w):+.0f} deg/s on a straight walk"
        if turn:
            w = rate(TURN_CHECK_S)
            if w is not None and turn * w < TURN_MIN_RATE:
                return f"not following the in-place turn: {math.degrees(w):+.1f} deg/s over {TURN_CHECK_S} s"
        return None

    # --- the machine -----------------------------------------------------------------------------------------
    def step(self):
        if self.phase in ("done", "failed"):
            return
        now = self.now()
        st = self.state_fn()
        if st is None or now - st["t"] > STATE_MAX_AGE_S:
            if self.walking or now - self.t_phase > 3.0:
                self.finish(False, "no fresh walk_wired state")
            return
        if not st.get("torque", True):
            self.finish(False, "torque is off", stop=False)
            return
        if st["mode"] != "walk":
            self.finish(False, f"walk_wired is in {st['mode']} mode (a guard, a grip or a manual command)", stop=False)
            return
        if foreign(self.read_cmd(), self.cmd):
            self.finish(False, "control file taken by another program (app Stop or drive)", stop=False)
            return
        if not st.get("ok", True):
            self.stale_t = self.stale_t or now
            if self.walking and now - self.stale_t > STALE_WALK_S:
                self.finish(False, f"walk_wired state stale for {now - self.stale_t:.1f} s while walking")
            elif not self.walking and now - self.stale_t > 8.0:
                self.finish(False, "walk_wired state stale for 8 s")
            elif self.walking:
                pass
            else:
                self.stand(self.look_head)
            return
        self.stale_t = None
        if now - self.t0 > self.max_s:
            self.finish(False, f"time limit {self.max_s} s")
            return
        getattr(self, "p_" + self.phase)(st, now)

    def p_start(self, st, now):
        self.stand()
        self.enter("rest", f"start {self.odom.to_dict()}, {self.odom.dist():.2f} m from the start spot")
        self.rest_next = "plan"

    def p_rest(self, st, now):
        self.stand(self.look_head)
        w = math.sqrt(sum(g * g for g in st["gyro"])) if st.get("gyro") is not None else 0.0
        el = now - self.t_phase
        if el >= REST_S and (w < STILL_GYRO or el >= REST_MAX_S):
            nxt = self.rest_next
            self.enter(nxt)
            if nxt == "turn_check":
                self.p_turn_check(st, now)

    def goal(self):
        """The spot to walk to: the start spot less the shift of the final turn to the caller (an in-place turn walks
        forward on a small circle, SPIN_FWD_SHARE), so that turn ends on the start spot."""
        r = self.odom.spin_fwd / VTH_SPIN
        o = Odometry(v_real=self.odom.v_real, spin_fwd=self.odom.spin_fwd)
        b, _, _ = face_target(o, self.start, self.caller)   # seen from the start spot
        gx = gy = 0.0
        for _ in range(3):
            h = math.atan2(gy - self.odom.y, gx - self.odom.x) if math.hypot(gx - self.odom.x, gy - self.odom.y) > 0.05 \
                else (self.odom.yaw or 0.0)
            dx, dy = spin_shift(h, wrap(b - h), r)
            gx, gy = -dx, -dy
        return gx, gy

    def to_goal(self):
        gx, gy = self.goal_xy
        return math.hypot(gx - self.odom.x, gy - self.odom.y), math.atan2(gy - self.odom.y, gx - self.odom.x)

    def p_plan(self, st, now):
        self.goal_xy = self.goal()
        d, gb = self.to_goal()
        if d <= DONE_R:
            b, hp, src = face_target(self.odom, self.start, self.caller)
            self.face_src, self.look_pitch = src, hp
            self.begin_turn(b, FACE_TOL, "look", f"at the start spot ({d:.2f} m): face the {src}")
            return
        self.legs += 1
        if self.legs > MAX_LEGS:
            self.finish(False, f"not back after {MAX_LEGS} legs ({d:.2f} m left)")
            return
        err = wrap(gb - st["yaw"])
        if abs(err) > TURN_TOL:
            self.begin_turn(gb, TURN_TOL, "plan",
                            f"{d:.2f} m from the start, bearing {math.degrees(err):+.0f} deg: turn in place")
            return
        self.burst_p0 = self.odom.path
        self.burst_len = min(BURST_M_MAX, max(BURST_M_MIN, d - AIM_M - COAST_M))
        self.enter("walk", f"{d:.2f} m to ({self.goal_xy[0]:+.2f}, {self.goal_xy[1]:+.2f}), bearing "
                           f"{math.degrees(err):+.0f} deg: burst {self.burst_len:.2f} m")

    def begin_turn(self, target, tol, nxt, why):
        self.turn_target, self.turn_tol, self.turn_next, self.turn_n = target, tol, nxt, 0
        self.enter("turn_check", why)
        self.p_turn_check(None, self.now())

    def p_turn_check(self, st, now):
        st = st or self.state_fn()
        if self.turn_next == "look":   # the turn itself moves the duck: the caller's spot is re-aimed from where it is
            self.turn_target = face_target(self.odom, self.start, self.caller)[0]
        err = wrap(self.turn_target - st["yaw"])
        if abs(err) <= self.turn_tol or self.turn_n >= TURN_MAX_N:
            self.enter(self.turn_next, f"heading error {math.degrees(err):+.0f} deg after {self.turn_n} turns")
            if self.turn_next == "look":
                self.look_head = {"head_pitch": self.look_pitch, "head_yaw": 0.0}
                self.final_err = err
            return
        self.turn_n += 1
        self.spin_dir = 1 if err > 0 else -1
        self.spin_goal = max(abs(err) - self.spring, 0.6 * abs(err))
        self.spin_yaw0 = st["yaw"]
        self.enter("spin", f"turn {math.degrees(err):+.0f} deg (stop at {math.degrees(self.spin_goal):.0f})")

    def p_spin(self, st, now):
        if self.walking:
            why = self.turn_check(st, self.spin_dir)
            if why:
                self.finish(False, why)
                return
        turned = self.spin_dir * wrap(st["yaw"] - self.spin_yaw0)
        if turned >= self.spin_goal or now - self.t_phase > TURN_MAX_S:
            self.stand(self.look_head)
            self.rest_next = "turn_check"
            self.enter("rest", f"turned {math.degrees(turned):+.0f} deg")
            return
        self.walk(0.0, self.spin_dir * VTH_SPIN)

    def p_walk(self, st, now):
        if self.walking:
            why = self.turn_check(st, 0)
            if why:
                self.finish(False, why)
                return
        d, gb = self.to_goal()
        err = wrap(gb - st["yaw"])
        walked = self.odom.path - self.burst_p0
        why = None
        if d <= AIM_M + COAST_M:
            why = f"{d:.2f} m left: stop"
        elif abs(err) > math.radians(90):
            why = f"start spot behind ({math.degrees(err):+.0f} deg): stop"
        elif walked >= self.burst_len:
            why = f"burst {walked:.2f} m done, {d:.2f} m left"
        elif now - self.t_phase > BURST_MAX_S:
            why = f"burst time {BURST_MAX_S} s"
        if why:
            self.stand()
            self.rest_next = "plan"
            self.enter("rest", why)
            return
        vth = max(-VTH_ARC, min(VTH_ARC, K_TURN * err))
        if abs(err) < apc.BEARING_DEAD:
            vth = 0.0
        self.walk(VX, vth)

    def p_look(self, st, now):
        self.stand(self.look_head)
        if now - self.t_phase >= LOOK_S:
            err = wrap(self.turn_target - st["yaw"])
            self.finish(True, f"home, facing the {self.face_src}", stop=False,
                        face_err_deg=round(math.degrees(err), 1), head_pitch=self.look_pitch)


# --- robot side --------------------------------------------------------------------------------------------------
def row_state(row):
    st = apc.parse_state(row)
    st["cmd"] = row.get("cmd")
    return st


class LogFollower:
    """The brain log from a byte offset, row by row, each row fed to the odometry; the newest state kept."""

    def __init__(self, path, offset, odom):
        self.f = open(path, "rb")
        self.f.seek(offset)
        self.odom, self.buf, self.last, self.rows = odom, b"", None, 0

    def feed(self, st):
        self.odom.update(st["t"], st["yaw"], st.get("cmd"), walking=st["mode"] == "walk" and bool(st.get("torque", True)))
        self.last = st
        self.rows += 1

    def poll(self):
        while True:
            chunk = self.f.read(1 << 16)
            if not chunk:
                break
            self.buf += chunk
            *lines, self.buf = self.buf.split(b"\n")
            for ln in lines:
                try:
                    self.feed(row_state(json.loads(ln)))
                except (ValueError, KeyError, TypeError):
                    continue
            if len(chunk) < (1 << 16):
                break

    def latest(self):
        self.poll()
        return self.last


def read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def read_caller(path=CALLER_FILE):
    """namecall_look.read_caller when it exists (R19, another session), else the file as written."""
    try:
        from namecall_look import read_caller as rc
        return rc(path=path)
    except (ImportError, AttributeError):
        return read_json(path)


def write_json(path, obj):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f)
    os.replace(tmp, path)


def last_row(path):
    with open(path, "rb") as f:
        f.seek(0, os.SEEK_END)
        size = f.tell()
        f.seek(max(0, size - 65536))
        lines = f.read().split(b"\n")
    for ln in reversed(lines):
        try:
            return row_state(json.loads(ln)), size
        except (ValueError, KeyError, TypeError):
            continue
    return None, size


def open_follower(start, log_path, v_real):
    if os.path.realpath(log_path) != os.path.realpath(start["log"]):
        sys.exit(f"brain log changed since --mark-start ({start['log']} -> {log_path}): the pose is lost")
    if os.path.getsize(log_path) < start["offset"]:
        sys.exit("brain log shorter than at --mark-start: the pose is lost")
    odom = Odometry(v_real=v_real)
    odom.t, odom.yaw = start.get("row_t", start["t"]), start["yaw0"]
    fol = LogFollower(log_path, start["offset"], odom)
    fol.poll()
    return odom, fol


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--mark-start", action="store_true")
    g.add_argument("--where", action="store_true")
    g.add_argument("--go-home", action="store_true")
    ap.add_argument("--cmd", default=CMD_FILE)
    ap.add_argument("--log", default=None, help="walk_wired log (default: the running walk_wired's)")
    ap.add_argument("--start-file", default=START_FILE)
    ap.add_argument("--caller-file", default=CALLER_FILE)
    ap.add_argument("--v-real", type=float, default=None, help="m/s at vx 0.25 (default approach.V_REAL)")
    ap.add_argument("--max-s", type=float, default=90.0)
    a = ap.parse_args(argv)
    log_path = a.log or apc.find_log()
    if not log_path:
        sys.exit("no walk_wired log found: start the brain from the app first")
    if a.mark_start:
        st, size = last_row(log_path)
        if st is None:
            sys.exit("no brain row to mark from")
        # t: the round's start on the A7Z clock (the caller record's t is time.time() there too); round: the caller
        # file's round id when it has one (another session adds it), so a go-home uses only this round's caller
        rec = dict(t=time.time(), row_t=st["t"], yaw0=st["yaw"], log=os.path.realpath(log_path), offset=size,
                   round=caller_round(read_caller(a.caller_file)))
        write_json(a.start_file, rec)
        print(json.dumps(rec))
        return
    start = read_json(a.start_file)
    if not start:
        sys.exit(f"no start pose in {a.start_file}: run --mark-start before the fetch")
    odom, fol = open_follower(start, log_path, a.v_real)
    if a.where:
        print(json.dumps(dict(odom.to_dict(), dist_m=round(odom.dist(), 3), rows=fol.rows)))
        return
    caller = read_caller(a.caller_file)
    caller = caller if caller_ok(caller, start, time.time()) else None
    print(f"caller: {'this round (' + str(caller_round(caller) or 't ' + str(caller['t'])) + ')' if caller else 'none for this round: facing the start heading'}", flush=True)
    ctl = GoHome(odom, start, caller, fol.latest, apc.send_file(a.cmd), read_cmd=lambda: read_json(a.cmd),
                 log=lambda s: print(s, flush=True), max_s=a.max_s)
    try:
        while ctl.phase not in ("done", "failed"):
            ctl.step()
            time.sleep(0.05)
    except KeyboardInterrupt:
        apc.send_file(a.cmd)({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0})
        print("interrupted: walk at zero command written")
        return
    print(json.dumps(ctl.result))


if __name__ == "__main__":
    main()
