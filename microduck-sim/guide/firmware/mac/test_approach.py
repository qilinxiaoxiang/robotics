"""approach.Approach on a fake robot: a unicycle that moves as the command says, the real duck_kin projection, and a
detection placed where the object's base projects. Runs anywhere with numpy (no MuJoCo, no cv2).

    python3 -m pytest -q test_approach.py
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach as apc  # noqa: E402
import duck_kin  # noqa: E402

STAND = {"left_hip_yaw": 0.0, "left_hip_roll": 0.0, "left_hip_pitch": 0.4525, "left_knee": -0.0046, "left_ankle": 0.4587,
         "neck_pitch": 0.3497, "head_pitch": 0.3497, "head_yaw": 0.0, "head_roll": 0.0, "right_hip_yaw": 0.0,
         "right_hip_roll": 0.0, "right_hip_pitch": -0.4525, "right_knee": 0.0046, "right_ankle": -0.4587}
KIN = duck_kin.DuckKin()   # the U20CAM (u20cam_intrinsics.json, u20cam_mount.json)
W, H = KIN.K.width, KIN.K.height


class FakeDuck:
    def __init__(self, obj, mode="walk", turn_gain=1.0):
        self.t, self.X, self.Y, self.th = 0.0, 0.0, 0.0, 0.0
        self.turn_gain, self.ok = turn_gain, True
        self.head_pitch_max = 1.32  # the head servo reaches 1.28-1.30 for a 1.4 command (robot 2026-10-30); a test
        #                             lowers it for the head that lagged its command while walking (2026-10-24)
        self.cut_px = 0   # > 0: the object stays in the picture, cut at the bottom, this many px after its base leaves
        self.obj, self.mode, self.cmd, self.sent = obj, mode, {}, []
        self.q = dict(STAND)
        self.frame_i, self.frame = 0, None
        self.frame_age = 0.1
        self.coast_m = 0.0   # m the robot runs on when a forward walk stops (the robot coasts 4-5 cm; a test sets more)

    def send(self, cmd):
        self.cmd = dict(cmd)
        self.sent.append((round(self.t, 2), dict(cmd)))

    def advance(self, dt=0.05):
        c = self.cmd
        if c.get("mode") == "walk":
            self.th += self.turn_gain * float(c.get("vtheta", 0)) * dt
            if c.get("vx"):
                self.walk_t0 = getattr(self, "walk_t0", None) or self.t
                # the gait gets going over about a second (robot 2026-10-30: 0-5 cm in the first 0.6-0.9 s of a
                # standing start); the controller's dead reckoning assumes the same (apc.V_ONSET_S)
                v = apc.V_REAL * (0.5 if self.t - self.walk_t0 < apc.V_ONSET_S else 1.0)
                v = -v if float(c["vx"]) < 0 else v   # walk61 walks backward too (sim and robot, 2026-11-12)
                self.walk_fwd = v > 0
            else:
                if getattr(self, "walk_t0", None) is not None and self.coast_m and self.walk_fwd:
                    self.X += self.coast_m * math.cos(self.th)
                    self.Y += self.coast_m * math.sin(self.th)
                self.walk_t0, v = None, 0.0
            self.X += v * math.cos(self.th) * dt
            self.Y += v * math.sin(self.th) * dt
            head = c.get("head") or {}
            for k in ("head_pitch", "head_yaw"):   # the walking policy ignores neck_pitch commands (robot: neck 0.2-0.4)
                self.q[k] = float(head.get(k, STAND[k]))
            self.q["head_pitch"] = min(self.q["head_pitch"], self.head_pitch_max)
            # the neck follows its command only weakly (robot 2026-11-12: command 0.35 reads 0.22, -0.75 reads 0.04)
            self.q["neck_pitch"] = 0.22 + 0.164 * (float(head.get("neck_pitch", STAND["neck_pitch"])) - 0.35)
        self.t += dt
        if int(self.t / 0.125) != int((self.t - dt) / 0.125):
            self.frame_i += 1
            self.frame = (np.zeros((H, W, 3), np.uint8), self.t - self.frame_age, self.frame_i)

    def state(self):
        return dict(t=self.t, mode=self.mode, torque=True, gb=(0.0, 0.0, -1.0), q=dict(self.q), yaw=self.th, ok=self.ok)

    def obj_robot(self):
        dx, dy = self.obj[0] - self.X, self.obj[1] - self.Y
        return apc.rotate(dx, dy, self.th)

    def detect(self, frame, accept=None):
        x, y = self.obj_robot()
        r = math.hypot(x, y)
        if r < 0.05:
            return None
        bx, by = x * (r - 0.02) / r, y * (r - 0.02) / r   # the base edge, obj_radius nearer than the centre
        uv = KIN.ground_to_pixel(bx, by, self.q, (0.0, 0.0, -1.0))
        if uv is None or not 0 <= uv[0] < W:
            return None
        if self.cut_px and H <= uv[1] < H + self.cut_px:   # base under the picture, top still in it
            return dict(cx=uv[0], cy=H - 10, base_cx=uv[0], bbox=(uv[0] - 10, H - 20, 20, 20), area=200)
        if not 0 <= uv[1] < H:
            return None
        return dict(cx=uv[0], cy=uv[1] - 10, base_cx=uv[0], bbox=(uv[0] - 10, uv[1] - 20, 20, 20), area=400)


def drive(duck, max_s=60.0, *, stop_near=None):
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None, stop_near=stop_near)
    while ctl.phase not in ("done", "failed") and duck.t < max_s:
        duck.advance()
        ctl.step()
    return ctl


def walk_cmds(duck):
    return [c for _, c in duck.sent if c.get("mode") == "walk" and (c.get("vx") or c.get("vtheta"))]


def test_walks_and_arcs_to_a_front_right_object():
    duck = FakeDuck((0.7, -0.25))
    ctl = drive(duck)
    assert ctl.result["ok"], ctl.result
    x, y = duck.obj_robot()
    assert apc.DONE_R[0] <= math.hypot(x, y) <= apc.DONE_R[1] and abs(math.atan2(y, x)) < apc.DONE_BEARING
    walks = walk_cmds(duck)
    assert walks and all(c.get("for_s") == apc.CMD_FOR_S for c in walks)       # hold-to-walk: stops by itself
    assert all(abs(c["vtheta"]) <= (apc.VTH_ARC if c["vx"] else apc.VTH_SPIN) + 1e-9 for c in walks)
    assert all(c["vx"] in (0.0, apc.VX) for c in walks)
    assert any(c["vtheta"] < 0 for c in walks)                                    # turned right
    assert all(abs(c.get("head", {}).get("head_yaw", 0.0)) <= apc.HEAD_YAW_WALK + 1e-9 for c in walks)


def test_first_forward_steps_keep_the_ball_in_view():
    duck = FakeDuck((0.8, 0.0))
    drive(duck)
    t0 = next(t for t, c in duck.sent if c.get("vx"))
    early = [c for t, c in duck.sent if c.get("vx") and t < t0 + apc.HEAD_FREE_S - 0.06]
    late = [c for t, c in duck.sent if c.get("vx") and t > t0 + apc.HEAD_FREE_S + 0.1]
    assert early and all(c.get("head", {}).get("head_yaw") == 0.0 for c in early)
    for c in early:
        neck, pitch = read_1128(c["head"])
        uv = KIN.ground_to_pixel(0.78, 0.0, dict(STAND, neck_pitch=neck, head_pitch=pitch), duck_kin.UPRIGHT)
        assert uv is not None and 0 < uv[0] < W and 0 < uv[1] < H, (c, uv)
    assert late and all("head" in c and c["head"]["head_pitch"] <= apc.HEAD_PITCH_WALK[1] + 1e-9 for c in late)


def test_near_walk_start_keeps_the_pitch_that_saw_the_ball():
    duck = FakeDuck((0.26, 0.075))
    drive(duck, stop_near=(0.087, 0.025))
    t0 = next(t for t, cmd in duck.sent if cmd.get("vx"))
    prior = [cmd for t, cmd in duck.sent if t < t0 and "head" in cmd][-1]
    first = next(cmd for _, cmd in duck.sent if cmd.get("vx"))
    assert first["head"]["head_pitch"] == prior["head"]["head_pitch"]
    assert first["head"]["head_pitch"] != apc.DEFAULT_HEAD["head_pitch"]
    assert first["head"]["head_yaw"] == 0.0


def test_object_beside_turns_in_place_then_arrives():
    duck = FakeDuck((0.34, 0.195))   # 30 deg left at 0.39 m: in the straight-ahead picture, beyond FACE_START
    ctl = drive(duck)
    assert ctl.result["ok"], ctl.result
    walks = walk_cmds(duck)
    assert walks[0]["vx"] == 0.0 and walks[0]["vtheta"] == apc.VTH_SPIN   # turned in place first
    x, y = duck.obj_robot()
    assert apc.DONE_R[0] <= math.hypot(x, y) <= apc.DONE_R[1] and abs(math.atan2(y, x)) < apc.DONE_BEARING


def test_object_moved_beside_when_close_turns_in_place():
    duck = FakeDuck((0.5, 0.0))
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    moved = False
    while ctl.phase not in ("done", "failed") and duck.t < 60:
        duck.advance()
        ctl.step()
        x, y = duck.obj_robot()
        if not moved and math.hypot(x, y) < 0.4:   # still in the picture after the move (closer it would walk past
            ax, ay = apc.rotate(0.0, 0.15, -duck.th)   # 15 cm to the robot's left; it into the blind zone beside a foot)
            duck.obj = (duck.obj[0] + ax, duck.obj[1] + ay)
            moved = True
    assert moved and ctl.result["ok"], ctl.result
    assert any(c["vx"] == 0.0 and c["vtheta"] > 0 for c in walk_cmds(duck))


def test_object_behind_is_not_searched_for():
    duck = FakeDuck((-0.4, -0.2))
    ctl = drive(duck, 30.0)
    assert not ctl.result["ok"] and not walk_cmds(duck), ctl.result


def test_a_turn_the_wrong_way_stops_the_run():
    duck = FakeDuck((0.8, -0.3), turn_gain=-1.0)   # commanded right, turns left (the first robot run)
    ctl = drive(duck)
    assert not ctl.result["ok"] and ("wrong way" in ctl.result["why"] or "not following" in ctl.result["why"])
    assert duck.th < math.radians(60)              # stopped before it turned far (in place: 29 deg/s for ~1.5-2 s)


def test_a_turn_in_place_carries_the_object_past_straight_ahead():
    """The robot springs back about 10 deg when a spin stops, so a turn that stops at straight ahead ends short."""
    duck = FakeDuck((0.5, -0.3))   # 31 deg right: the scan has no head yaw, so it must be in the straight-ahead picture
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    was_face, ended = False, None
    while ended is None and duck.t < 30.0:
        duck.advance()
        ctl.step()
        was_face = was_face or ctl.phase == "face"
        if was_face and ctl.phase != "face":
            ended = math.atan2(ctl.est[1], ctl.est[0])
    assert ended is not None and ended > 0   # started to the right, ends a little to the left
    assert ended < math.radians(25)


def test_a_blob_cut_at_the_bottom_does_not_walk_it_over():
    duck = FakeDuck((0.6, 0.0))
    duck.head_pitch_max = 0.7   # the picture's bottom edge ~0.2 m out, as when it walked onto the object
    duck.cut_px = 400   # the robot run: a tall object stays visible, cut, long after its base left the picture
    ctl = drive(duck)
    x, y = duck.obj_robot()
    assert ctl.result["ok"], ctl.result
    assert abs(ctl.result["r"] - math.hypot(x, y)) < 0.02, (ctl.result, x, y)   # cut blobs read it too far
    assert math.hypot(x, y) >= 0.09


def test_stale_state_never_starts_a_walk():
    duck = FakeDuck((0.7, 0.0))
    duck.ok = False
    ctl = drive(duck, 20.0)
    assert not ctl.result["ok"] and "stale" in ctl.result["why"] and not walk_cmds(duck)


def test_a_moved_object_is_followed():
    duck = FakeDuck((0.9, 0.0))
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    while ctl.phase not in ("done", "failed") and duck.t < 60:
        if abs(duck.t - 3.0) < 0.026:
            duck.obj = (duck.obj[0], -0.2)        # moved 20 cm to the right mid-walk
        duck.advance()
        ctl.step()
    assert ctl.result["ok"], ctl.result
    x, y = duck.obj_robot()
    assert math.hypot(x, y) <= apc.DONE_R[1] and abs(math.atan2(y, x)) < apc.DONE_BEARING


def test_guard_trip_ends_the_run():
    duck = FakeDuck((0.8, 0.0))
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    while ctl.phase != "approach" and duck.t < 10:
        duck.advance()
        ctl.step()
    duck.mode = "stand"
    n_sent = len(duck.sent)
    duck.advance()
    ctl.step()
    assert ctl.phase == "failed" and "stand" in ctl.result["why"]
    # the guard's stand stays: no walk command after the trip (2026-11-06, a walk written back made the duck fall)
    assert not [c for _, c in duck.sent[n_sent:] if c.get("mode") == "walk"], duck.sent[n_sent:]


def test_old_frames_are_not_used():
    duck = FakeDuck((0.6, 0.0))
    duck.frame_age = apc.FRAME_MAX_AGE_S + 0.2
    ctl = drive(duck, 8.0)
    assert ctl.phase != "approach" and ctl.est is None


def test_stop_goes_out_at_once():
    duck = FakeDuck((0.7, 0.0))
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    while ctl.phase != "settle" and duck.t < 40:
        duck.advance()
        ctl.step()
    t, c = duck.sent[-1]
    assert ctl.phase == "settle" and t == round(duck.t, 2) and not c["vx"] and not c["vtheta"] and "for_s" not in c


def test_log_rows_parse_in_walk_brain_order():
    import walk_brain
    row = dict(t=1.0, mode="walk", torque=True, gb=[0.0, 0.0, -1.0], q=[STAND[n] for n in walk_brain.NAMES])
    assert apc.parse_state(row)["q"] == STAND


def test_a_spin_never_changes_the_head_command():
    """All three spin falls of 2026-11-01 had the head moving during the spin."""
    sent = []
    a = apc.Approach.__new__(apc.Approach)
    a.now, a.walk_t0, a.exit, a.turn, a.turn_t0 = (lambda: 5.0), 1.0, None, 1, 4.0
    a.yaws, a.est, a.head = apc.collections.deque(), (0.2, 0.1), {"head_pitch": 0.72, "head_yaw": 0.0}
    a.send = sent.append
    a.aim_head = lambda *x, **k: {"head_pitch": 1.1, "head_yaw": 0.0}
    a.spin_head = {"head_pitch": 0.72, "head_yaw": 0.0}
    a.walk(0.0, 0.5, {})
    assert sent[-1]["head"]["head_pitch"] == 0.72
    a.spin_head = None
    a.walk(0.0, 0.5, {})
    assert "head" not in sent[-1]


def test_head_does_not_look_down_while_the_body_rocks():
    """Robot 2026-11-06: the 'already at' path lowered the head 1 s after a turn in place while the trunk still rocked
    (gyro median 0.97 rad/s) and the duck fell forward. The settle now waits for STILL_S of a calm gyro."""
    duck = FakeDuck((0.35, 0.0))
    rock = {"on": False, "done": False}   # the body rocks from the first step until the test calms it
    base_state = duck.state

    def state():
        if not rock["done"] and (duck.cmd.get("vx") or duck.cmd.get("vtheta")):
            rock["on"] = True
        return dict(base_state(), gyro=(0.0, 1.0 if rock["on"] else 0.05, 0.0))
    duck.state = state
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    t_settle = None
    while duck.t < 30 and (t_settle is None or duck.t < t_settle + 3.0):
        duck.advance()
        ctl.step()
        if ctl.phase == "settle" and t_settle is None:
            t_settle = duck.t
        assert ctl.phase != "measure", "measured while the body rocked"
        if t_settle is not None:
            assert duck.cmd.get("head", {}).get("head_pitch", 0) <= apc.DEFAULT_HEAD["head_pitch"] + 1e-6, duck.cmd
    assert t_settle is not None, ctl.phase
    rock["on"], rock["done"] = False, True
    t_calm = duck.t
    while ctl.phase == "settle" and duck.t < t_calm + 6:
        duck.advance()
        ctl.step()
    assert ctl.phase != "settle" and duck.t - t_calm >= apc.STILL_S - 0.06, (ctl.phase, duck.t - t_calm)


def test_an_overshooting_turn_in_place_does_not_ping_pong():
    """Robot 2026-11-06 (table and carpet): every in-place turn stopped 13-22 deg past straight ahead; with a 15 deg
    re-turn limit the duck turned back and forth 6 times and fell on the 7th. After the first turn the arcs take the
    residual: at most FACE_MAX_N turns, no back-and-forth."""
    duck = FakeDuck((0.30, -0.12))
    over = math.radians(18)
    base_advance = duck.advance
    spin = {"dir": 0}

    def advance(dt=0.05):
        c = duck.cmd
        d = 0 if c.get("vx") else int(math.copysign(1, c.get("vtheta", 0))) if c.get("vtheta") else 0
        if spin["dir"] and d == 0:
            duck.th += spin["dir"] * over      # the turn coasts on after the stop
        spin["dir"] = d
        base_advance(dt)
    duck.advance = advance
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    faces = 0
    prev = None
    while ctl.phase not in ("done", "failed") and duck.t < 60:
        duck.advance()
        ctl.step()
        if ctl.phase == "face" and prev != "face":
            faces += 1
        prev = ctl.phase
    spins = [c for _, c in duck.sent if c.get("mode") == "walk" and not c.get("vx") and c.get("vtheta")]
    assert faces <= 2, faces
    assert all(abs(c["vtheta"]) <= 0.3 + 1e-9 for c in spins), {c["vtheta"] for c in spins}
    assert ctl.result["ok"], ctl.result


class SlowConfirm:
    """A detector like ball_detect: the candidate is in the picture at once (pending), the confirmed box comes after
    confirm_s of looking at it without a break."""
    def __init__(self, duck, confirm_s):
        self.duck, self.confirm_s, self.pending, self.since = duck, confirm_s, False, None

    def __call__(self, frame, accept=None, ctx=None, late_ok=True):
        det = self.duck.detect(frame, accept)
        if det is None:
            self.pending, self.since = False, None
            return None
        self.since = self.duck.t if self.since is None else self.since
        self.pending = self.duck.t - self.since < self.confirm_s
        return None if self.pending else dict(det, ctx=ctx)


def scan_result(confirm_s):
    duck = FakeDuck((0.9, 0.0))   # seen only in the last scan pose (pitch 0.5; pitch 0.9 shows the floor to about 0.6 m)
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, SlowConfirm(duck, confirm_s),
                       now=lambda: duck.t, log=lambda s: None)
    while ctl.phase in ("start", "search") and duck.t < 60.0:
        duck.advance()
        ctl.step()
    return ctl


def test_the_scan_waits_on_a_candidate_the_detector_has_not_confirmed_yet():
    """Robot 2026-11-12 (seepick_1112m), Shawn: "球都出现在视野里面了，还是不看球": the scan left each head pose on its
    timer although the ball was in the picture and the learned detector needs about a second per look."""
    for confirm_s in (0.0, 1.5):
        ctl = scan_result(confirm_s)
        assert ctl.phase in ("ready", "approach"), ctl.result


def test_a_turn_in_place_from_standing_keeps_the_head_command():
    """All three spin falls of 2026-11-01 began with the head moving. A turn started from the stand before a walk
    carries the head command of that stand; without one walk_brain eases the head to the default pose as it starts."""
    duck = FakeDuck((0.34, 0.195))   # 30 deg left: a turn in place before the first walk
    drive(duck)
    i0 = next(i for i, (_, c) in enumerate(duck.sent) if not c.get("vx") and c.get("vtheta"))
    assert not any(c.get("vx") for _, c in duck.sent[:i0])          # entered from standing, not from a walk
    stood = duck.sent[i0 - 1][1]["head"]
    assert stood["head_pitch"] > apc.DEFAULT_HEAD["head_pitch"] + 0.1   # the head was on the object, not at default
    spin = []
    for _, c in duck.sent[i0:]:
        if c.get("vx") or not c.get("vtheta"):
            break
        spin.append(c)
    assert spin and all(c.get("head") == stood for c in spin), spin[:2]


def test_a_ball_lost_close_by_is_reported_as_lost_at_the_feet():
    """The walk stops near the ball and the lowest look does not show it: it is under the picture at the toes. The
    run ends with LOST_AT_FEET (the caller steps back); no blind arrival, no scan from there, no NOT_IN_VIEW."""
    duck = FakeDuck((0.6, 0.0))
    duck.coast_m = 0.09   # runs on further than the 4-5 cm on record, so the ball ends under the picture
    ctl = drive(duck)
    x, y = duck.obj_robot()
    assert x < 0.073, x   # nearer than the lowest look shows
    assert not ctl.result["ok"] and ctl.result["why"] == apc.LOST_AT_FEET, ctl.result
    assert duck.sent[-1][1]["head"]["head_pitch"] == apc.NEAR_HEAD["head_pitch"]   # the head stays down
    assert not any(c.get("vtheta") for _, c in duck.sent if not c.get("vx"))        # no turn in place


def test_an_object_inside_the_arrival_range_is_measured_not_walked_at():
    """An object the scan finds inside the range p_measure accepts as arrived (0.19 m ahead; beyond NEAR_KEEP_R, so it
    goes through "ready") is measured from where the robot stands. A walk from there coasts 4-5 cm into the blind zone
    (the second walk from 0.174 m, 2026-10-30)."""
    duck = FakeDuck((0.19, 0.0))
    ctl = drive(duck)
    assert ctl.result["ok"], ctl.result
    assert not walk_cmds(duck), walk_cmds(duck)[:2]
    assert abs(ctl.result["x"] - 0.19) < 0.02


def test_continuous_sweep_with_colour_detector_covers_near_floor():
    duck = FakeDuck1128((-1.0, 0.0))
    ctl = drive(duck, max_s=90)
    assert ctl.result["why"] == apc.NOT_IN_VIEW
    assert not walk_cmds(duck)
    heads = [cmd["head"] for _, cmd in duck.sent if "head" in cmd]
    assert heads[0]["head_pitch"] < 0.5
    assert max(h["head_pitch"] for h in heads) > 1.3
    assert len({round(h["head_pitch"], 2) for h in heads}) > 16


# --- YOLO-World alone (--detector yoloworld): one slow pass at a time, every box one pass late -----------------------
class SlowLearned:
    """Like ball_detect.LearnedDetect with a pass of period_s: a frame handed in while no pass runs starts one; the box
    comes back period_s later with the ctx of ITS frame (the duck's pose when it was taken)."""
    pending, late_always = False, True

    def __init__(self, duck, period_s):
        self.duck, self.period = duck, period_s
        self.job = None     # (done_t, det or None, ctx)
        self.n = 0
        self.done_caps = []
        self.done_ctx = None

    def __call__(self, frame, accept=None, ctx=None, late_ok=True):
        out = None
        if self.job is not None and self.duck.t >= self.job[0]:
            _, det, jctx = self.job
            self.done_caps.append(jctx["t_cap"])
            self.done_ctx = jctx
            self.job = None
            out = None if det is None else dict(det, ctx=jctx)
        if self.job is None:
            self.job = (self.duck.t + self.period, self.duck.detect(frame, accept), ctx)
            self.n += 1
        return out


def drive_slow(duck, period_s, max_s=90.0):
    det = SlowLearned(duck, period_s)
    logs = []
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, det,
                       now=lambda: duck.t, log=logs.append)
    while ctl.phase not in ("done", "failed") and duck.t < max_s:
        duck.advance()
        ctl.step()
    return ctl, logs


def test_waits_scale_with_a_slow_detector_and_stay_put_at_camera_rate():
    duck = FakeDuck((0.7, 0.0))
    fast = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                        now=lambda: duck.t, log=lambda s: None)
    assert fast.wait(apc.LOST_S, apc.LOST_PERIODS) == apc.LOST_S and not fast.slow()
    slow = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, SlowLearned(duck, 0.7),
                        now=lambda: duck.t, log=lambda s: None)
    assert slow.slow()
    assert slow.wait(apc.LOST_S, apc.LOST_PERIODS) == 4 * 0.7
    assert slow.wait(apc.NEAR_BLIND_S, apc.NEAR_BLIND_PERIODS) == 2 * 0.7
    assert slow.wait(apc.READY_SEE_S, apc.READY_SEE_PERIODS) == apc.READY_SEE_S   # 3.0 s already covers 4 passes


def test_yoloworld_alone_at_a7z_like_rate_arrives():
    """Shawn 2026-11-27: YOLO-World instead of the colour filter. A pass every 0.7 s (YOLOE took 0.74 s on the A7Z
    with 2 threads; World M is bigger): with the camera-rate waits the walk stopped as lost after 1.5 s."""
    for obj in ((0.7, -0.25), (0.9, 0.0), (0.5, 0.2)):
        duck = FakeDuck(obj)
        ctl, logs = drive_slow(duck, 0.7)
        assert ctl.result["ok"], (obj, ctl.result, logs[-6:])
        x, y = duck.obj_robot()
        assert apc.YW_DONE_R[0] <= math.hypot(x, y) <= apc.YW_DONE_R[1], (obj, x, y)


def test_yoloworld_alone_walks_in_bursts_and_measures_standing():
    """A7Z pass 2.8 s (2 threads, 2026-11-27): no walk longer than BURST_M between looks, every turn in place at most
    BURST_TURN, and the arrival measured from frames taken standing."""
    for obj in ((0.9, 0.0), (0.6, 0.35)):
        duck = FakeDuck(obj)
        ctl, logs = drive_slow(duck, 2.8, max_s=240.0)
        assert ctl.result["ok"], (obj, ctl.result, logs[-8:])
        assert any("burst done" in s for s in logs), logs
        # each stretch of forward walk commands between stands is one burst
        runs, cur, t_prev = [], 0.0, None
        for t, c in duck.sent:
            moving = c.get("mode") == "walk" and c.get("vx")
            if moving:
                cur += (t - t_prev) if t_prev is not None else 0.0
                t_prev = t
            else:
                if cur:
                    runs.append(cur)
                cur, t_prev = 0.0, None
        assert runs and max(runs) <= apc.BURST_MAX_S + 0.3, runs
        assert all("turn burst" not in s or abs(float(s.split("turn burst ")[1].split(" deg")[0])) <= 25 for s in logs)


def test_yoloworld_stops_at_about_22_cm_and_measures_standing_at_pitch_0_9():
    """Robot 2026-11-27 16:37 (voice_fetch_1127-163750): stopped a few cm ahead of the toes, and in the lowest look
    YOLO-World missed the ball and boxed the left foot. With YOLO-World alone: stop at YW_STOP_R (the robot coasts 4-5
    cm, so it stands about 0.22 m off), measure standing at head pitch 0.9, never the lowest look, and report that
    standing measurement."""
    for obj in ((0.77, 0.0), (0.9, -0.12), (0.6, 0.15)):
        duck = FakeDuck(obj)
        duck.coast_m = 0.045
        ctl, logs = drive_slow(duck, 2.8, max_s=240.0)
        res = ctl.result
        assert res["ok"], (obj, res, logs[-8:])
        x, y = duck.obj_robot()
        r = math.hypot(x, y)
        assert 0.17 <= r <= apc.YW_DONE_R[1], (obj, r)
        assert abs(res["r"] - r) < 0.04 and abs(res["x"] - x) < 0.04 and abs(res["y"] - y) < 0.04, (res, x, y)
        assert res["measured"] == "standing" and res["head_pitch"] == apc.YW_HEAD_PITCH_MAX, res
        assert "bearing_deg" in res
        pitches = [c["head"]["head_pitch"] for _, c in duck.sent if c.get("head") and "head_pitch" in c["head"]]
        assert max(pitches) <= apc.YW_HEAD_PITCH_MAX + 1e-9, max(pitches)
        assert all(c.get("head", {}).get("neck_pitch") != apc.NEAR_HEAD["neck_pitch"] for _, c in duck.sent)


def test_colour_detector_preserves_its_approach_range():
    duck = FakeDuck((0.5, 0.0))
    fast = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                        now=lambda: duck.t, log=lambda s: None)
    assert not fast.yw and fast.stop_r == apc.STOP_R and fast.done_r == apc.DONE_R


def test_yoloworld_rejects_the_own_foot_box_of_the_robot_photo():
    """The 11-27 photo after the stop, lowest look (head reads about 1.27, neck 0.04): dr.onnx boxed the left foot at
    (235,241,14,14) and missed the ball (about 40 px at (390,100)). The foot box projects to about x 0.10 y 0.02, outside
    OWN_FOOT_*, so only the YOLO-World foot filter drops it; the ball's box still passes."""
    st = dict(t=0.0, mode="walk", torque=True, gb=(0.0, 0.0, -1.0), yaw=0.0, ok=True,
              q=dict(STAND, head_pitch=1.27, neck_pitch=0.04))
    foot, ball = (235, 241, 14, 14), (370, 80, 40, 40)
    plain = apc.below_horizon(KIN, st, W, H)
    yw = apc.below_horizon(KIN, st, W, H, foot_clear=True)
    p = KIN.pixel_to_ground(242, 255, st["q"], st["gb"], W, H)
    assert p[0] >= apc.OWN_FOOT_X or abs(p[1]) <= apc.OWN_FOOT_Y[0], p   # the old filter cannot see it as a foot
    assert plain(*foot) and not yw(*foot)
    assert yw(*ball)
    v = apc.foot_row(KIN, st, W, H)
    assert v is not None and 120 < v < 255, v
    # in the 0.9 look the feet are under the picture: nothing in it is cut away by the row
    st9 = dict(st, q=dict(STAND, head_pitch=0.9))
    assert apc.foot_row(KIN, st9, W, H) >= H


def test_a_yoloworld_box_at_the_feet_is_never_taken():
    """A background pass may hand back a box its accept never ruled on; look() drops any YOLO-World box nearer than
    YW_FOOT_CLEAR_X, so a false foot box never becomes the estimate."""
    duck = FakeDuck((3.0, 0.0))   # the ball out of sight; only the false foot box is ever returned

    class FootBox(SlowLearned):
        def __call__(self, frame, accept=None, ctx=None, late_ok=True):
            uv = KIN.ground_to_pixel(0.10, 0.02, self.duck.q, (0.0, 0.0, -1.0))
            if uv is None or not (0 <= uv[1] < H):
                return None
            self.n_out += 1
            return dict(cx=uv[0], cy=uv[1] - 7, base_cx=uv[0], bbox=(uv[0] - 7, uv[1] - 14, 14, 14), area=196,
                        ctx=dict(duck.state(), t_cap=duck.t, walked=0.0))
    det = FootBox(duck, 2.8)
    det.n_out = 0
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, det,
                       now=lambda: duck.t, log=lambda s: None)
    low = dict(head_pitch=1.32, neck_pitch=0.04)   # the lowest look as read back on the robot: the foot is in the picture
    returned = 0
    for _ in range(40):
        duck.advance()
        duck.q.update(low)
        n = det.n_out
        ctl.step()
        returned += det.n_out - n
        assert ctl.est is None, ctl.est   # the ball is out of sight: any estimate would be the foot
    assert returned >= 10, returned


def test_a_late_box_is_moved_by_the_walk_since_its_frame():
    """A box from a frame taken while walking arrives a pass later: the estimate must be the object where it is now
    (0.15 m/s x 0.7 s = 10 cm), not where it was relative to the robot when the frame was taken."""
    duck = FakeDuck((0.9, 0.0))
    det = SlowLearned(duck, 0.7)
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, det,
                       now=lambda: duck.t, log=lambda s: None)
    errs = []
    while ctl.phase not in ("done", "failed") and duck.t < 90:
        duck.advance()
        before, walking = ctl.seen_t, ctl.walk_t0 is not None
        ctl.step()
        if walking and ctl.est is not None and ctl.seen_t != before and ctl.seen_cap_t < duck.t - 0.5:
            x, y = duck.obj_robot()
            errs.append(abs(ctl.est[0] - x))
    assert ctl.result["ok"], ctl.result
    assert errs, "no late box arrived while walking"
    assert max(errs) < 0.06, errs


def test_learned_detect_measures_its_period_and_returns_the_ctx_of_its_frame():
    import threading
    import time as _t

    import ball_detect
    gate = threading.Event()

    def learned(frame, accept=None):
        _t.sleep(0.05)
        gate.set()
        return dict(cx=1.0, cy=2.0, base_cx=1.0, area=20, bbox=(0, 0, 4, 5), n_blobs=1)
    d = ball_detect.LearnedDetect(learned, period0=1.0)
    assert d(np.zeros((4, 4, 3), np.uint8), ctx={"frame": 1}) is None    # handed to the worker, nothing back yet
    assert gate.wait(2.0)
    _t.sleep(0.05)
    got = d(np.zeros((4, 4, 3), np.uint8), ctx={"frame": 2})
    assert got is not None and got["ctx"] == {"frame": 1}
    assert 0.04 <= d.period <= 0.2, d.period
    assert not d.pending and d.late_always


def test_colour_stays_the_default_detector():
    import argparse
    src = open(os.path.join(HERE, "approach.py")).read()
    assert 'default=os.environ.get("APPROACH_DETECTOR", "colour")' in src
    det = apc.make_detector("colour", (170, 60, 80), (22, 255, 255))
    assert not hasattr(det, "pending")



class NearBlindLearned(SlowLearned):
    """YOLO-World as on the robot 2026-11-27 17:06: finds the ball far out, returns nothing once it is nearer than blind_r."""
    def __init__(self, duck, period_s, blind_r=0.33):
        super().__init__(duck, period_s)
        self.blind_r = blind_r

    def __call__(self, frame, accept=None, ctx=None, late_ok=True):
        out = super().__call__(frame, accept, ctx, late_ok)
        x, y = self.duck.obj_robot()
        return None if math.hypot(x, y) < self.blind_r else out


def test_yoloworld_near_blind_stop_is_measured_by_the_gated_colour_filter():
    """Robot 2026-11-27 17:06 (voice_fetch_1127-170639): stood about 0.25 m off with the ball in the picture centre, the
    model lost it and the run ended "lost at the feet". With the colour filter for the standing measure it arrives."""
    for use_colour in (False, True):
        duck = FakeDuck((0.7, 0.05))
        duck.coast_m = 0.045
        logs = []
        ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send,
                           NearBlindLearned(duck, 2.8), now=lambda: duck.t, log=logs.append,
                           near_colour=duck.detect if use_colour else None)
        while ctl.phase not in ("done", "failed") and duck.t < 240.0:
            duck.advance()
            ctl.step()
        if use_colour:
            assert ctl.result["ok"], (ctl.result, logs[-8:])
            x, y = duck.obj_robot()
            assert abs(ctl.result["r"] - math.hypot(x, y)) < 0.04, (ctl.result, x, y)
            assert any(r.get("meas", {}).get("source") == "colour" for r in ctl.trace)
        else:
            assert not ctl.result["ok"], ctl.result


def test_yoloworld_stop_with_the_ball_off_the_picture_looks_round_before_giving_up():
    """Robot 2026-11-27 17:18 (voice_fetch_1127-171749): the robot yawed as it stopped and the ball (x 0.22 y -0.13) left
    the pitch-0.9 picture; "lost at the feet" with no look round. Now the head turns toward the estimate first."""
    duck = FakeDuck((0.22, -0.13))
    logs = []
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send,
                       NearBlindLearned(duck, 2.8, blind_r=0.0), now=lambda: duck.t, log=logs.append,
                       near_colour=duck.detect)
    st = duck.state()
    ctl.est, ctl.est_t, ctl.est_yaw = (0.22, -0.13), st["t"], st["yaw"]
    ctl.phase, ctl.t_phase, ctl.head = "measure", duck.t, dict(apc.YW_MEASURE_HEAD)
    ctl.meas = []
    ctl.detect = lambda *a, **k: None   # the model sees nothing, as on the robot
    ctl.near_colour = lambda f, accept=None: None   # and nothing in the turned-away picture either
    while duck.t < 30.0 and not any("look with head yaw" in s for s in logs) and ctl.phase not in ("done", "failed"):
        duck.advance()
        ctl.step()
    assert any("look with head yaw -0.5" in s for s in logs), logs[-6:]


# --- YOLOE alone (--detector yoloe), the fetch's detector since 2026-11-28 (Shawn: "换回YOLOE") -----------------------
def test_foot_green_share_drops_a_foot_box_and_keeps_a_ball_box():
    """The feet are yellow-green on top: a box with >= FOOT_GREEN_SHARE of that green is a foot. On the V0 test set
    (extensions/vision-detector-20261128/tools/foot_filter_check.py) it dropped 0 of 84 YOLOE ball boxes and 5 of 6
    false ones."""
    import pytest
    cv2 = pytest.importorskip("cv2")
    img = np.full((360, 640, 3), 120, np.uint8)
    cv2.rectangle(img, (200, 240), (230, 270), (40, 200, 170), -1)    # BGR yellow-green: hue about 35
    cv2.circle(img, (400, 120), 15, (40, 110, 240), -1)                # BGR orange ball
    assert apc.foot_green_share(img, (200, 240, 30, 30)) >= apc.FOOT_GREEN_SHARE
    assert apc.foot_green_share(img, (385, 105, 30, 30)) < 0.01
    assert apc.foot_green_share(img, (700, 400, 10, 10)) == 0.0        # off the picture


def test_yoloe_is_a_learned_alone_detector_with_its_own_model_and_threshold():
    import pytest
    pytest.importorskip("cv2")
    pytest.importorskip("onnxruntime")
    import learned_target
    if not os.path.exists(learned_target.MODEL):
        pytest.skip("learned_target.onnx not on this machine")
    det = apc.make_detector("yoloe", (170, 60, 80), (22, 255, 255), threaded=False, period0=apc.YOLOE_PERIOD0)
    assert det.kind == "yoloe" and det.late_always and not det.pending
    assert os.path.samefile(det.learned.model, learned_target.MODEL)
    assert det.learned.conf == apc.YOLOE_CONF == learned_target.CONF
    assert det.period == apc.YOLOE_PERIOD0


def test_every_learned_alone_detector_gets_the_learned_stop_and_foot_clear():
    src = open(os.path.join(HERE, "approach.py")).read()
    assert '"yoloe"' in src.split('ap.add_argument("--detector", choices=')[1].split("\n")[0]
    assert 'args.detector == "yoloworld"' not in src and "args.detector == 'yoloworld'" not in src
    assert set(apc.LEARNED_ALONE) == {"yoloworld", "yoloe"}


def low_look_run(gyro_at):
    """Request the lowest look continuously. gyro_at(t, t_low) gives |trunk gyro| (t_low: when the low
    pose first went out, None before). Returns (t_low, the commands sent after it)."""
    duck = FakeDuck((0.5, 0.0))
    duck.detect = lambda frame, accept=None: None
    seen = {"t_low": None}
    base = duck.state

    def state():
        return dict(base(), gyro=(0.0, gyro_at(duck.t, seen["t_low"]), 0.0))
    duck.state = state
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    # Exercise the rocking guard directly, independently of the continuously changing search trajectory.
    while duck.t < 6:
        duck.advance()
        st = duck.state()
        w = abs(st["gyro"][1])
        if w > apc.STILL_GYRO:
            ctl.rock_t = duck.t
        if w > apc.HEAD_SWING_GYRO:
            ctl.rock_hard_t = duck.t
        ctl.stand(apc.NEAR_HEAD)
        if seen["t_low"] is None and duck.cmd.get("head", {}).get("head_pitch") == apc.NEAR_HEAD["head_pitch"]:
            seen["t_low"] = duck.t

    after = [c for t, c in duck.sent if seen["t_low"] is not None and t >= seen["t_low"]]
    return seen["t_low"], after


def test_the_head_swing_after_the_low_look_does_not_lift_the_head():
    """Robot 2026-11-28 (seepick_q0r_dry_1128): lowering the head shook the trunk to 0.6-0.8 rad/s (one tick 1.01),
    over STILL_GYRO; the head went back up and bobbed 20 times in 58 s. Once the low pose is out on a calm body only
    rocking over HEAD_SWING_GYRO lifts it."""
    t_low, after = low_look_run(lambda t, t_low: 0.6 if t_low is not None and t < t_low + 0.4 else 0.05)
    assert t_low is not None
    assert all(c["head"]["head_pitch"] == apc.NEAR_HEAD["head_pitch"] for c in after), [c["head"] for c in after][:5]


def test_real_rocking_after_the_low_look_still_lifts_the_head():
    t_low, after = low_look_run(lambda t, t_low: 1.5 if t_low is not None and t < t_low + 0.4 else 0.05)
    assert t_low is not None
    assert any(c["head"]["head_pitch"] <= apc.DEFAULT_HEAD["head_pitch"] + 1e-6 for c in after)
    assert after[-1]["head"]["head_pitch"] == apc.NEAR_HEAD["head_pitch"]   # down again once calm


def test_a_body_rocking_before_the_low_look_still_delays_it():
    """The 2026-11-06 post-turn rocking (median 0.97 rad/s) is refused at STILL_GYRO before the low pose first goes
    out; 0.7 rad/s, under HEAD_SWING_GYRO, must still hold it back."""
    calm_t = 2.0
    t_low, _ = low_look_run(lambda t, t_low: 0.7 if t < calm_t else 0.05)
    assert t_low is not None and t_low >= calm_t + apc.STILL_S - 0.06, t_low


def test_measure_resends_the_head_held_up_on_a_rocking_tick():
    """Robot 2026-11-28: a measurement ran with the head at the default pose; p_measure never sent the head again."""
    duck = FakeDuck((0.19, 0.0))
    ev = {"blind": False, "jolt": False}
    base, base_detect = duck.state, duck.detect
    duck.detect = lambda frame, accept=None: None if ev["blind"] else base_detect(frame, accept)

    def state():
        s = dict(base(), gyro=(0.0, 1.5 if ev["jolt"] else 0.05, 0.0))
        if ev["jolt"]:
            s["ok"] = False   # a stale tick: step() stands the robot with stand(), which holds the head up
        return s
    duck.state = state
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    while ctl.phase != "measure" and duck.t < 20:
        duck.advance()
        ctl.step()
    assert ctl.phase == "measure", ctl.phase
    ev["blind"], ev["jolt"] = True, True
    duck.advance()
    ctl.step()
    assert duck.cmd["head"]["head_pitch"] <= apc.DEFAULT_HEAD["head_pitch"] + 1e-6, duck.cmd   # held up while rocking
    ev["jolt"] = False
    t0 = duck.t
    while ctl.phase == "measure" and duck.t < t0 + 1.0:
        duck.advance()
        ctl.step()
    assert ctl.phase == "measure", ctl.phase
    assert duck.cmd["head"]["head_pitch"] == ctl.head["head_pitch"] > apc.DEFAULT_HEAD["head_pitch"], (duck.cmd, ctl.head)


# --- position rule (Approach.project) -----------------------------------------------------------------------------
LOOK_NEAR = dict(STAND, neck_pitch=-0.47, head_pitch=0.83, head_yaw=0.06)   # the 2026-11-28 standing aim look


def ball_box(x, y, q, r=0.006, inflate=0.0):
    """Detection dict of a ball of radius r resting at (x, y): its projected silhouette's box, widened by inflate px."""
    pos, R = KIN.camera_pose(q)
    c = np.array([x, y, r])
    uv = []
    for th in np.linspace(0, math.pi, 13):
        for ph in np.linspace(0, 2 * math.pi, 25):
            p = c + r * np.array([math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th)])
            uv.append(KIN.K.project(R.T @ (p - pos)))
    uv = np.array(uv)
    (u0, v0), (u1, v1) = uv.min(0) - inflate / 2, uv.max(0) + inflate / 2
    return dict(bbox=(u0, v0, u1 - u0, v1 - v0), cx=(u0 + u1) / 2, base_cx=(u0 + u1) / 2)


def project_with(rule, det, q, r=0.006):
    ctl = apc.Approach(KIN, None, None, None, None, None, log=lambda s: None, obj_radius=r, position_rule=rule)
    return ctl.project(det, dict(q=q, gb=duck_kin.UPRIGHT), W, H)


def test_the_default_position_rule_is_the_bottom_edge_pushed_out():
    assert apc.POSITION_RULE == apc.POS_EDGE
    det = ball_box(0.09, 0.05, LOOK_NEAR)
    x0, y0, bw, bh = det["bbox"]
    gx, gy = KIN.pixel_to_ground(det["base_cx"], y0 + bh, LOOK_NEAR, duck_kin.UPRIGHT, W, H)
    r = math.hypot(gx, gy)
    p = project_with(None, det, LOOK_NEAR)
    assert abs(p[0] - gx * (r + 0.006) / r) < 1e-9 and abs(p[1] - gy * (r + 0.006) / r) < 1e-9 and not p[2]


def test_the_centre_rule_finds_a_ball_at_the_feet_and_ignores_a_wide_box():
    # near the feet the camera (x about 0.115) stands ahead of the ball: the edge rule's push goes the wrong way and
    # a box 4-7 px too wide (the detector's, analysis-1128/camcheck_size.json) moves its bottom edge
    for x, y in ((0.10, 0.06), (0.09, 0.05), (0.095, -0.054), (0.12, 0.0)):
        for inflate in (0.0, 6.0):
            det = ball_box(x, y, LOOK_NEAR, inflate=inflate)
            c = project_with(apc.POS_CENTRE, det, LOOK_NEAR)
            assert math.hypot(c[0] - x, c[1] - y) < 0.001, (x, y, inflate, c)
    det = ball_box(0.09, 0.05, LOOK_NEAR, inflate=6.0)
    e = project_with(apc.POS_EDGE, det, LOOK_NEAR)
    assert math.hypot(e[0] - 0.09, e[1] - 0.05) > 0.003, e   # the error the centre rule removes


def test_a_box_cut_by_the_picture_bottom_keeps_the_edge_rule():
    det = dict(bbox=(300.0, H - 30.0, 30.0, 30.0), cx=315.0, base_cx=315.0)
    assert project_with(apc.POS_CENTRE, det, LOOK_NEAR) == project_with(apc.POS_EDGE, det, LOOK_NEAR)
    assert project_with(apc.POS_CENTRE, det, LOOK_NEAR)[2]


# --- F16: the search's looks cover the floor ahead of the toes; a ball beside the feet is kept ---------------------------
# Joints as they read standing on the robot 2026-11-28 (e2ec-diag/a1.jsonl, a2.jsonl: medians per commanded look, rows
# 1.2 s or more into the look): neck command -0.75 reads -0.45 to -0.60 (median -0.52, seepick.AIM_NECK_READ) with the head
# reading its command +0.0 to +0.12 (0.37->0.46, 0.49->0.50, 0.88->0.89, 0.96->0.96, 1.02->1.06) up to 1.42 (command 1.45);
# with no neck command (the far looks) the neck reads 0.16 at head 0.5 and -0.04 at head 0.9 (0.16 kept: it shows further
# out, the side a gap would open). FakeDuck's own neck model is the 2026-11-12 robot (-0.75 read 0.04).
TOE_LINE_X = 0.03       # m: the toes in the 2026-11-28 stance (CURRENT-STATE camera_floor_view_standing, FINDINGS item 3)
BALL_D = 0.012          # m: the narrowest ball (task brief; BALL_W_M in seepick starts at 0.010)


def read_1128(head):
    """(neck_pitch, head_pitch) as the robot read them on 2026-11-28 for a commanded head dict (see above)."""
    hp = float(head.get("head_pitch", STAND["head_pitch"]))
    if head.get("neck_pitch") is not None and float(head["neck_pitch"]) <= -0.5:
        return -0.52, min(hp + 0.06, 1.42)
    return 0.16, hp


def ball_det(q, ball, width=0.015, radius=0.02):
    """Detection of a ball at foot-frame (x, y) as the picture shows it with joints q: a square box as wide on the floor
    as the ball (15 mm, seepick.BALL_W_M), its bottom edge on the ball's base. None when the base is not in the picture."""
    x, y = ball
    r = math.hypot(x, y)
    bx, by = x * (r - radius) / r, y * (r - radius) / r   # the base edge, obj_radius nearer than the centre
    uv = KIN.ground_to_pixel(bx, by, q, duck_kin.UPRIGHT)
    if uv is None or not (0 <= uv[0] < W and 0 <= uv[1] < H):
        return None
    wpx = 4.0   # widen along the box's bottom row until its two corners lie `width` apart on the floor
    while wpx < 200:
        a = KIN.pixel_to_ground(uv[0] - wpx / 2, uv[1], q, duck_kin.UPRIGHT, W, H)
        b = KIN.pixel_to_ground(uv[0] + wpx / 2, uv[1], q, duck_kin.UPRIGHT, W, H)
        if a is not None and b is not None and math.dist(a, b) >= width:
            break
        wpx += 1.0
    return dict(cx=uv[0], cy=uv[1] - wpx / 2, base_cx=uv[0], bbox=(uv[0] - wpx / 2, uv[1] - wpx, wpx, wpx),
                area=int(wpx * wpx))


class FakeDuck1128(FakeDuck):
    """FakeDuck with the head joints read as on 2026-11-28 (read_1128) and ball-sized boxes (ball_det)."""
    honour_accept = False

    def __init__(self, obj):
        super().__init__(obj)
        # ball_det renders from this tick's joints. Timestamp the frame at those joints;
        # SlowLearned adds actual inference latency and returns the original capture context.
        self.frame_age = 0.0

    def advance(self, dt=0.05):
        super().advance(dt)
        if self.cmd.get("mode") == "walk":
            self.q["neck_pitch"], self.q["head_pitch"] = read_1128(self.cmd.get("head") or {})

    def detect(self, frame, accept=None):
        x, y = self.obj_robot()
        if math.hypot(x, y) < 0.05:
            return None
        det = ball_det(self.q, (x, y))
        if det is not None and self.honour_accept and accept is not None and not accept(*det["bbox"]):
            return None
        return det


def look_stretch(head):
    """Foot-frame x range of the floor the picture's centre column shows in this look (STAND legs, joints read_1128)."""
    nk, hp = read_1128(head)
    q = dict(STAND, neck_pitch=nk, head_pitch=hp, head_yaw=head.get("head_yaw", 0.0))
    xs = [p[0] for v in range(H - 1, -1, -1)
          for p in [KIN.pixel_to_ground(W / 2.0, v, q, duck_kin.UPRIGHT, W, H)] if p is not None and p[0] < 3.0]
    return min(xs), max(xs)


def worst_gap(stretches, lo, hi):
    """Widest floor strip within [lo, hi] that no stretch covers (0 when covered), and where it is."""
    at, gap, worst = lo, 0.0, (0.0, None)
    for a, b in sorted(stretches):
        if a > at and a - at > worst[0]:
            worst = (min(a, hi) - at, at)
        at = max(at, b)
        if at >= hi:
            break
    if at < hi and hi - at > worst[0]:
        worst = (hi - at, at)
    return worst


def test_swept_floor_extends_from_the_toes_to_25_cm():
    duck, ctl, _ = drive_search((-1.0, 0.0))
    assert ctl.result["why"] == apc.NOT_IN_VIEW
    # Sample the path actually commanded; project each image from the measured standing joint response.
    heads = [c["head"] for _, c in duck.sent if "head" in c]
    stretches = [look_stretch(h) for h in heads[::4]]
    gap, at = worst_gap(stretches, TOE_LINE_X, 0.25)
    assert gap <= BALL_D, (gap, at)


def drive_1128(ball, honour_accept=False, max_s=90.0):
    duck = FakeDuck1128(ball)
    duck.head_pitch_max = 1.42   # the head reads up to 1.42 for the 1.45 command (2026-11-28)
    duck.honour_accept = honour_accept
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                       now=lambda: duck.t, log=lambda s: None)
    while ctl.phase not in ("done", "failed") and duck.t < max_s:
        duck.advance()
        ctl.step()
    return duck, ctl


def test_a_ball_near_the_feet_is_found_by_the_search_and_measured_where_it_was_seen():
    for ball in ((0.10, 0.04), (0.13, -0.05)):
        duck, ctl = drive_1128(ball)
        assert ctl.result["ok"] and ctl.result["why"] == "arrived", (ball, ctl.result)
        assert math.hypot(ctl.result["x"] - ball[0], ctl.result["y"] - ball[1]) < 0.02, (ball, ctl.result)
        assert not walk_cmds(duck), (ball, walk_cmds(duck)[:2])   # measured standing: no walk, no turn this near


def test_under_body_drops_the_body_and_feet_and_keeps_beside():
    assert apc.under_body((0.02, 0.0)) and apc.under_body((0.0, 0.05)) and apc.under_body((0.029, -0.069))
    assert apc.under_body((-0.06, 0.12))                  # behind what the standing camera shows
    assert not apc.under_body((0.02, 0.12)) and not apc.under_body((0.01, -0.09))   # beside the feet
    assert not apc.under_body((0.03, 0.0)) and not apc.under_body((0.10, 0.04))


def test_the_own_feet_and_the_floor_under_the_body_are_still_never_taken():
    # own-foot zone (x under OWN_FOOT_X, |y| in OWN_FOOT_Y): below_horizon's rule drops it before look() sees it
    for ball in ((0.06, 0.04), (0.07, -0.045)):
        _, seen = drive_1128(ball)   # a detector that ignores the box rule: the ball is in a look
        assert seen.result["ok"], (ball, seen.result)
        duck, ctl = drive_1128(ball, honour_accept=True)
        assert ctl.result["why"] == apc.NOT_IN_VIEW and ctl.est is None, (ball, ctl.result)
    # under the body (behind the toe line, inside the feet's width), with a detector that ignores the box rule: a box
    # the size of a foot (robot 2026-11-28 21:25: 170 x 151 px, 67 mm wide on the floor) is never taken ...
    def run(grow):
        duck = FakeDuck1128((0.025, 0.055))
        boxes = []
        det0 = duck.detect

        def detect(frame, accept=None):
            d = det0(frame, accept)
            if d is not None and grow:
                x, y, bw, bh = d["bbox"]
                d = dict(d, bbox=(max(3, x - 60), max(3, y - 50), bw + 120, bh + 100))
            boxes.append(d)
            return d
        duck.detect = detect
        duck.head_pitch_max = 1.42
        ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                           now=lambda: duck.t, log=lambda s: None)
        while ctl.phase not in ("done", "failed") and duck.t < 40:
            duck.advance()
            ctl.step()
        assert any(b is not None for b in boxes)   # the detector boxed it in the lowest look
        return ctl
    ctl = run(grow=True)
    assert ctl.result["why"] == apc.NOT_IN_VIEW and ctl.est is None, ctl.result
    assert not any("meas" in r for r in ctl.trace) and any("under_not_ball" in r for r in ctl.trace)
    # ... and a ball-shaped box there is the ball (robot 2026-11-28 21:17: the ball between the toes was thrown away
    # while the duck searched for it; Shawn: "它刚才好好地看着球 就在脚下 你自己在那瞎找")
    ctl = run(grow=False)
    assert ctl.result["ok"] and ctl.result["x"] < apc.UNDER_BODY_X, ctl.result


def test_a_confirmed_ball_beside_the_feet_is_kept_not_dropped():
    # straight ahead the picture is about 25 cm wide at the toes, so a ball at y 0.12 beside them is seen with the head
    # turned (seepick's aim turns the head up to AIM_YAW_MAX 0.6): look() keeps it with its bearing
    q = dict(STAND, neck_pitch=-0.52, head_pitch=1.42, head_yaw=0.6)
    st = dict(t=1.0, mode="walk", torque=True, gb=duck_kin.UPRIGHT, q=q, yaw=0.0, ok=True)
    ball = (0.02, 0.12)
    det = ball_det(q, ball)
    assert det is not None
    frame = (np.zeros((H, W, 3), np.uint8), 0.95, 1)
    ctl = apc.Approach(KIN, lambda: frame, lambda: st, lambda t: st, lambda c: None, lambda f, accept=None: det,
                       now=lambda: 1.0, log=lambda s: None)
    m = ctl.look(st)
    assert m is not None and math.hypot(m["x"] - ball[0], m["y"] - ball[1]) < 0.01, m
    assert ctl.est is not None and math.degrees(math.atan2(*ctl.est[::-1])) > 75
    # the box rule keeps it too (beside the feet is outside the own-foot zone)
    acc = apc.below_horizon(KIN, st, W, H)
    assert acc(*det["bbox"])
    # in the search, straight ahead: a ball beside the toes in the lowest look is measured and handed on with its bearing
    # x under 0.03: the committed rule (p[0] < 0.03) dropped every sighting of it
    duck, ctl = drive_1128((0.02, 0.10))
    assert ctl.result["ok"] and ctl.result["why"] == "arrived" and ctl.result["bearing_deg"] > 60, ctl.result
    assert ctl.result["x"] < 0.03 and abs(ctl.result["y"]) >= apc.OWN_FOOT_Y[1], ctl.result
    # the same place with a box that is not ball-shaped (a tall sliver, as the feet's outer edges give): dropped
    x0, y0, bw, bh = det["bbox"]
    sliver = dict(det, bbox=(x0, y0 - bh, bw, 2 * bh))
    ctl2 = apc.Approach(KIN, lambda: frame, lambda: st, lambda t: st, lambda c: None, lambda f, accept=None: sliver,
                        now=lambda: 1.0, log=lambda s: None)
    assert ctl2.look(st) is None and ctl2.est is None


E2EC = os.path.join(HERE, "..", "..", "..", "extensions", "battery-walk-20261122", "near-ball-20261128", "robot-20261128",
                    "e2ec-diag")


def e2ec_boxes():
    """Every recorded box of the e2ec runs (2026-11-28 16:06-16:09) that passes below_horizon, with look()'s position
    (its floor point pushed out by obj_radius 0.02, project()'s POS_EDGE rule) and its floor width."""
    out = []
    for fn in ("a1.jsonl", "a2.jsonl"):
        for line in open(os.path.join(E2EC, fn)):
            r = json.loads(line)
            for kind in ("colour", "learned"):
                for b in r.get(kind) or []:
                    if b.get("floor") is None or not b.get("below_h") or b.get("s", 1.0) < apc.YOLOE_CONF:
                        continue
                    gx, gy = b["floor"]
                    rr = math.hypot(gx, gy) or 1e-9
                    out.append(dict(kind=kind, box=b["box"], wmm=b.get("wmm"), t=r["t"],
                                    p=(gx * (rr + 0.02) / rr, gy * (rr + 0.02) / rr)))
    return out


def test_the_recorded_foot_edges_beside_the_feet_are_still_dropped():
    """The e2ec lowest looks boxed the outer edges of both feet at x -0.04 to 0.00, |y| 0.09 to 0.11: beside the feet
    by position, so only the ball-shape test keeps the robot from taking its own feet for the ball."""
    boxes = e2ec_boxes()
    beside = [b for b in boxes if apc.beside_feet(b["p"])]
    assert len(beside) >= 15, len(beside)
    for b in beside:
        wm = None if b["wmm"] is None else b["wmm"] / 1000.0
        if b["kind"] == "learned":   # the diag keeps no floor width for learned boxes: the widest it could be
            wm = 0.020
        assert not apc.ball_box(b["box"], wm, 640, 360), b
    # the old rule dropped them all (x < 0.03); every box the new rule drops the old one dropped too
    assert all(b["p"][0] < 0.03 for b in beside)
    assert all(b["p"][0] < 0.03 for b in boxes if apc.under_body(b["p"]))


# --- Online search with capture-time detector results, including the ball at either toe -----------------------
def drive_search(ball, period_s=0.74, max_s=120.0, *, fusion=False):
    """The robot's set-up: the learned detector alone at the A7Z's YOLOE pass time (late boxes), the head joints read as
    on 2026-11-28, and the detector honouring the accept rule (horizon, own feet) as learned_target.detect does. Runs
    until the search hands over or the controller ends; returns the duck, controller and logs."""
    duck = FakeDuck1128(ball)
    duck.head_pitch_max = 1.42
    duck.honour_accept = True
    det = SlowLearned(duck, period_s)
    logs = []
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, det,
                       now=lambda: duck.t, log=logs.append, fusion=fusion)
    assert ctl.yw
    while duck.t < max_s and ctl.phase not in ("done", "failed") and (ctl.phase in ("start", "search")):
        duck.advance()
        ctl.step()
    return duck, ctl, logs


def test_empty_floor_is_swept_continuously_before_reporting_absence():
    duck, ctl, logs = drive_search((-1.0, 0.0))
    assert ctl.result["why"] == apc.NOT_IN_VIEW, (ctl.result, logs[-4:])
    assert not walk_cmds(duck)
    heads = [c["head"] for _, c in duck.sent if "head" in c]
    yaw = [h.get("head_yaw", 0.0) for h in heads]
    pitch = [h["head_pitch"] for h in heads]
    assert min(yaw) < -0.35 and max(yaw) > 0.35
    assert max(pitch) > 1.3 and pitch[0] < 0.5
    assert len({round(v, 2) for v in yaw}) > 16
    assert max(abs(a - b) for a, b in zip(yaw, yaw[1:])) < 0.20
    assert max(abs(a - b) for a, b in zip(pitch, pitch[1:])) < 0.20


def test_a_ball_in_each_forward_stretch_interrupts_the_sweep():
    for ball in ((1.3, 0.0), (1.1, 0.35), (0.35, 0.0), (0.20, -0.06), (0.13, -0.05), (0.10, 0.04)):
        duck, ctl, logs = drive_search(ball)
        assert ctl.phase not in ("start", "search", "failed"), (ball, ctl.phase, ctl.result, logs[-4:])
        assert ctl.est is not None and math.dist(ctl.est, ball) < 0.06 * max(1.0, ball[0] / 0.3), (ball, ctl.est)
        first_hit = next(r["t"] for r in ctl.trace if "meas" in r)
        assert duck.t - first_hit <= 0.051, (ball, duck.t, first_hit)
        if ball[0] > 1.0:
            assert duck.t < 4.0, (ball, duck.t)


def test_no_camera_frames_cannot_authorize_a_body_turn():
    duck = FakeDuck((-1.0, 0.0))
    ctl = apc.Approach(KIN, lambda: None, duck.state, lambda t: duck.state(), duck.send, SlowLearned(duck, 0.74),
                       now=lambda: duck.t, log=lambda s: None)
    for _ in range(1800):
        duck.advance()
        ctl.step()
    assert not walk_cmds(duck)
    assert (ctl.result or {}).get("why") != apc.NOT_IN_VIEW  # this result would authorize a body turn in seepick


def test_async_sighting_reports_the_image_that_contained_the_ball():
    for fusion in (False, True):
        duck, ctl, _ = drive_search((0.80, -0.10), fusion=fusion)
        sight = next(r for r in reversed(ctl.trace) if "meas" in r)
        box = sight["meas"]
        source = ctl.detect.done_ctx
        assert box["frame"] == source["frame_idx"] < ctl.last_idx
        assert box["t_cap"] == source["t_cap"] == ctl.real_seen_t
        assert abs(box["lag"] - (sight["t"] - source["t_cap"])) < 0.001
        assert box["lag"] >= ctl.detect.period - 0.05


def test_learned_sweep_with_fusion_tracks_and_starts_on_a_fresh_sighting():
    duck, ctl, _ = drive_search((0.80, -0.10), fusion=True)
    assert ctl.bf is not None
    acquired = duck.t
    while duck.t < acquired + 3.0 and not any(c.get("vx") for c in walk_cmds(duck)):
        duck.advance()
        ctl.step()
    first = next(((t, c) for t, c in duck.sent if c.get("vx")), None)
    assert first is not None, (ctl.phase, ctl.result)
    t, cmd = first
    assert t - acquired <= 2.0
    assert cmd["head"]["head_yaw"] == 0
    assert 0 <= t - ctl.seen_cap_t < 2 * ctl.detect.period
    nk, hp = read_1128(cmd["head"])
    uv = KIN.ground_to_pixel(0.78, -0.10, dict(STAND, neck_pitch=nk, head_pitch=hp), duck_kin.UPRIGHT)
    assert uv is not None and 0 < uv[0] < W and 0 < uv[1] < H, (cmd, uv)


def test_previous_ball_estimate_without_any_new_sighting_cannot_restart_walk():
    duck = FakeDuck((0.6, 0.0))
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send,
                       SlowLearned(duck, 0.74), now=lambda: duck.t, log=lambda s: None)
    duck.t = 10
    ctl.est, ctl.seen_cap_t, ctl.real_seen_t, ctl.seen_t = (0.6, 0.0), 2.0, 3.0, 3.0
    ctl.est_t, ctl.est_yaw = 3.0, 0.0
    ctl.enter("ready", "lost between search and first step")
    duck.obj = (-1.0, 0.0)
    for _ in range(120):
        duck.advance()
        ctl.step()
    assert not walk_cmds(duck)


def test_lateral_target_is_held_on_acquisition_and_reobserved_after_turning_before_forward_walk():
    for b in ((0.62, 0.54), (0.62, -0.54)):
        duck, ctl, logs = drive_search(b, fusion=True)
        assert abs(math.degrees(math.atan2(b[1], b[0]))) > 40
        assert ctl.phase == "ready"
        assert duck.q["head_yaw"] * b[1] > 0 and duck.detect(None) is not None
        while duck.t < 30 and not any(cmd.get("vx") for cmd in walk_cmds(duck)):
            prev_frame = duck.frame_i
            duck.advance()
            ctl.step()
            if duck.frame_i != prev_frame:
                assert duck.detect(None) is not None, (b, ctl.phase, duck.t)
        moves = walk_cmds(duck)
        assert moves and moves[0]["vx"] == 0 and moves[0]["vtheta"] * b[1] > 0, logs
        assert moves[-1]["vx"] > 0 and moves[-1]["head"]["head_yaw"] == 0, logs
        assert ctl.seen_cap_t >= ctl.stop_t and duck.detect(None) is not None
        assert abs(math.atan2(*duck.obj_robot()[::-1])) < apc.FACE_START


def test_camera_passes_with_immobile_head_cannot_authorize_turn():
    duck = FakeDuck1128((-1.0, 0.0))
    fixed = dict(duck.q)

    def state():
        return dict(duck.state(), q=fixed)

    ctl = apc.Approach(KIN, lambda: duck.frame, state, lambda t: state(), duck.send,
                       SlowLearned(duck, 0.74), now=lambda: duck.t, log=lambda s: None)
    while duck.t < 80 and ctl.phase not in ("done", "failed"):
        duck.advance()
        ctl.step()
    assert not walk_cmds(duck)
    assert ctl.phase == "failed" and ctl.result["why"] != apc.NOT_IN_VIEW


def test_pickup_settles_on_incident_bearing_with_learned_detector():
    duck = FakeDuck((0.244, -0.098))
    duck.t = 10.0
    det = SlowLearned(duck, 0.74)
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, det,
                       stop_near=(0.087, 0.025), fusion=True, now=lambda: duck.t, log=lambda s: None)
    ctl.enter("approach")
    ctl.est = duck.obj
    ctl.walk_budget = 1.0
    ctl.real_seen_t = ctl.seen_t = ctl.seen_cap_t = duck.t
    ctl.walk(0.25, 0.0, duck.state())
    ctl.p_approach(duck.state(), duck.t, None)
    assert ctl.phase == "settle"
    assert duck.cmd["vx"] == duck.cmd["vtheta"] == 0.0

    ctl.enter("measure")
    ctl.meas = []
    for i in range(apc.MEASURE_N):
        duck.advance()
        ctl.p_measure(duck.state(), duck.t, dict(x=0.244, y=-0.098, t_cap=ctl.stop_t - 0.01))
    assert not ctl.meas
    for i in range(apc.MEASURE_N):
        duck.advance(apc.STOP_SETTLE_S + 0.01)
        ctl.p_measure(duck.state(), duck.t, dict(x=0.086, y=0.01, t_cap=duck.t))
    assert ctl.result["ok"] and ctl.result["x"] == 0.086


def test_recorded_approach_box_uses_source_image_after_detector_delay():
    duck = FakeDuck1128((0.8, -0.1))
    det = SlowLearned(duck, 0.74)
    ctl = apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, det,
                       now=lambda: duck.t, log=lambda s: None)
    records = []
    ctl.on_projected_box = lambda phase, fr, bbox, point: records.append(fr)
    while duck.t < 30 and not records:
        duck.advance()
        if duck.frame:
            duck.frame[0][0, 0, 0] = duck.frame_i % 256
        ctl.step()
    frame, captured, source_id = records[0]
    assert source_id < ctl.last_idx
    assert frame[0, 0, 0] == source_id % 256
    assert captured == det.done_ctx["t_cap"]
