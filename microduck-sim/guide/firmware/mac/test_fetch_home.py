"""fetch_home: odometry integration, the control-file and brain-state yield rules, the time limit, and a closed return
on a kinematic fake duck.  python3 -m pytest test_fetch_home.py"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fetch_home as fh  # noqa: E402

DT = 0.02


def feed_walk(o, t0, secs, yaw, cmd):
    t = t0
    for _ in range(int(round(secs / DT))):
        t += DT
        o.update(t, yaw, cmd)
    return t


WALK = {"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0, "for_s": 0.6}
ZERO = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}


def test_odometry_straight_onset_and_coast():
    o = fh.Odometry(v_real=0.15, coast_m=0.03)
    o.update(0.0, 0.0, ZERO)
    t = feed_walk(o, 0.0, 3.0, 0.0, WALK)
    # half speed for the first second, then full: 0.075 + 2 * 0.15
    assert abs(o.x - 0.375) < 0.01 and abs(o.y) < 1e-9
    feed_walk(o, t, 2.0, 0.0, ZERO)
    assert abs(o.x - 0.405) < 0.005   # plus the coast


def test_odometry_follows_imu_heading():
    o = fh.Odometry(v_real=0.15, coast_m=0.0)
    o.update(0.0, math.pi / 2, ZERO)
    feed_walk(o, 0.0, 2.0, math.pi / 2, WALK)
    assert abs(o.x) < 1e-6 and o.y > 0.2


def test_odometry_turn_in_place_and_not_walking_do_not_move():
    o = fh.Odometry(v_real=0.15, spin_fwd=0.0)
    o.update(0.0, 0.0, ZERO)
    t = 0.0
    for i in range(100):
        t += DT
        o.update(t, 0.006 * i, {"mode": "walk", "vx": 0.0, "vtheta": 0.3})
    assert o.dist() == 0.0
    for _ in range(50):
        t += DT
        o.update(t, 0.0, WALK, walking=False)   # stand mode or torque off: the command is not delivered
    assert o.dist() == 0.0
    o.update(t + 30.0, 0.0, {"mode": "stand"})
    assert o.dist() == 0.0


def test_odometry_spin_walks_forward_on_a_circle():
    o = fh.Odometry(v_real=0.1, spin_fwd=0.02)
    o.update(0.0, 0.0, ZERO)
    t, yaw = 0.0, 0.0
    for _ in range(int(math.pi / 0.3 / DT)):     # 180 deg at 0.3 rad/s
        t += DT
        yaw += 0.3 * DT
        o.update(t, fh.wrap(yaw), {"mode": "walk", "vx": 0.0, "vtheta": 0.3})
    r = 0.02 / 0.3
    assert abs(o.x) < 0.01 and abs(o.y - 2 * r) < 0.01   # the circle's diameter, to the left


def test_odometry_gap_is_clamped():
    o = fh.Odometry(v_real=0.15, onset_s=0.0, coast_m=0.0)
    o.update(0.0, 0.0, WALK)
    o.update(0.02, 0.0, WALK)
    o.update(10.0, 0.0, WALK)   # a stalled log does not teleport the pose
    assert o.x <= 0.15 * (0.02 + fh.MAX_DT) + 1e-9


def test_out_and_back_odometry_closes():
    o = fh.Odometry(v_real=0.15, coast_m=0.0)
    o.update(0.0, 0.0, ZERO)
    t = feed_walk(o, 0.0, 4.0, 0.0, WALK)
    t = feed_walk(o, t, 1.0, 0.0, ZERO)
    feed_walk(o, t, 4.0, math.pi, WALK)
    assert o.dist() < 0.01   # one row at the reversal interpolates the heading


def test_foreign_rules():
    ours = dict(WALK, head={"head_pitch": 0.35, "head_yaw": 0.0})
    assert not fh.foreign(dict(ours), ours)
    assert not fh.foreign(fh.for_s_stop(ours), ours)        # walk_wired's own for_s stop
    assert not fh.foreign(dict(ours, quack=3), ours)          # a quack merged in by voice_actor
    assert not fh.foreign(None, ours)
    assert fh.foreign(dict(ZERO), ours)                      # the app's Stop: zero command without our head
    assert fh.foreign({"mode": "stand"}, ours)


def test_caller_freshness_and_target():
    start = {"t": 1000.0, "yaw0": 0.2, "round": None}
    c = {"t": 1010.0, "bearing": 0.5, "pitch": 0.8, "range_m": 1.0}
    assert fh.caller_ok(c, start, 1100.0)
    assert not fh.caller_ok(dict(c, t=990.0), start, 1100.0)            # R21: before this round's mark: last round's caller
    assert not fh.caller_ok(c, start, 1010.0 + fh.CALLER_MAX_AGE_S + 1)  # stale
    assert not fh.caller_ok({"t": 1010.0}, start, 1010.0)
    r7 = dict(start, round="7")
    assert fh.caller_ok(dict(c, round="7"), r7, 1100.0)
    assert fh.caller_ok(dict(c, t=995.0, round=7), r7, 1100.0)          # this round's id, written just before the mark
    assert not fh.caller_ok(dict(c, round="6"), r7, 1100.0)              # another round's caller, even if newer
    o = fh.Odometry()
    b, hp, src = fh.face_target(o, start, c)
    assert src == "caller" and abs(b - 0.5) < 1e-9 and abs(hp - (0.3497 - 0.8)) < 1e-3
    o.x, o.y = -0.3, 0.0       # stopped 0.3 m behind the start: face the caller's spot from there
    b2, _, _ = fh.face_target(o, start, c)
    assert b2 < 0.5
    b3, hp3, src3 = fh.face_target(o, start, None)
    assert src3 == "start heading" and b3 == 0.2 and abs(hp3 - (0.3497 - fh.LOOK_PITCH)) < 1e-3
    _, hp4, _ = fh.face_target(o, start, dict(c, pitch=-0.5))   # never looks down below the default
    assert abs(hp4 - 0.3497) < 1e-3


class FakeDuck:
    """Kinematic duck: in-place turns at the commanded rate, walking at speed_scale x odometry speed; for_s expiry."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0, speed=0.15):
        self.t, self.x, self.y, self.yaw, self.speed = 0.0, x, y, yaw, speed
        self.file, self.sent, self.mode, self.torque, self.ok = None, [], "walk", True, True
        self.cmd_t = 0.0

    def send(self, cmd):
        self.sent.append((self.t, dict(cmd)))
        self.file, self.cmd_t = dict(cmd), self.t

    def tick(self):
        self.t += DT
        c = self.file or {}
        if c.get("for_s") and self.t - self.cmd_t > c["for_s"]:
            self.file = fh.for_s_stop(c)
            c = self.file
        if self.mode == "walk" and c.get("mode") == "walk":
            self.yaw = fh.wrap(self.yaw + float(c.get("vtheta", 0)) * DT)
            v = self.speed * float(c.get("vx", 0)) / 0.25
            if not c.get("vx") and c.get("vtheta"):
                v = self.speed * fh.SPIN_FWD_SHARE   # turning in place walks forward, as the sim and robot do
            self.x += v * DT * math.cos(self.yaw)
            self.y += v * DT * math.sin(self.yaw)

    def state(self):
        return dict(t=self.t, mode=self.mode, torque=self.torque, yaw=self.yaw, ok=self.ok, gyro=[0.0, 0.0, 0.0])


def closed(duck, odom, caller=None, start=None, max_s=120.0, until=None):
    start = start or {"t": 0.0, "yaw0": 0.0}
    ctl = fh.GoHome(odom, start, caller, duck.state, duck.send, read_cmd=lambda: duck.file, now=lambda: duck.t,
                    log=lambda s: None, max_s=max_s)
    while ctl.phase not in ("done", "failed") and duck.t < 400:
        for _ in range(2):
            duck.tick()
            st = duck.state()
            odom.update(duck.t, duck.yaw, duck.file, walking=st["mode"] == "walk" and st["torque"])
        if until is not None:
            until(duck, ctl)
        ctl.step()
    return ctl


def fake_after_fetch(x, y, yaw, speed=0.15, v_real=0.15):
    duck = FakeDuck(x, y, yaw, speed)
    o = fh.Odometry(v_real=v_real, coast_m=0.0)
    o.x, o.y = x, y
    o.update(0.0, yaw, None)
    return duck, o


def test_go_home_closes_and_faces_caller():
    for (x, y, yaw) in ((1.0, 0.0, 0.0), (0.5, 0.87, 1.05), (0.5, -0.87, -1.05), (-0.6, 0.3, 2.5)):
        duck, o = fake_after_fetch(x, y, yaw, speed=0.135)   # the real speed 10 % under the odometry's
        caller = {"t": -5.0, "bearing": 0.52, "pitch": 0.8, "range_m": 1.2}
        ctl = closed(duck, o, caller)
        assert ctl.result["ok"], ctl.result
        assert math.hypot(duck.x, duck.y) < 0.25, (x, y, duck.x, duck.y)
        cx, cy = 1.2 * math.cos(0.52), 1.2 * math.sin(0.52)
        want = math.atan2(cy - duck.y, cx - duck.x)
        assert abs(math.degrees(fh.wrap(want - duck.yaw))) < 15
        last = duck.sent[-1][1]
        assert last["vx"] == 0 and last["vtheta"] == 0 and abs(last["head"]["head_pitch"] - (0.3497 - 0.8)) < 1e-3
        assert all("jaw" not in c for _, c in duck.sent)   # the held ball is never released by a command


def test_spin_holds_the_head_and_walk_is_hold_to_walk():
    duck, o = fake_after_fetch(0.8, 0.0, 0.0)
    closed(duck, o, None)
    moving = [c for _, c in duck.sent if c.get("vx") or c.get("vtheta")]
    assert moving and all(c.get("for_s") == fh.CMD_FOR_S and c["head"] == fh.DEFAULT_HEAD for c in moving)
    spins = [c for c in moving if not c["vx"]]
    assert spins and all(abs(c["vtheta"]) == fh.VTH_SPIN for c in spins)


def test_yields_to_app_stop_without_writing():
    duck, o = fake_after_fetch(1.0, 0.0, 0.0)
    marks = {}

    def app_stop(d, ctl):
        if ctl.phase == "walk" and "n" not in marks:
            d.file = dict(ZERO)          # the phone app's Stop
            marks["n"] = len(d.sent)
    ctl = closed(duck, o, None, until=app_stop)
    assert not ctl.result["ok"] and "another program" in ctl.result["why"]
    assert len(duck.sent) == marks["n"]   # nothing written after the Stop
    assert duck.file == ZERO


def test_yields_to_guard_and_torque_off():
    for attr, val, word in (("mode", "stand", "mode"), ("torque", False, "torque")):
        duck, o = fake_after_fetch(1.0, 0.0, 0.0)
        marks = {}

        def guard(d, ctl):
            if ctl.phase == "walk" and "n" not in marks:
                setattr(d, attr, val)
                marks["n"] = len(d.sent)
        ctl = closed(duck, o, None, until=guard)
        assert not ctl.result["ok"] and word in ctl.result["why"]
        assert len(duck.sent) == marks["n"]


def test_max_s_stops_with_a_zero_command():
    duck, o = fake_after_fetch(3.0, 0.0, 0.0)
    ctl = closed(duck, o, None, max_s=8.0)
    assert not ctl.result["ok"] and "time limit" in ctl.result["why"]
    last = duck.sent[-1][1]
    assert last["vx"] == 0 and last["vtheta"] == 0 and "for_s" not in last


def test_stale_state_while_walking_stops():
    duck, o = fake_after_fetch(1.0, 0.0, 0.0)

    def blind(d, ctl):
        if ctl.phase == "walk":
            d.ok = False
    ctl = closed(duck, o, None, until=blind)
    assert not ctl.result["ok"] and "stale" in ctl.result["why"]
    assert duck.sent[-1][1]["vx"] == 0


def test_already_home_only_turns():
    duck, o = fake_after_fetch(0.05, 0.0, 1.5)
    ctl = closed(duck, o, None)
    assert ctl.result["ok"] and not any(c.get("vx") for _, c in duck.sent)
    assert abs(math.degrees(fh.wrap(0.0 - duck.yaw))) < 15


def test_log_follower_replays_from_the_offset(tmp_path):
    import json
    p = tmp_path / "log.jsonl"
    rows = []
    q = [0.0] * 14
    for i in range(200):
        t = i * DT
        rows.append(dict(t=t, mode="walk", torque=True, gb=[0, 0, -1], q=q, quat=[1.0, 0.0, 0.0, 0.0],
                         cmd=WALK if 50 <= i < 150 else ZERO))
    with open(p, "w") as f:
        for r in rows[:50]:
            f.write(json.dumps(r) + "\n")
    off = os.path.getsize(p)
    with open(p, "a") as f:
        for r in rows[50:]:
            f.write(json.dumps(r) + "\n")
    o = fh.Odometry(v_real=0.15, coast_m=0.0)
    o.t, o.yaw = rows[49]["t"], 0.0
    fol = fh.LogFollower(str(p), off, o)
    st = fol.latest()
    assert fol.rows == 150 and st["t"] == rows[-1]["t"] and st["cmd"] == ZERO
    assert abs(o.dist() - (0.075 + 0.15 * 1.0)) < 0.01   # 2 s of walk: 1 s at half speed, 1 s at full


def test_mark_start_saves_round_and_where_replays(tmp_path):
    import json
    log, sf, cf = tmp_path / "log.jsonl", tmp_path / "start.json", tmp_path / "caller.json"
    row = dict(t=50.0, mode="walk", torque=True, gb=[0, 0, -1], q=[0.0] * 14, quat=[1.0, 0.0, 0.0, 0.0], cmd=ZERO)
    log.write_text(json.dumps(row) + "\n")
    cf.write_text(json.dumps({"t": 1.0, "round": 12, "bearing": 0.3}))
    fh.main(["--mark-start", "--log", str(log), "--start-file", str(sf), "--caller-file", str(cf)])
    st = json.loads(sf.read_text())
    assert st["round"] == "12" and st["row_t"] == 50.0 and st["offset"] == os.path.getsize(log)
    with open(log, "a") as f:
        for i in range(1, 101):
            f.write(json.dumps(dict(row, t=50.0 + i * DT, cmd=WALK)) + "\n")
    import home_vision
    o = home_vision.HomeFusion(legs=False)   # the fake rows hold the joints still: the legs would say 'not moving'
    o.seed(st["row_t"], st["yaw0"])
    odom, fol = fh.open_follower(st, str(log), odom=o)
    # the fusion's command path (ball_fusion.speed_prior, about 0.16 m/s at vx 0.25) gives the motion model's
    # distance with a sigma that grows with it; no camera here
    assert fol.rows == 100 and 0.15 < odom.dist() < 0.40 and odom.sigma() > 0.05


def test_where_defaults_to_the_fusion_with_legs_and_a_still_log_moves_less(tmp_path):
    """The default replay is the fusion with every motion source: rows whose joints never move tell it the body did
    not step, so 2 s of walk command moves the estimate much less than the command alone would."""
    import json
    log = tmp_path / "log.jsonl"
    row = dict(t=50.0, mode="walk", torque=True, gb=[0, 0, -1], q=[0.0] * 14, quat=[1.0, 0.0, 0.0, 0.0], cmd=ZERO)
    log.write_text(json.dumps(row) + "\n")
    st = dict(t=50.0, row_t=50.0, yaw0=0.0, log=str(log), offset=os.path.getsize(log), round=None)
    with open(log, "a") as f:
        for i in range(1, 101):
            f.write(json.dumps(dict(row, t=50.0 + i * DT, cmd=WALK)) + "\n")
    odom, fol = fh.open_follower(st, str(log))
    assert odom.source == "fusion" and odom.dist() < 0.15


# --- R20 face hold at the end (R7 gaze, R21 this round's caller) -------------------------------------------------
def _unit(v):
    import numpy as np
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _people():
    import numpy as np
    rng = np.random.default_rng(20)
    shawn, guest = _unit(rng.standard_normal(512)), _unit(rng.standard_normal(512))
    near = _unit(0.7 * shawn + 0.7 * _unit(rng.standard_normal(512)))   # Shawn's face seen again, cosine about 0.7
    return shawn, guest, near


class FaceWorld:
    """Faces standing in the world, seen by the duck's camera at 4 Hz: each person [(x, y, up rad, size, embedding)];
    yaw_err + right of the gaze (duck yaw + commanded head yaw), pitch_err + above (namecall pitch up = default -
    head_pitch command)."""

    def __init__(self, duck, people):
        self.duck, self.people = duck, people

    def __call__(self, now):
        d = self.duck
        head = (d.file or {}).get("head") or fh.DEFAULT_HEAD
        gaze_yaw = d.yaw + head["head_yaw"]
        gaze_up = fh.apc.DEFAULT_HEAD["head_pitch"] - head["head_pitch"]
        faces = []
        for x, y, up, size, emb in self.people:
            b = math.atan2(y - d.y, x - d.x)
            faces.append(dict(yaw_err=fh.wrap(gaze_yaw - b), pitch_err=up - gaze_up, size=size, score=0.9,
                              embedding=list(emb)))
        faces.sort(key=lambda f: -f["size"])
        return dict(t=math.floor(now / 0.25) * 0.25, faces=faces)


def _face_hold(people, caller_emb, seed=1):
    import random
    duck, o = fake_after_fetch(0.8, 0.3, 0.4)
    caller = {"t": -5.0, "bearing": 0.52, "pitch": 0.8, "range_m": 1.2,
              "embedding": None if caller_emb is None else list(caller_emb)}
    ctl = fh.GoHome(o, {"t": 0.0, "yaw0": 0.0}, caller, duck.state, duck.send, read_cmd=lambda: duck.file,
                    now=lambda: duck.t, log=lambda s: None, max_s=120.0, faces=FaceWorld(duck, people),
                    rng=random.Random(seed))
    phases = []
    while ctl.phase not in ("done", "failed") and duck.t < 400:
        for _ in range(2):
            duck.tick()
            o.update(duck.t, duck.yaw, duck.file)
        ctl.step()
        if not phases or phases[-1][0] != ctl.phase:
            phases.append((ctl.phase, duck.t, dict((duck.file or {}).get("head") or {})))
    return duck, ctl, phases


def test_r20_face_hold_centres_on_this_rounds_caller_not_the_larger_guest_then_drifts_home():
    """Home, facing the stored bearing: Shawn (this round's caller, small) and a larger guest 0.35 rad to his right
    are both in view. The head turns to Shawn's face (not the guest's), holds the gaze 5-10 s (R7), then goes home."""
    shawn, guest, near = _people()
    cx, cy = 1.2 * math.cos(0.52), 1.2 * math.sin(0.52)
    gx, gy = 1.2 * math.cos(0.17), 1.2 * math.sin(0.17)
    duck, ctl, phases = _face_hold([(cx, cy, 0.9, 0.05, near), (gx, gy, 0.9, 0.10, guest)], shawn)
    names = [p[0] for p in phases]
    assert ctl.result["ok"] and "seek" in names and "gaze" in names, (ctl.result, names)
    fc = ctl.result["face_check"]
    assert fc["status"] == "caller" and 5.0 <= fc["gaze_s"] <= 10.0 and fc["score"] >= 0.40
    t_gaze = [p[1] for p in phases if p[0] == "gaze"][0]
    t_done = [p[1] for p in phases if p[0] == "done"][0]
    assert abs((t_done - t_gaze) - fc["gaze_s"]) < 0.1
    # during the gaze the head was centred on Shawn: the last head before home leaves his face near the frame centre
    gaze_heads = [c["head"] for t, c in duck.sent if t_gaze <= t < t_done]
    h = gaze_heads[-1]
    b_shawn = math.atan2(cy - duck.y, cx - duck.x)
    b_guest = math.atan2(gy - duck.y, gx - duck.x)
    assert abs(fh.wrap(duck.yaw + h["head_yaw"] - b_shawn)) < math.radians(5)
    assert abs(fh.wrap(duck.yaw + h["head_yaw"] - b_guest)) > math.radians(15)
    assert abs(h["head_yaw"]) <= fh.HEAD_YAW_CAP
    assert duck.sent[-1][1]["head"] == fh.DEFAULT_HEAD and duck.sent[-1][1]["vx"] == 0   # drifted home, standing
    assert all("jaw" not in c for _, c in duck.sent)


def test_r20_face_hold_unsure_or_none_keeps_facing_the_bearing():
    """Two faces that both fit the caller -> 'unsure'; only the guest in view -> 'none'; a caller without an
    embedding -> 'skipped'. Each ends facing the bearing with the look-up head, head yaw 0, no gaze phase."""
    shawn, guest, near = _people()
    cx, cy = 1.2 * math.cos(0.52), 1.2 * math.sin(0.52)
    gx, gy = 1.2 * math.cos(0.17), 1.2 * math.sin(0.17)
    for people, emb, want in (([(cx, cy, 0.9, 0.05, near), (gx, gy, 0.9, 0.10, near)], shawn, "unsure"),
                              ([(gx, gy, 0.9, 0.10, guest)], shawn, "none"),
                              ([(cx, cy, 0.9, 0.05, near)], None, "skipped")):
        duck, ctl, phases = _face_hold(people, emb)
        assert ctl.result["ok"] and ctl.result["face_check"]["status"] == want, (want, ctl.result)
        assert "gaze" not in [p[0] for p in phases]
        last = duck.sent[-1][1]["head"]
        assert last["head_yaw"] == 0.0 and abs(last["head_pitch"] - (0.3497 - 0.8)) < 1e-3


def test_r21_mark_start_takes_the_round_from_a_round_without_a_face_lock_yet(tmp_path):
    """At the mark the round record still says caller false (the look has not locked a face): read_round keeps its
    round id; the later caller record of the same round is used, another round's is not."""
    import json
    log, sf, cf = tmp_path / "log.jsonl", tmp_path / "start.json", tmp_path / "caller.json"
    row = dict(t=50.0, mode="walk", torque=True, gb=[0, 0, -1], q=[0.0] * 14, quat=[1.0, 0.0, 0.0, 0.0], cmd=ZERO)
    log.write_text(json.dumps(row) + "\n")
    cf.write_text(json.dumps({"round": "r77-1", "round_t": 100.0, "t": 100.0, "caller": False}))
    fh.main(["--mark-start", "--log", str(log), "--start-file", str(sf), "--caller-file", str(cf)])
    st = json.loads(sf.read_text())
    assert st["round"] == "r77-1"
    c = {"t": st["t"] + 2.0, "bearing": 0.3, "round": "r77-1", "caller": True}
    assert fh.caller_ok(c, st, st["t"] + 10)
    assert not fh.caller_ok(dict(c, round="r78-1"), st, st["t"] + 10)
