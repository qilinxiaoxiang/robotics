"""R20 return leg with the camera: floor top views, registration, floor VO, start-view homing, the fusion of command,
IMU and camera (home_vision.HomeFusion on ball_fusion), the caller-in-view walk, and closed returns on a fake duck
whose real speed differs from the command's (slip), seen through the duck's real camera model over a synthetic floor.

  pet/.venv/bin/python -m pytest -q test_fetch_home_cam.py      (needs cv2; skipped without it)
"""
import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "fetch-home-camera-20261128"))
cv2 = pytest.importorskip("cv2")
import numpy as np  # noqa: E402

import fetch_home as fh  # noqa: E402
import home_vision as hv  # noqa: E402
import floor_sim  # noqa: E402
from duck_kin import DuckKin  # noqa: E402

STAND = json.load(open(os.path.join(HERE, "fetch-home-camera-20261128", "stand_state.json")))
DT = 0.02


@pytest.fixture(scope="module")
def world():
    kin = DuckKin()
    tex = floor_sim.floor_texture(0, real_frames=floor_sim.real_floor_frames())
    return kin, hv.TopView(kin), floor_sim.FloorCamera(kin, tex, blur=0.8, noise=2.0)


def q_head(head):
    q = dict(STAND["q"])
    if head:
        q["head_pitch"] = float(head.get("head_pitch", q["head_pitch"]))
        q["head_yaw"] = float(head.get("head_yaw", 0.0))
    return q


def view_at(world, x, y, yaw, head, t=0.0):
    kin, tv, cam = world
    q = q_head(head)
    img = cam.render(x, y, yaw, q, STAND["gb"])
    return hv.FloorView(tv, img, dict(t=t, yaw=yaw, q=q, gb=STAND["gb"]), t=t)


# --- geometry ------------------------------------------------------------------------------------------------------
def test_vectorised_projection_matches_duck_kin(world):
    kin, tv, _ = world
    q = q_head({"head_pitch": 0.6})
    pos, R = kin.camera_pose(q, STAND["gb"])
    pts = np.array([[0.3, 0.05, 0.0], [0.5, -0.2, 0.0], [0.8, 0.3, 0.0]])
    u, v, ok = hv.project_many(tv.K, (pts - pos) @ R)
    for i, p in enumerate(pts):
        uv = kin.ground_to_pixel(p[0], p[1], q, STAND["gb"], 640, 360)
        assert ok[i] and abs(u[i] - uv[0]) < 1e-6 and abs(v[i] - uv[1]) < 1e-6
    d, ok = hv.rays_many(tv.K, np.array([100.0, 320.0, 500.0]), np.array([300.0, 250.0, 200.0]))
    for i, (uu, vv) in enumerate([(100, 300), (320, 250), (500, 200)]):
        assert np.allclose(d[i], tv.K.ray(uu, vv), atol=1e-9)


def test_register_recovers_known_moves_in_metres(world):
    a = view_at(world, 0, 0, 0, {"head_pitch": 0.35})
    for (x, y, yaw) in [(0.03, 0.0, 0.0), (0.03, 0.01, 0.05), (0.06, -0.02, -0.1), (0.10, 0.0, 0.2)]:
        b = view_at(world, x, y, yaw, {"head_pitch": 0.35})
        r = hv.register(a, b, prior_dyaw=yaw)
        assert r is not None and abs(r["dx"] - x) < 0.004 and abs(r["dy"] - y) < 0.004 and abs(r["dyaw"] - yaw) < 0.01


def test_register_refuses_a_rotation_the_imu_contradicts(world):
    a = view_at(world, 0, 0, 0, {"head_pitch": 0.35})
    b = view_at(world, 0.03, 0, 0.2, {"head_pitch": 0.35})
    assert hv.register(a, b, prior_dyaw=-0.4) is None


def test_start_views_fix_facing_home_and_facing_the_start_heading(world):
    sv = hv.StartViews()
    assert sv.add(view_at(world, 0, 0, 0, {"head_pitch": 0.6}))
    assert sv.add(view_at(world, 0, 0, 0, {"head_pitch": 0.9}))
    assert not sv.add(view_at(world, 0, 0, 0, {"head_pitch": 0.65}))   # same look: not kept twice
    for p in (0.8, 1.0, 1.3):      # walking back, facing home: the stored floor is ahead
        f = sv.fix(view_at(world, p, 0.05, math.pi + 0.1, {"head_pitch": 0.35}))
        assert f is not None and abs(f["x"] - p) < 0.01 and abs(f["y"] - 0.05) < 0.01
    for p in (0.05, 0.15, 0.25):   # near the start, turned to the start heading
        f = sv.fix(view_at(world, p, -0.04, 0.05, {"head_pitch": 0.35}))
        assert f is not None and abs(f["x"] - p) < 0.01 and abs(f["y"] + 0.04) < 0.01
    assert sv.fix(view_at(world, 2.2, 1.5, 2.0, {"head_pitch": 0.35})) is None   # other floor: no fix


def test_start_views_survive_save_and_load(world, tmp_path):
    kin, tv, _ = world
    sv = hv.StartViews([view_at(world, 0, 0, 0, {"head_pitch": 0.6})])
    p = str(tmp_path / "views.npz")
    sv.save(p)
    sv2 = hv.StartViews.load(p, tv)
    f = sv2.fix(view_at(world, 0.1, 0.02, 0.0, {"head_pitch": 0.35}))
    assert len(sv2.views) == 1 and f is not None and abs(f["x"] - 0.1) < 0.01


def test_floor_odometry_follows_a_walk_and_reports_holes(world):
    fo = hv.FloorOdometry()
    x = 0.0
    for k in range(30):              # 0.02 m per frame, as 0.1 m/s at 5 frames/s
        fo.add(view_at(world, x, 0.01 * math.sin(k / 5), 0.0, {"head_pitch": 0.35}, t=k * 0.2))
        x += 0.02
    assert abs(fo.x - 0.58) < 0.02 and fo.n_hole == 0
    blank = hv.FloorView.__new__(hv.FloorView)
    blank.t, blank.yaw, blank.n, blank.des, blank.xy = 7.0, 0.0, 0, None, np.zeros((0, 2))
    fo.add(blank)
    assert fo.n_hole == 1


def test_person_floor_range_from_the_foot_point(world):
    kin, tv, _ = world
    q = q_head(None)
    for (x, y) in [(0.6, 0.0), (1.2, 0.3), (2.0, -0.4)]:
        u, v = kin.ground_to_pixel(x, y, q, STAND["gb"], 640, 360)
        g = hv.person_floor(kin, {"box": [u - 20, v - 150, u + 20, v]}, dict(q=q, gb=STAND["gb"]))
        assert g is not None and abs(g["range_m"] - math.hypot(x, y)) < 0.01 and not g["feet_cut"]
    g = hv.person_floor(kin, {"box": [300, 100, 340, 360]}, dict(q=q, gb=STAND["gb"]))
    assert g is None or g["feet_cut"]


# --- the fusion ----------------------------------------------------------------------------------------------------
def test_fusion_command_alone_grows_sigma_and_a_fix_pulls_it_back():
    f = hv.HomeFusion(legs=False)
    f.seed(0.0, 0.0)
    walk = {"mode": "walk", "vx": 0.25, "vtheta": 0.0}
    for i in range(1, 201):
        f.update(i * DT, 0.0, walk)
    assert f.x > 0.3 and f.sigma() > 0.1        # 4 s of command alone: about 0.6 m, wide
    r = f.fix(4.0, (0.40, 0.02), 0.0)            # the camera says 0.40 m
    assert r["accepted"] and abs(f.x - 0.40) < 0.03 and f.sigma() < 0.03


def test_fusion_gates_one_wild_fix_and_reseeds_on_two_that_agree():
    f = hv.HomeFusion(legs=False)
    f.seed(0.0, 0.0)
    for i in range(1, 51):
        f.update(i * DT, 0.0, {"mode": "walk", "vx": 0.0, "vtheta": 0.0})
    assert not f.fix(1.0, (0.8, 0.5), 0.0)["accepted"]
    assert f.fix(1.0, (0.81, 0.5), 0.0)["accepted"] and abs(f.x - 0.81) < 0.03


def test_fusion_vo_corrects_a_wrong_speed_prior():
    """The command says 0.16 m/s, the feet slip to 0.08: the VO steps pull the estimate to the real distance."""
    f = hv.HomeFusion(legs=False)
    f.seed(0.0, 0.0)
    walk = {"mode": "walk", "vx": 0.25, "vtheta": 0.0}
    for i in range(1, 251):
        f.update(i * DT, 0.0, walk)
        if i % 10 == 0:
            f.vo(0.2, (0.08 * 0.2, 0.0))
    assert abs(f.x - 0.08 * 5.0) < 0.05


# --- closed returns on a slipping fake duck ------------------------------------------------------------------------
class FakeDuck:
    """Truth: the trunk moves at slip x the command's prior speed (so the command alone is wrong), drifts sideways,
    turns at 0.9 x vtheta and walks forward 0.03 m/s while turning in place."""

    def __init__(self, slip, side=0.01, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw, self.slip, self.side = x, y, yaw, slip, side
        self.cmd = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0, "head": {"head_pitch": 0.35, "head_yaw": 0.0}}
        self.t = 100.0

    def step(self):
        vx, vth = float(self.cmd.get("vx") or 0), float(self.cmd.get("vtheta") or 0)
        u = 0.157 * vx / 0.25 * self.slip if vx > 0 else (0.03 if abs(vth) > 1e-3 else 0.0)
        w = self.side if vx > 0 else 0.0
        self.yaw += 0.9 * vth * DT
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (u * c - w * s) * DT
        self.y += (u * s + w * c) * DT
        self.t += DT

    def state(self):
        return dict(t=self.t, mode="walk", torque=True, yaw=self.yaw, ok=True, gyro=[0.0, 0.0, 0.0],
                    q=q_head(self.cmd.get("head")), gb=STAND["gb"], cmd=dict(self.cmd))


def run_fetch(world, slip, ball=(0.9, 0.35), caller=None, people=None, seconds=150.0, caller_stop=0.4):
    kin, tv, cam = world
    duck = FakeDuck(slip)
    fusion = hv.HomeFusion(legs=False)
    fusion.seed(duck.t, duck.yaw)
    starts = hv.StartViews()
    frame = {"idx": 0}
    hist = []

    def frames():
        frame["idx"] += 1
        st = duck.state()
        return cam.render(duck.x, duck.y, duck.yaw, st["q"], st["gb"]), duck.t - 0.10, frame["idx"]

    def state_at(t):
        return min(hist, key=lambda s: abs(s["t"] - t)) if hist else None

    walked = {"v": False}
    vis = fh.Vision(kin, fusion, starts, frames, state_at, keep_starts=lambda: not walked["v"])

    def tick():
        duck.step()
        st = duck.state()
        hist.append(st)
        del hist[:-150]
        fusion.update(st["t"], st["yaw"], st["cmd"], walking=True)
        if int(round(duck.t / DT)) % 10 == 0:
            vis.poll(duck.t)

    # at the start: the scan looks (head pitch 0.6 and 0.9) like seepick's, standing
    for head in ({"head_pitch": 0.6, "head_yaw": 0.0}, {"head_pitch": 0.9, "head_yaw": 0.0}):
        duck.cmd = dict(duck.cmd, head=head)
        for _ in range(40):
            tick()
    assert len(starts.views) == 2
    walked["v"] = True
    # outbound, scripted like the approach: turn to the ball, walk, stand (the pick)
    b = math.atan2(ball[1], ball[0])
    sgn = 1.0 if b >= 0 else -1.0
    duck.cmd = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.3 * sgn, "head": {"head_pitch": 0.35, "head_yaw": 0.0}}
    while sgn * (b - duck.yaw) > 0:
        tick()
    duck.cmd = dict(duck.cmd, vtheta=0.0, vx=0.25)
    for _ in range(int(60 / DT)):   # steer at the ball (the approach sees it); stop 0.12 m short
        if math.hypot(ball[0] - duck.x, ball[1] - duck.y) <= 0.12:
            break
        err = fh.wrap(math.atan2(ball[1] - duck.y, ball[0] - duck.x) - duck.yaw)
        duck.cmd["vtheta"] = max(-0.3, min(0.3, err))
        tick()
    duck.cmd["vtheta"] = 0.0
    duck.cmd = dict(duck.cmd, vx=0.0)
    for _ in range(100):
        tick()
    start = dict(t=0.0, yaw0=0.0, round=None)
    ctl = fh.GoHome(fusion, start, caller, duck.state, lambda c: duck.cmd.update(c) or duck.cmd.pop("for_s", None),
                    now=lambda: duck.t, log=lambda s: None, max_s=seconds, fix=vis.fix,
                    people=(lambda now, since: people(duck, now, since)) if people else None, caller_stop=caller_stop)
    while ctl.phase not in ("done", "failed") and duck.t < 2000:
        tick()
        ctl.step()
    return ctl, duck


@pytest.mark.parametrize("slip", [0.6, 1.0, 1.3])
def test_closed_return_home_with_slipping_feet(world, slip):
    ctl, duck = run_fetch(world, slip)
    err = math.hypot(duck.x, duck.y)
    assert ctl.result["ok"], ctl.result
    assert err < 0.12, (err, ctl.result)            # acceptance about 0.25 m
    assert ctl.result["home_fix"] is not None and ctl.result["fix_accepted"] >= 1


def test_closed_return_to_the_caller_in_view(world):
    caller_xy = (-0.5, 1.2)
    caller = dict(t=1.0, bearing=math.atan2(caller_xy[1], caller_xy[0]), range_m=1.3, head_pitch=0.8)

    def people(duck, now, since):
        if duck.t - 0.1 < since:
            return []
        c, s = math.cos(duck.yaw), math.sin(duck.yaw)
        dx, dy = caller_xy[0] - duck.x, caller_xy[1] - duck.y
        x, y = c * dx + s * dy, -s * dx + c * dy
        if x < 0.25 or abs(math.atan2(y, x)) > math.radians(50):   # outside the picture
            return []
        return [dict(t=duck.t - 0.1, xy_foot=(x * 1.03, y), yaw=duck.yaw, cut=False, face=None)]

    ctl, duck = run_fetch(world, 0.8, caller=caller, people=people)
    d = math.hypot(caller_xy[0] - duck.x, caller_xy[1] - duck.y)
    face = math.atan2(caller_xy[1] - duck.y, caller_xy[0] - duck.x)
    assert ctl.result["ok"] and ctl.result["went_to_caller"], ctl.result
    assert 0.3 < d < 0.55, d
    assert abs(fh.wrap(face - duck.yaw)) < math.radians(15)


def test_caller_not_in_view_goes_home_and_faces_the_caller_bearing(world):
    caller = dict(t=1.0, bearing=math.radians(150), range_m=1.0, head_pitch=0.8)
    ctl, duck = run_fetch(world, 1.0, caller=caller, people=lambda duck, now, since: [])
    assert ctl.result["ok"] and not ctl.result["went_to_caller"]
    assert math.hypot(duck.x, duck.y) < 0.15
    cx, cy = math.cos(caller["bearing"]), math.sin(caller["bearing"])
    assert abs(fh.wrap(math.atan2(cy - duck.y, cx - duck.x) - duck.yaw)) < math.radians(15)
