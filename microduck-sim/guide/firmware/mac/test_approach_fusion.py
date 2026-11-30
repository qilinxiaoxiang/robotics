"""approach.Approach with --fusion (ball_fusion between frames) on fakes: off changes nothing, on the estimate follows
the body's measured motion instead of command time x V_REAL, a gated sighting moves nothing, the filter's stop-and-look
ends a blind stretch, and the --fusion flags of approach.py and seepick.py reach the Approach. No robot, no MuJoCo.

    python3 -m pytest -q test_approach_fusion.py
"""
import importlib.util
import math
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach as apc  # noqa: E402
from test_approach import KIN, W, H, FakeDuck, SlowLearned  # noqa: E402

G = 9.795


def still_state(duck):
    """FakeDuck's state plus a still accelerometer: gravity only, the sensor level (raw quaternion identity)."""
    st = duck.state()
    st.update(acc=[0.0, 0.0, G], quat_raw=[1.0, 0.0, 0.0, 0.0])
    return st


def make(duck, fusion, det=None, state=None):
    state = state or duck.state
    return apc.Approach(KIN, lambda: duck.frame, state, lambda t: state(), duck.send, det or duck.detect,
                        now=lambda: duck.t, log=lambda s: None, fusion=fusion)


BEFORE_FUSION = "deec8eb0a602d1fd012f8ad28ecef184a84f0076"   # last commit of approach.py without the fusion wiring


def head_module(tmp_path):
    """approach.py as it was before the fusion wiring (commit BEFORE_FUSION), loaded beside the working copy.
    Pinned to that commit, not HEAD: against HEAD the comparison would turn into the file against itself."""
    try:
        src = subprocess.run(["git", "show", BEFORE_FUSION + ":./approach.py"], cwd=HERE, capture_output=True,
                             text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return None
    p = tmp_path / "approach_head.py"
    p.write_text(src)
    spec = importlib.util.spec_from_file_location("approach_head", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


SCENARIOS = {
    "front_right": dict(obj=(0.7, -0.25)),
    "beside": dict(obj=(0.34, 0.195)),
    "cut_blob": dict(obj=(0.6, 0.0), head_pitch_max=0.7, cut_px=400),
    "slow_detector": dict(obj=(0.9, 0.0), slow=2.8, max_s=240.0),
}


def run(cls_mod, name, **kw):
    sc = SCENARIOS[name]
    duck = FakeDuck(sc["obj"])
    duck.head_pitch_max = sc.get("head_pitch_max", duck.head_pitch_max)
    duck.cut_px = sc.get("cut_px", 0)
    det = SlowLearned(duck, sc["slow"]) if sc.get("slow") else duck.detect
    logs = []
    ctl = cls_mod.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, det,
                           now=lambda: duck.t, log=logs.append, **kw)
    while ctl.phase not in ("done", "failed") and duck.t < sc.get("max_s", 60.0):
        duck.advance()
        ctl.step()
    return duck.sent, ctl.result, logs


@pytest.mark.parametrize("name", sorted(SCENARIOS))
def test_flag_off_preserves_reference_arrival_with_the_online_sweep(name, tmp_path):
    base = head_module(tmp_path)
    if base is None:
        pytest.skip("git not available: no committed approach.py to compare with")
    _, reference, _ = run(base, name)
    current = run(apc, name)
    assert run(apc, name, fusion=False) == current
    result = current[1]
    assert result["ok"] == reference["ok"] and result["why"] == reference["why"] == "arrived"
    lo, hi = apc.YW_DONE_R if SCENARIOS[name].get("slow") else apc.DONE_R
    assert lo <= result["r"] <= hi and abs(math.radians(result["bearing_deg"])) <= apc.DONE_BEARING


def test_a_walk_command_with_a_body_that_does_not_move_leaves_the_fused_estimate():
    """Command vx 0.25 for 2 s while the body stands (still accelerometer, the legs read no motion): the filter keeps
    the ball where it was; the dead-reckoning carry moves it by V_REAL x time."""
    out = {}
    for fusion in (False, True):
        duck = FakeDuck((0.5, 0.0))
        ctl = make(duck, fusion, state=lambda: still_state(duck))
        ctl.predict(still_state(duck))
        ctl.est, ctl.est_t, ctl.est_yaw = (0.5, 0.0), duck.t, 0.0
        ctl.walk_t0 = duck.t
        ctl.cmd = {"mode": "walk", "vx": apc.VX, "vy": 0.0, "vtheta": 0.0, "for_s": apc.CMD_FOR_S}
        for _ in range(40):
            duck.t += 0.05   # the fake body is not advanced: it does not move
            ctl.predict(still_state(duck))
        out[fusion] = (ctl.est[0], ctl.walked)
    old_x, old_walked = out[False]
    new_x, new_walked = out[True]
    assert 0.5 - old_x > 0.15 and old_walked > 0.15, out     # 0.15 x (0.5 x 1 s + 1 s) = 0.225 m
    # the filter's few millimetres come from the 0.4 s after the command starts, when the accelerometer window still
    # holds the stand (ball_fusion settle rule); bounds left loose so the filter's tuning can move under them
    assert abs(new_x - 0.5) < 0.02 and new_walked < 0.03, out


def test_a_sighting_far_outside_the_gate_is_rejected_and_the_estimate_stays():
    out = {}
    for fusion in (False, True):
        duck = FakeDuck((0.45, 0.0))
        duck.q["head_pitch"] = 0.7
        ctl = make(duck, fusion)
        for _ in range(30):   # standing, no command: the camera places the ball
            duck.advance()
            st = duck.state()
            ctl.predict(st)
            ctl.look(st)
        before = ctl.est
        assert before is not None and abs(before[0] - 0.45) < 0.03, before
        duck.obj = (0.62, 0.08)   # one frame of something else 19 cm away (inside JUMP_M)
        n = len(ctl.trace)
        while len(ctl.trace) == n:
            duck.advance()
            st = duck.state()
            ctl.predict(st)
            ctl.look(st)
        out[fusion] = (before, ctl.est, ctl.trace[-1])
    b, a, _ = out[False]
    assert math.hypot(a[0] - b[0], a[1] - b[1]) > 0.1, out[False]   # the old blend takes it (ALPHA_STAND)
    b, a, row = out[True]
    assert math.hypot(a[0] - b[0], a[1] - b[1]) < 0.002, out[True]
    assert "rejected" in row and "gated" in row["why"] and row["d2"] > 9.21, row


def blind_bottom(duck, ctl):
    """The walk with the ball gone out of the picture's bottom: approach phase, exit 'bottom', 0.45 m ahead."""
    st = still_state(duck)
    ctl.predict(st)
    ctl.est, ctl.est_t, ctl.est_yaw = (0.45, 0.0), duck.t, 0.0
    ctl.predict(st)    # the filter takes the position
    ctl.phase, ctl.walk_budget = "approach", 10.0
    ctl.walk_t0 = ctl.turn_t0 = duck.t
    ctl.seen_t, ctl.real_seen_t = duck.t - 1.0, duck.t
    ctl.exit, ctl.blind_from, ctl.exit_t, ctl.exit_yaw = "bottom", ctl.walked, duck.t - 1.0, 0.0
    ctl.last_box = (300, H - 25, 20, 20, W, H)
    return st


def test_stop_and_look_ends_the_blind_stretch_without_a_backward_command():
    duck = FakeDuck((0.45, 0.0))
    ctl = make(duck, True, state=lambda: still_state(duck))
    st = blind_bottom(duck, ctl)
    assert not ctl.bf.status(st["t"])["stop_and_look"]
    ctl.p_approach(st, duck.t, None)               # fresh and certain: the blind walk goes on
    assert ctl.phase == "approach" and duck.sent[-1][1]["vx"] == apc.VX
    ctl.bf.reset(ctl.est, 0.06)                    # 6 cm sd ...
    ctl.bf.last_update_t = st["t"] - 2.0           # ... and 2 s since a sighting
    assert ctl.bf.status(st["t"])["stop_and_look"]
    assert ctl.walked - ctl.blind_from < apc.BLIND_MAX_M   # the distance bound has not ended it
    ctl.p_approach(st, duck.t, None)
    assert ctl.phase == "settle", ctl.phase
    assert duck.sent[-1][1]["vx"] == 0.0 and duck.sent[-1][1]["vtheta"] == 0.0
    assert not [c for _, c in duck.sent if float(c.get("vx") or 0.0) < 0]


def test_stop_and_look_is_not_used_with_the_flag_off():
    duck = FakeDuck((0.45, 0.0))
    ctl = make(duck, False, state=lambda: still_state(duck))
    st = blind_bottom(duck, ctl)
    ctl.p_approach(st, duck.t, None)
    assert ctl.bf is None and ctl.phase == "approach" and duck.sent[-1][1]["vx"] == apc.VX


def test_the_fused_run_still_arrives_on_the_fake_robot():
    """The fake's joints never move while it walks (its legs would read standing), so the run goes without the leg
    source: IMU heading, command prior and camera."""
    duck = FakeDuck((0.7, -0.25))
    ctl = make(duck, True)
    ctl.legs = None
    while ctl.phase not in ("done", "failed") and duck.t < 60:
        duck.advance()
        ctl.step()
    assert ctl.result["ok"], ctl.result
    x, y = duck.obj_robot()
    assert apc.DONE_R[0] <= math.hypot(x, y) <= apc.DONE_R[1]


def test_parse_state_carries_the_raw_accelerometer_and_quaternion_when_the_row_has_them():
    import walk_brain
    from test_approach import STAND
    row = dict(t=1.0, mode="walk", torque=True, gb=[0.0, 0.0, -1.0], q=[STAND[n] for n in walk_brain.NAMES],
               quat=[1.0, 0.0, 0.0, 0.0], acc=[0.1, 0.0, 9.8])
    s = apc.parse_state(row)
    assert s["acc"] == [0.1, 0.0, 9.8] and s["quat_raw"] == [1.0, 0.0, 0.0, 0.0]
    del row["acc"]
    assert "acc" not in apc.parse_state(row) and "quat_raw" not in apc.parse_state(row)


# --- the flags --------------------------------------------------------------------------------------------------
class Captured(Exception):
    pass


class FakeCam:
    w, h = W, H

    def __init__(self, *a, **k):
        pass

    def latest(self):
        return np.zeros((H, W, 3), np.uint8), 0.0, 1

    def close(self):
        pass


def capture_approach(monkeypatch):
    got = []

    def fake(*a, **kw):
        got.append(kw)
        raise Captured()
    monkeypatch.setattr(apc, "Approach", fake)
    monkeypatch.setattr(apc, "ShmCamera", FakeCam)
    monkeypatch.setattr(apc, "camera_ready", lambda *a, **k: None)
    return got


@pytest.mark.parametrize("flag", [False, True])
def test_approach_main_passes_fusion(monkeypatch, tmp_path, flag):
    got = capture_approach(monkeypatch)
    log = tmp_path / "wired.jsonl"
    log.write_text("")
    argv = ["approach.py", "--log", str(log), "--trace", str(tmp_path / "t.jsonl")] + ([] if flag else ["--no-fusion"])
    monkeypatch.setattr(sys, "argv", argv)
    with pytest.raises(Captured):
        apc.main()
    assert got and got[0]["fusion"] is flag


@pytest.mark.parametrize("flag", [False, True])
def test_seepick_main_passes_fusion_with_the_near_stop(monkeypatch, tmp_path, flag):
    import seepick
    got = capture_approach(monkeypatch)

    class FakeSeePick:
        phase = "start"

        def __init__(self, *a, make_approach=None, **kw):
            self.make_approach, self.send_fn = make_approach, lambda c: None

        def step(self):
            self.make_approach()

        def time_limit(self, why):
            return True
    monkeypatch.setattr(seepick, "SeePick", FakeSeePick)
    log = tmp_path / "wired.jsonl"
    log.write_text("")
    argv = ["seepick.py", "--colour-only", "--stop-near", "--log", str(log), "--trace", str(tmp_path / "t.jsonl"),
            "--frames-dir", str(tmp_path / "pick-frames")]
    monkeypatch.setattr(sys, "argv", argv + ([] if flag else ["--no-fusion"]))
    with pytest.raises(Captured):
        seepick.main()
    assert got and got[0]["fusion"] is flag and got[0]["stop_near"] == seepick.NEAR_STOP
