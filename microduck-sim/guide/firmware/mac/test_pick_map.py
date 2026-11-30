"""pick_map.PickMap on test_seepick's fake robot (GotoDuck: a seeing pick lasts PICK_S in mode "seepick", then hands
back to walk with the jaw holding or not). JawDuck adds the jaw angle of a real bite: open to 20 deg, closing from
1.6 s, the beaks meeting at 1.85 s and then resting at 9.5 deg with the ball or -1.2 deg empty (robot 2026-11-28,
near-ball-20261128/robot-20261128/out_summary.txt).

    ../../../microduck_rl/.venv/bin/python -m pytest -q test_pick_map.py
"""
import math
import os
import sys
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pick_map as pm
import pickrun
import robot_slow_moves as rsm  # noqa: E402
import seepick as sp  # noqa: E402
from test_approach import KIN, ball_det  # noqa: E402
from test_seepick import GotoDuck  # noqa: E402

ZERO = [dict(mode="walk", cmd={"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0})]
HELD_DEG, EMPTY_DEG = 9.5, -1.2


class JawDuck(GotoDuck):
    """mode_at: s after the pick command, the brain goes to monitor (a guard trip) and stays there."""

    def __init__(self, outcomes, mode_at=None, jaw=True):
        super().__init__((0.6, 0.4), outcomes)
        self.mode_at, self.jaw, self.rest = mode_at, jaw, EMPTY_DEG
        self.pick_sent_t = None

    def detect(self, frame, accept=None):
        if self.in_beak:
            return None
        # The detector's floor-width gate is live in this suite. Render a 15 mm ball
        # at its physical size even as the head and the camera-to-ball distance change.
        return ball_det(self.q, self.obj_robot(), width=0.015, radius=0.0075)

    def send(self, cmd):
        if cmd.get("mode") == "seepick" and self.pick_t is None and self.mode != "seepick":
            self.pick_sent_t = self.t
        super().send(cmd)

    def advance(self, dt=0.05):
        if self.mode_at is not None and self.pick_t is not None and self.t - self.pick_t >= self.mode_at:
            self.mode = "monitor"
        super().advance(dt)
        if self.pick_t is None and self.pick_sent_t is not None and self.mode == "walk":
            self.rest = HELD_DEG if self.holding else EMPTY_DEG

    def jaw_deg(self):
        if self.pick_t is None:
            return self.rest
        el = self.t - self.pick_t
        if el < 0.8:
            return 2.0 + 18.0 * el / 0.8
        if el < 1.6:
            return 20.0
        end = HELD_DEG if self.outcome != "miss" else EMPTY_DEG
        if el < 1.85:
            return 20.0 + (end - 20.0) * (el - 1.6) / 0.25
        return end

    def state(self):
        s = super().state()
        s["jaw_deg"] = self.jaw_deg() if self.jaw else None
        return s

    def put_ball(self, x, y):
        """The person takes any ball from the beak and puts one at foot-frame (x, y) of the robot as it stands now."""
        c, s = math.cos(self.th), math.sin(self.th)
        self.obj = (self.X + c * x - s * y, self.Y + s * x + c * y)
        self.holding, self.in_beak, self.rest = False, False, EMPTY_DEG


class ToeKin:
    """The fake kinematics' toe line: DuckKin.toe_front as the other agent adds it, (x_left, x_right)."""

    def __init__(self, left=0.050, right=0.058):
        self.v = (left, right)

    def toe_front(self, q, gb):
        return self.v


class NoToeKin:
    """KIN without toe_front (the method missing)."""

    def __getattr__(self, name):
        if name == "toe_front":
            raise AttributeError(name)
        return getattr(KIN, name)


def make(duck, places, tries=2, cmds=ZERO, kin=None, far_x=0.135, side_ok=True):
    """far_x 0.135: the historical experiment envelope these placements were written for."""
    """places: foot-frame (x, y) the person puts the ball at, one per ask."""
    pk = sp.SeePick(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                    make_approach=None, now=lambda: duck.t, log=lambda s: None)
    lines, asks = [], []
    places = list(places)

    def ask(prompt):
        asks.append(prompt)
        duck.put_ball(*places.pop(0))

    ctl = pm.PickMap(pk, duck.state, duck.send, lambda: cmds, lambda: duck.t, duck.advance, ask, lines.append,
                     toe_line=pm.toe_line_fn(kin if kin is not None else ToeKin(), lines.append), tries=tries)
    ctl.lines, ctl.asks = lines, asks
    ctl.far_x, ctl.side_ok = far_x, side_ok
    return ctl


def picks(duck):
    return duck.picks


# --- a hold and a miss ------------------------------------------------------------------------------------------------
def test_a_held_and_a_missed_try_are_recorded_with_toe_relative_numbers():
    duck = JawDuck(["hold", "miss"])
    ctl = make(duck, [(0.11, 0.01), (0.12, -0.03)], tries=2)
    res = ctl.run()
    assert res["aborted"] is None and res["refused"] is None, (res, ctl.lines)
    recs = res["records"]
    assert [r["try"] for r in recs] == [1, 2] and [r["held"] for r in recs] == [True, False], recs
    for r, (px, py) in zip(recs, [(0.11, 0.01), (0.12, -0.03)]):
        assert r["toe_x"] == 0.058 and r["toe_src"] == "toe_front"
        assert abs(r["ahead_cm"] - (r["x"] - 0.058) * 100) < 1e-9 and abs(r["left_cm"] - r["y"] * 100) < 1e-9
        assert abs(r["x"] - px) < 0.02 and abs(r["y"] - py) < 0.02, (r["x"], r["y"], px, py)   # the camera's reading
        assert r["t_meet"] is not None and abs(r["t_meet"] - 1.85) < 0.1
        assert all(k in r["head"] for k in pm.HEAD_KEYS) and set(r["times"]) >= {"ask", "measured", "pick", "handback"}
    assert abs(recs[0]["jaw_deg"] - HELD_DEG) < 0.01 and abs(recs[1]["jaw_deg"] - EMPTY_DEG) < 0.01
    # the pick command is seepick's: y 0 inside its y window, the measured y outside it (PICK_SEND_Y False)
    assert duck.picks[0]["y"] == 0.0 and abs(duck.picks[1]["y"] - sp.bite_send_y(recs[1]["y"])) < 1e-3
    assert abs(duck.picks[0]["x"] - recs[0]["x"]) < 1e-3
    held_line = next(ln for ln in ctl.lines if ln.startswith("第 1 次："))
    assert "叼住" in held_line and f"脚尖前 {recs[0]['ahead_cm']:.1f} cm" in held_line and "偏左" in held_line
    assert "9.5°" in held_line
    miss_line = next(ln for ln in ctl.lines if ln.startswith("第 2 次："))
    assert "咬空" in miss_line and "偏右" in miss_line and "-1.2°" in miss_line
    assert "先把嘴里的球取出来" in ctl.asks[1]        # after the hold
    s = res["summary"]
    assert s["picks"] == 2 and s["holds"] == 1 and s["misses"] == 1
    # every walk command written carries the head keys; nothing walk was written during a pick
    walk = [c for _, c in duck.sent if c.get("mode") == "walk"]
    assert walk and all(all(k in (c.get("head") or {}) for k in pm.HEAD_KEYS) for c in walk)
    assert duck.over == []


# --- the ball ---------------------------------------------------------------------------------------------------------
def test_a_ball_not_found_is_not_counted_and_asked_again():
    duck = JawDuck(["hold"])
    ctl = make(duck, [(0.6, 0.4), (0.11, 0.0)], tries=1)
    res = ctl.run()
    assert res["aborted"] is None, (res, ctl.lines)
    assert len(ctl.asks) == 2 and all("第 1/1 次" in a for a in ctl.asks)
    assert any("没看到球（这次不算）" in ln for ln in ctl.lines)
    assert [r["try"] for r in res["records"]] == [1] and res["records"][0]["held"] is True
    assert len(duck.picks) == 1


def test_a_ball_beyond_the_tried_envelope_is_skipped_without_a_bite():
    duck = JawDuck(["miss"])
    ctl = make(duck, [(0.17, 0.0), (0.12, 0.0)], tries=1)
    res = ctl.run()
    assert res["aborted"] is None, (res, ctl.lines)
    first, second = res["records"]
    assert first["skipped"] and first["held"] is None and first["x"] > ctl.far_x
    assert any("超出本次试验指定的最远距离" in ln for ln in ctl.lines)
    assert len(duck.picks) == 1 and second["held"] is False and second["try"] == 1


def test_a_ball_too_near_the_toes_is_skipped_without_a_bite():
    duck = JawDuck(["miss"])
    ctl = make(duck, [(0.101, 0.0), (0.12, 0.0)], tries=1, kin=ToeKin(0.073, 0.075))
    res = ctl.run()
    assert res["aborted"] is None, (res, ctl.lines)
    first, second = res["records"]
    assert first["skipped"] and first["held"] is None and first["x"] < 0.075 + pm.NEAR_MARGIN_M
    assert any("跳过：球离脚尖太近" in ln for ln in ctl.lines)
    assert len(duck.picks) == 1 and second["held"] is False and second["try"] == 1
    assert res["summary"]["skipped"] == 1 and res["summary"]["picks"] == 1


# --- the stops --------------------------------------------------------------------------------------------------------
def test_a_brain_mode_change_during_the_pick_ends_the_run_and_writes_nothing():
    duck = JawDuck(["hold"], mode_at=1.0)
    ctl = make(duck, [(0.11, 0.0)], tries=2)
    res = ctl.run()
    assert "走路模式" in res["aborted"], res
    assert any("没有再写命令" in ln for ln in ctl.lines)
    t_left = duck.pick_sent_t + 1.0
    assert not any(t > t_left + 0.06 for t, _ in duck.sent)
    assert not any(t > t_left + 0.06 for t, _ in duck.over)


def test_refuses_to_start_when_the_last_commands_are_not_a_stand():
    duck = JawDuck(["hold"])
    cmds = ZERO + [dict(mode="walk", cmd={"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0})]
    ctl = make(duck, [(0.11, 0.0)], cmds=cmds)
    res = ctl.run()
    assert res["refused"] and "不是原地站立" in res["refused"] and duck.sent == [] and ctl.asks == []
    assert make(JawDuck([]), [], cmds=[]).run()["refused"]


def test_refuses_to_start_when_not_standing():
    duck = JawDuck(["hold"])
    duck.state_ = duck.state
    duck.state = lambda: dict(duck.state_(), gb=(-0.9, 0.0, -0.3))
    ctl = make(duck, [(0.11, 0.0)])
    res = ctl.run()
    assert res["refused"] and "没有站着" in res["refused"] and duck.sent == []


def test_refuses_to_start_when_the_jaw_is_not_read():
    duck = JawDuck(["hold"], jaw=False)
    ctl = make(duck, [(0.11, 0.0)])
    res = ctl.run()
    assert res["refused"] and "下巴" in res["refused"] and duck.sent == []


# --- the toe line -----------------------------------------------------------------------------------------------------
def test_the_toe_line_falls_back_to_seepick_toe_x_when_toe_front_is_missing():
    lines = []
    f = pm.toe_line_fn(NoToeKin(), lines.append)
    assert f({}, (0, 0, -1)) == (sp.TOE_X, "seepick.TOE_X") and any("toe_front" in ln for ln in lines)
    lines2 = []
    assert pm.toe_line_fn(ToeKin(0.061, 0.057), lines2.append)({}, (0, 0, -1)) == (0.061, "toe_front") and not lines2
    duck = JawDuck(["hold"])
    ctl = make(duck, [(0.11, 0.0)], tries=1, kin=NoToeKin())
    r = ctl.run()["records"][0]
    assert r["toe_x"] == sp.TOE_X and r["toe_src"] == "seepick.TOE_X"
    assert abs(r["ahead_cm"] - (r["x"] - sp.TOE_X) * 100) < 1e-9


# --- the jaw rule and the summary -------------------------------------------------------------------------------------
def test_jaw_reading_finds_the_meet_and_reads_1_5_s_later():
    duck = JawDuck(["hold"])
    duck.pick_t, duck.outcome = 0.0, "hold"
    samples = []
    for i in range(80):
        duck.t = i * 0.05
        samples.append((duck.t, duck.jaw_deg()))
    r = pm.jaw_reading(samples, 0.0)
    assert abs(r["t_meet"] - 1.85) < 0.1 and abs(r["jaw_deg"] - HELD_DEG) < 0.01
    assert pm.jaw_reading(samples[:60], 0.0) is None          # not yet 1.5 s after the meet
    assert pm.jaw_reading([(i * 0.05, 2.0) for i in range(80)], 0.0) is None   # the jaw never closed from a peak


def test_summary_rectangle_and_the_misses_inside_it():
    def r(n, x, y, held, toe=0.058):
        return {"try": n, "x": x, "y": y, "held": held, "ahead_cm": (x - toe) * 100, "left_cm": y * 100}
    recs = [r(1, 0.090, 0.010, True), r(2, 0.110, -0.020, True), r(3, 0.100, 0.000, False),
            r(4, 0.130, 0.000, False), r(5, 0.095, 0.030, True, toe=0.050),
            {"try": 6, "x": 0.06, "y": 0.0, "held": None, "skipped": "too near", "ahead_cm": 0.2, "left_cm": 0.0}]
    s = pm.summarize(recs)
    assert (s["picks"], s["holds"], s["misses"], s["skipped"]) == (5, 3, 2, 1)
    assert s["rect_foot_m"] == dict(x=[0.090, 0.110], y=[-0.020, 0.030])
    rt = s["rect_toe_cm"]
    assert abs(rt["ahead_cm"][0] - 3.2) < 1e-9 and abs(rt["ahead_cm"][1] - 5.2) < 1e-9
    assert abs(rt["left_cm"][0] + 2.0) < 1e-9 and abs(rt["left_cm"][1] - 3.0) < 1e-9
    assert s["misses_inside_toe"] == [3] and s["misses_inside_foot"] == [3]
    assert pm.summarize([r(1, 0.1, 0.0, False)])["rect_toe_cm"] is None


def test_dry_run_prints_the_plan_and_moves_nothing(capsys):
    assert pm.main(["--dry-run", "--tries", "4"]) == 0
    out = capsys.readouterr().out
    assert "4 次" in out and "叼住" in out


def test_head_commands_ramp_at_most_head_rate_between_walk_writes():
    """Shawn 2026-11-28: the look-down at the floor was too abrupt (neck command jumped 1.1 rad in one tick)."""
    duck = JawDuck(["hold"])
    ctl = make(duck, [(0.11, 0.01)], tries=1)
    res = ctl.run()
    assert res["aborted"] is None and res["refused"] is None, (res, ctl.lines)
    step = rsm.HEAD_RATE * rsm.DT + 1e-6
    prev = None
    sent = [e["sent"] for e in ctl.ticks if "sent" in e and not e.get("stop")]
    assert any(c.get("mode") == "seepick" for c in sent)
    for c in sent:
        if c.get("mode") != "walk":
            prev = None          # after the pick the ramp restarts from the joints
            continue
        h = c["head"]
        if prev is not None:
            assert all((h[k] - prev[k]) * rsm.HEAD_DOWN_SIGN[k] <= step for k in rsm.HEAD_DOWN_SIGN), (prev, h)
        prev = h


def test_the_head_is_raised_home_after_the_pick_and_at_the_end():
    """Shawn 2026-11-28: after the bite the head goes back up, not left looking down."""
    duck = JawDuck(["hold", "miss"])
    ctl = make(duck, [(0.11, 0.01), (0.12, -0.03)], tries=2)
    res = ctl.run()
    assert res["aborted"] is None, (res, ctl.lines)
    walk = [c for _, c in duck.sent if c.get("mode") == "walk"]
    assert all(abs(walk[-1]["head"][k] - pm.HOME_HEAD[k]) < 1e-3 for k in pm.HEAD_KEYS), walk[-1]
    # before the second ask the head was already home
    t_ask2 = res["records"][1]["times"]["ask"]
    before = [c for t, c in duck.sent if t < t_ask2 - 1e-6 and c.get("mode") == "walk"]
    assert all(abs(before[-1]["head"][k] - pm.HOME_HEAD[k]) < 1e-3 for k in pm.HEAD_KEYS), before[-1]


def test_raising_the_head_is_not_ramped_only_lowering_is():
    """r05/r09: a ramped raise after the hand-back held the head low while the trunk tipped forward."""
    duck = JawDuck(["hold"])
    ctl = make(duck, [(0.11, 0.01)], tries=1)
    ctl.head_sent = {"neck_pitch": -0.6, "head_pitch": 1.2, "head_yaw": 0.0}
    out = ctl.ramp_head(dict(pm.HOME_HEAD))
    assert out["neck_pitch"] == round(pm.HOME_HEAD["neck_pitch"], 4) and out["head_pitch"] == round(pm.HOME_HEAD["head_pitch"], 4)
    ctl.head_sent = dict(pm.HOME_HEAD)
    out = ctl.ramp_head({"neck_pitch": -0.75, "head_pitch": 1.4, "head_yaw": 0.0})
    step = rsm.HEAD_RATE * rsm.DT
    assert abs(out["neck_pitch"] - (pm.HOME_HEAD["neck_pitch"] - step)) < 1e-3
    assert abs(out["head_pitch"] - (pm.HOME_HEAD["head_pitch"] + step)) < 1e-3


def test_the_default_attempts_a_bite_beyond_the_old_far_edge():
    duck = JawDuck(["miss"])
    ctl = make(duck, [(0.12, 0.015)], tries=1, far_x=None, side_ok=False, kin=ToeKin(0.040, 0.039))
    res = ctl.run()
    record, = res["records"]
    assert record["x"] > 0.10 and len(duck.picks) == 1 and record["held"] is False, (res, ctl.lines)


def test_a_ball_outside_the_beak_is_skipped_by_default():
    """2026-11-28: picks told a sideways y fell 3 of 5; by default only the straight bite runs."""
    duck = JawDuck(["hold"])
    ctl = make(duck, [(0.11, -0.04), (0.11, 0.01)], tries=1, side_ok=False)
    res = ctl.run()
    first, second = res["records"]
    assert first["skipped"] and "beak" in first["skipped"] and len(duck.picks) == 1 and second["held"], (res, ctl.lines)
    assert duck.picks[0]["y"] == 0.0


def test_skip_ends_stops_after_one_skipped_look():
    duck = JawDuck(["hold"])
    ctl = make(duck, [(0.11, 0.09), (0.11, 0.0)], tries=1)
    ctl.skip_ends = True
    res = ctl.run()
    assert len(res["records"]) == 1 and res["records"][0]["skipped"] and duck.picks == [] and res["aborted"] is None, res
    assert all(abs(duck.sent[-1][1]["head"][k] - pm.HOME_HEAD[k]) < 1e-3 for k in pm.HEAD_KEYS)


def test_operator_p_bites_once_with_only_the_excess_side_offset_on_the_recorded_ball():
    opts = SimpleNamespace(far=False, side=False, handback_early=False, michael_kneel=False)
    cmd = pickrun.pick_cmd("/tmp/test-pick-result.json", opts)
    assert "--operator-pick" in cmd and "--tries 1" in cmd and "--skip-ends" in cmd
    duck = JawDuck(["miss"])
    ctl = make(duck, [(0.1180885, -0.008475)], tries=1, far_x=None, side_ok=False)
    ctl.operator_pick = ctl.skip_ends = True
    result = ctl.run()
    assert not result["aborted"] and not result["refused"], result
    first_ball = next(r["meas"] for r in ctl.pk.trace if "meas" in r)
    lock, = [r for r in ctl.ticks if "locked_frame" in r]
    assert lock["locked_frame"] == first_ball["frame"]
    rec, = result["records"]
    bite, = duck.picks
    assert rec["n_sightings"] >= rsm.MEASURE_N
    assert abs(rec["x"] - 0.1180885) < 0.001 and abs(rec["y"] + 0.008475) < 0.001
    balanced = [cmd for _, cmd in duck.sent if cmd.get("find_head_balance")]
    assert balanced and all(cmd["mode"] == "walk" and not any(cmd.get(k) for k in ("vx", "vy", "vtheta")) for cmd in balanced)
    assert bite["x"] == 0.1181 and bite["y"] == -0.0065
    assert abs(bite["y"]) <= abs(rec["y"]) and bite["y"] == sp.bite_send_y(rec["y"])
    assert pickrun.classify(result, ctl.ticks, [])["result"] == "咬空"


def test_operator_p_reports_no_sighting_and_sends_no_bite():
    duck = JawDuck([])
    ctl = make(duck, [(0.6, 0.4)], tries=1, far_x=None, side_ok=False)
    ctl.operator_pick = ctl.skip_ends = True
    result = ctl.run()
    assert not result["aborted"] and not result["refused"], result
    assert len(ctl.asks) == 1 and not duck.picks
    assert any("没有定位到球" in msg for msg in ctl.lines)
    summary = pickrun.classify(result, ctl.ticks, [])
    assert summary["why"] == "ball not found in scan"

def test_find_ankle_compensation_is_limited_and_releases_when_disabled_or_already_leaning_back():
    from walk_brain import FIND_ANKLE_MAX, FIND_ANKLE_RATE, find_ankle_back
    downward_head = [-1.1, 1.1, 0, 0]
    dt, bias = 0.02, 0.0
    for _ in range(80):
        updated = find_ankle_back(bias, dt, downward_head, 0.70, 0.0, True)
        assert 0 <= updated - bias <= FIND_ANKLE_RATE * dt + 1e-9
        bias = updated
    assert math.isclose(bias, math.radians(1.0)) and bias == FIND_ANKLE_MAX
    for enabled, gravity_x in ((False, 0.0), (True, -0.03)):
        released = bias
        for _ in range(80):
            updated = find_ankle_back(released, dt, downward_head, 0.70, gravity_x, enabled)
            assert 0 <= released - updated <= FIND_ANKLE_RATE * dt + 1e-9
            released = updated
        assert released == 0.0


def test_stationary_history_requires_fresh_contiguous_quiet_evidence():
    rows = [dict(t=i / 50, mode="walk", torque=True, fresh=True, imu_valid=True, gb=[0, 0, -1],
                 gyro_body=[0, 0, 0], cmd={"mode": "walk", "vx": 0}) for i in range(106)]
    assert pickrun.stationary(rows)
    assert not pickrun.stationary(rows[-90:])
    assert not pickrun.stationary(rows[:20] + rows[30:])
    for change in (dict(gyro_body=[0.6, 0, 0]), dict(fresh=False), dict(imu_valid=False),
                   dict(cmd={"mode": "walk", "vx": 0.25})):
        assert not pickrun.stationary([*rows[:-1], dict(rows[-1], **change)])


def test_pickrun_reports_the_pick_before_archiving_and_keeps_the_result_on_camera_copy_failure(tmp_path, monkeypatch):
    import json
    from unittest.mock import Mock

    phases = []
    record = {"records": [{"held": True}], "frames_dir": "/tmp/test-pick-frames"}

    def ssh(cmd, **kwargs):
        if cmd.startswith("cat "):
            return json.dumps(record) + "\nPICKRUN_TRACE_BEGIN\n" + json.dumps({"t": 1.0})
        assert cmd.startswith("tail ") and kwargs["compress"] and phases == ["PICKRUN_RECORDED"]
        return ""

    def report(line, **kwargs):
        tag, data = line.strip().split(" ", 1)
        assert json.loads(data)["result"] == "叼住"
        phases.append(tag)

    monkeypatch.setattr(pickrun, "ssh", ssh)
    monkeypatch.setattr(pickrun, "print", report, raising=False)
    monkeypatch.setattr(pickrun.subprocess, "run", Mock(side_effect=OSError("camera archive unavailable")))
    result = pickrun.collect_trial(tmp_path, "record", "brain", 100)
    assert phases == ["PICKRUN_RECORDED", "PICKRUN_ARCHIVING"]
    assert result["result"] == "叼住" and "camera archive unavailable" in result["archive_error"]
    assert json.loads((tmp_path / "pick_map.json").read_text()) == record
