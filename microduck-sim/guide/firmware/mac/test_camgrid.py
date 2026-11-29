"""camgrid.py (the fits, the sheet's words) and camgrid_map.CamGrid on test_pick_map's fake robot (JawDuck: the fake
camera reads the ball's near edge; ToeKin: toe line at foot-frame x 0.058).

    ../../../microduck_rl/.venv/bin/python -m pytest -q test_camgrid.py
"""
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import camgrid as cg  # noqa: E402
import camgrid_map as cgm  # noqa: E402
import pick_map as pm  # noqa: E402
import seepick as sp  # noqa: E402
from test_approach import KIN  # noqa: E402
from test_pick_map import ZERO, JawDuck, ToeKin  # noqa: E402

TOE = 0.058   # ToeKin's toe line (max of its two feet)
FAR = (0.6, 0.4)   # foot frame: a ball no look sees


def make(duck, answers, points, cmds=ZERO, saved=None):
    """answers: per ask, a foot-frame (x, y) to put the ball at and answer Enter, a paper point ('paper', a, l), a
    string answer (ball left where it is), or an exception to raise."""
    pk = sp.SeePick(KIN, lambda: duck.frame, lambda: duck.state(), lambda t: duck.state(), duck.send, duck.detect,
                    make_approach=None, now=lambda: duck.t, log=lambda s: None)
    events, answers = [], list(answers)

    def ask(prompt):
        events.append(("ask", prompt))
        a = answers.pop(0)
        if isinstance(a, BaseException):
            raise a
        if isinstance(a, str):
            return a
        if a[0] == "paper":
            duck.put_ball(TOE + a[1] / 100, a[2] / 100)
        else:
            duck.put_ball(*a)
        return ""

    def save(idx, path):
        if saved is None:
            return False
        saved.append((idx, path))
        return True

    ctl = cgm.CamGrid(pk, lambda: duck.state(), duck.send, lambda: cmds, lambda: duck.t, duck.advance, ask,
                      lambda s: events.append(("say", s)), toe_line=pm.toe_line_fn(ToeKin()), points=points,
                      save_frame=save, frames_dir="/fake/frames" if saved is not None else None)
    ctl.events = events
    return ctl


def says(ctl):
    return [s for k, s in ctl.events if k == "say"]


def assert_only_zero_walk_head_commands(duck):
    assert duck.sent, "nothing was written"
    for _, c in duck.sent:
        assert c.get("mode") == "walk", c                       # no seepick (bite), no stand
        assert all(abs(float(c.get(k, 0) or 0)) < 1e-9 for k in ("vx", "vy", "vtheta")), c   # no walking
        assert all(k in (c.get("head") or {}) for k in pm.HEAD_KEYS), c
    assert duck.picks == []


def head_is_home(cmd):
    return all(abs(cmd["head"][k] - pm.HOME_HEAD[k]) < 1e-3 for k in pm.HEAD_KEYS)


# --- the fits -------------------------------------------------------------------------------------------------------
def transform(points, rot_deg, shift, scale=(1.0, 1.0), noise=0.0, seed=1):
    rnd = random.Random(seed)
    th = math.radians(rot_deg)
    out = []
    for x, y in points:
        u = (math.cos(th) * x - math.sin(th) * y + shift[0], math.sin(th) * x + math.cos(th) * y + shift[1])
        out.append((scale[0] * u[0] + rnd.gauss(0, noise), scale[1] * u[1] + rnd.gauss(0, noise)))
    return out


def test_rigid_fit_recovers_the_sheets_shift_and_rotation():
    paper = list(cg.DEFAULT_POINTS)
    meas = transform(paper, 4.0, (0.8, -1.3), noise=0.05)
    f = cg.fit_rigid(paper, meas)
    assert abs(f["rot_deg"] - 4.0) < 0.5 and abs(f["shift_cm"][0] - 0.8) < 0.15 and abs(f["shift_cm"][1] + 1.3) < 0.15, f
    assert f["max_cm"] < 0.2 and f["rms_cm"] < 0.12
    exact = cg.fit_rigid(paper, transform(paper, -2.0, (0.3, 0.4)))
    assert exact["max_cm"] < 1e-9 and abs(exact["rot_deg"] + 2.0) < 1e-9


def test_scaled_fit_recovers_a_stretch_along_each_axis():
    paper = list(cg.DEFAULT_POINTS)
    meas = transform(paper, 3.0, (0.5, -0.8), scale=(1.20, 0.88), noise=0.03)
    s = cg.fit_scaled(paper, meas)
    assert abs(s["scale"][0] - 1.20) < 0.02 and abs(s["scale"][1] - 0.88) < 0.02, s
    assert abs(s["rot_deg"] - 3.0) < 0.6 and abs(s["shift_cm"][0] - 0.5) < 0.3 and abs(s["shift_cm"][1] + 0.8) < 0.3, s
    assert s["max_cm"] < 0.12
    fit, lines = cg.evaluate(paper, meas)
    assert fit["ok"] is False and cg.fit_rigid(paper, meas)["max_cm"] > cg.OK_CM
    v = lines[next(i for i, ln in enumerate(lines) if ln.startswith("结论："))]
    assert "需要修正" in v and ("前后方向拉长 19%" in v or "前后方向拉长 20%" in v) and "左右方向压短 12%" in v and "可以用这两个比例修正" in v, v


def test_a_good_camera_gets_the_no_correction_verdict_and_a_big_shift_is_named():
    paper = list(cg.DEFAULT_POINTS)
    fit, lines = cg.evaluate(paper, transform(paper, 1.0, (0.2, 0.1), noise=0.05))
    assert fit["ok"] and "结论：摄像头测距可用，不需要修正" in lines and not any(ln.startswith("注意") for ln in lines)
    fit, lines = cg.evaluate(paper, transform(paper, 0.0, (0.0, 7.7), noise=0.05))
    assert fit["ok"] and any(ln.startswith("注意") and "固定偏差" in ln for ln in lines), lines


def test_fewer_than_four_points_gives_no_verdict():
    fit, lines = cg.evaluate([(4, 0), (6, 0), (8, 0)], [(4.1, 0.0), (6.2, 0.1), (8.0, -0.1)])
    assert fit is None and len(lines) == 1 and "不下结论" in lines[0] and not any("结论：" in ln for ln in lines)


def test_points_and_the_sheets_words():
    assert cg.parse_points("4/0, 6/+4,9/-4") == [(4.0, 0.0), (6.0, 4.0), (9.0, -4.0)]
    assert len(cg.DEFAULT_POINTS) == 9
    assert cg.place_text(6, 0) == "离脚尖 6 cm 的横线、黑色中线上"
    assert "左手边" in cg.place_text(6, 4) and "4 cm" in cg.place_text(6, 4)
    assert "右手边" in cg.place_text(9, -4) and "-" not in cg.place_text(9, -4)


# --- the session ------------------------------------------------------------------------------------------------------
def test_a_session_measures_each_point_reports_at_once_and_only_moves_the_head():
    duck = JawDuck([])
    pts = [(4, 0), (6, 3), (8, -3), (5, 0)]
    saved = []
    ctl = make(duck, [("paper", a, l) for a, l in pts], pts, saved=saved)
    res = ctl.run()
    assert res["aborted"] is None and res["refused"] is None, (res, says(ctl))
    recs = res["records"]
    assert [r["paper_cm"] for r in recs] == [list(map(float, p)) for p in pts]
    for r in recs:
        assert r["toe_x"] == TOE and abs(r["ahead_cm"] - (r["x"] - TOE) * 100) < 1e-9 and abs(r["left_cm"] - r["y"] * 100) < 1e-9
        assert len(r["sightings"]) == r["n_sightings"] == pm.rsm.MEASURE_N
        for s in r["sightings"]:
            assert set(s) >= {"x", "y", "head_cmd", "head_q", "yaw", "frame", "t_cap", "frame_path"}
            assert all(k in s["head_q"] for k in pm.HEAD_KEYS) and s["head_cmd"] is not None
        assert r["spread_cm"] is not None and abs(r["err_cm"][1] - (r["left_cm"] - r["paper_cm"][1])) < 1e-9
        assert abs(r["left_cm"] - r["paper_cm"][1]) < 2.0   # the fake camera reads the ball's place
    # every sighting's frame is saved (the search look's too); the record names the final measurement's
    paths = {p for _, p in saved}
    assert all(s["frame_path"] in paths for r in recs for s in r["sightings"]) and all(p.startswith("/fake/frames/p") for p in paths)
    # each point's reading is said before the next ask
    order = [(k, s) for k, s in ctl.events]
    for i in range(1, len(pts)):
        j_ask = [n for n, (k, s) in enumerate(order) if k == "ask" and s.startswith(f"第 {i + 1}/")][0]
        assert any(k == "say" and s.startswith(f"第 {i} 点：量到") for k, s in order[:j_ask]), order
    assert any("离脚尖 6 cm 的横线、中线左边（鸭子左手边）3 cm" in s for k, s in order if k == "ask")
    assert res["fit"] is not None and any(s.startswith("结论：") for s in says(ctl))
    assert_only_zero_walk_head_commands(duck)
    assert head_is_home(duck.sent[-1][1])


def test_a_ball_not_seen_can_be_measured_again():
    duck = JawDuck([])
    pts = [(5, 0)]
    ctl = make(duck, [FAR, (TOE + 0.05, 0.0)], pts)
    res = ctl.run()
    assert res["aborted"] is None, (res, says(ctl))
    asks = [s for k, s in ctl.events if k == "ask"]
    assert len(asks) == 2 and "没看到球" in asks[1] and "再量一次" in asks[1]
    assert len(res["records"]) == 1 and res["records"][0]["attempts"] == 2 and res["skipped"] == []
    assert res["fit"] is None and any("不下结论" in s for s in says(ctl))
    assert_only_zero_walk_head_commands(duck)


def test_a_ball_not_seen_can_be_skipped():
    duck = JawDuck([])
    pts = [(5, 0), (6, 0)]
    ctl = make(duck, [FAR, "s", ("paper", 6, 0)], pts)
    res = ctl.run()
    assert res["aborted"] is None, (res, says(ctl))
    assert [s["paper_cm"] for s in res["skipped"]] == [[5.0, 0.0]] and [r["paper_cm"] for r in res["records"]] == [[6.0, 0.0]]
    assert any(s == "第 1 点跳过" for s in says(ctl))
    assert_only_zero_walk_head_commands(duck)


def test_q_ends_the_session_and_fits_what_was_measured():
    duck = JawDuck([])
    pts = [(4, 0), (6, 0), (8, 0)]
    ctl = make(duck, [("paper", 4, 0), "q"], pts)
    res = ctl.run()
    assert res["aborted"] is None and len(res["records"]) == 1 and res["fit"] is None
    assert head_is_home(duck.sent[-1][1])


def test_the_head_goes_home_after_ctrl_c():
    duck = JawDuck([])
    pts = [(4, 0), (6, 0)]
    ctl = make(duck, [("paper", 4, 0), KeyboardInterrupt()], pts)
    res = ctl.run()
    assert res["aborted"] == "Ctrl-C" and len(res["records"]) == 1
    assert_only_zero_walk_head_commands(duck)
    assert head_is_home(duck.sent[-1][1]) and any("头已抬回原位" in s for s in says(ctl))


def test_the_head_goes_home_after_a_tilt_abort():
    duck = JawDuck([])
    pts = [(4, 0), (6, 0)]
    ctl = make(duck, [("paper", 4, 0), ("paper", 6, 0)], pts)
    st0 = duck.state
    t_tip = []

    def state():
        s = st0()
        if any("第 2/" in p for k, p in ctl.events if k == "ask"):
            if not t_tip:
                t_tip.append(duck.t)
            if duck.t > t_tip[0] + 0.5:
                s = dict(s, gb=(-0.8, 0.0, -0.6))   # 53 deg tipped forward (beyond duck_posture.UPRIGHT_GZ)
        return s
    duck.state = state
    res = ctl.run()
    assert res["aborted"] and "没站直" in res["aborted"], res
    assert_only_zero_walk_head_commands(duck)
    assert head_is_home(duck.sent[-1][1])


def test_a_brain_mode_change_writes_nothing_more():
    duck = JawDuck([])
    pts = [(4, 0), (6, 0)]
    ctl = make(duck, [("paper", 4, 0), ("paper", 6, 0)], pts)
    st0 = duck.state
    seen = []

    def state():
        s = st0()
        if any("第 2/" in p for k, p in ctl.events if k == "ask"):
            if not seen:
                seen.append(len(duck.sent))
            s = dict(s, mode="monitor")
        return s
    duck.state = state
    res = ctl.run()
    assert "走路模式" in res["aborted"] and len(duck.sent) == seen[0], res
    assert any("没有再写命令" in s for s in says(ctl))


def test_refuses_to_start_when_the_last_commands_are_not_a_stand():
    duck = JawDuck([])
    cmds = ZERO + [dict(mode="walk", cmd={"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0})]
    ctl = make(duck, [("paper", 4, 0)], [(4, 0)], cmds=cmds)
    res = ctl.run()
    assert res["refused"] and "不是原地站立" in res["refused"] and duck.sent == []
    assert not any(k == "ask" for k, _ in ctl.events)


def test_dry_run_prints_the_plan(capsys):
    assert cgm.main(["--dry-run", "--points", "4/0,6/+4"]) == 0
    out = capsys.readouterr().out
    assert "2 个点" in out and "不叼、不走" in out
