"""robot_slow_moves.SlowMoves on test_seepick's fake robot (GotoDuck: the body follows the command as walk_wired's
filter delivers it). Each fake below answers commands in its own way; the routine measures the ball with seepick's
camera code and must reach the verdict the fake was built for.

    ../../../microduck_rl/.venv/bin/python -m pytest -q test_robot_slow_moves.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach as apc  # noqa: E402
import robot_slow_moves as rsm  # noqa: E402
import seepick as sp  # noqa: E402
from test_approach import KIN  # noqa: E402
from test_seepick import GotoDuck  # noqa: E402

ZERO = [dict(mode="walk", cmd={"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0})]


class ResponseDuck(GotoDuck):
    """GotoDuck whose body answers a walk command through resp(vx, vy, vtheta) -> (vx, vy, vtheta) actually walked.
    hide_after_move: the camera stops seeing the ball after the first moving command until the person puts it back.
    fail_at: state() raises this long after the first moving command (a fault mid-move)."""

    def __init__(self, obj, resp, hide_after_move=False, fail_at=None, mode_at=None, tilt_at=None):
        super().__init__(obj, [])
        self.resp, self.hide_after_move, self.hidden = resp, hide_after_move, False
        self.fail_at, self.mode_at, self.tilt_at, self.move_t = fail_at, mode_at, tilt_at, None

    def send(self, cmd):
        moving = any(cmd.get(k) for k in ("vx", "vy", "vtheta"))
        if moving and self.move_t is None:
            self.move_t = self.t
            if self.hide_after_move:
                self.hidden = True
        super().send(cmd)

    def advance(self, dt=0.05):
        c = self.cmd
        if c.get("mode") == "walk":
            vx, vy, vth = self.resp(*(float(c.get(k, 0) or 0) for k in ("vx", "vy", "vtheta")))
            self.cmd = dict(c, vx=vx, vy=vy, vtheta=vth)
        super().advance(dt)
        if c.get("mode") == "walk":
            self.cmd = c

    def since_move(self):
        return None if self.move_t is None else self.t - self.move_t

    def state(self):
        s = super().state()
        el = self.since_move()
        if self.fail_at is not None and el is not None and el >= self.fail_at:
            raise RuntimeError("fake fault mid-move")
        if self.mode_at is not None and el is not None and el >= self.mode_at:
            s["mode"] = "monitor"
        if self.tilt_at is not None and el is not None and el >= self.tilt_at:
            s["gb"] = (0.0, 0.8, -0.6)
        return s

    def detect(self, frame, accept=None):
        return None if self.hidden else super().detect(frame, accept)

    def put_ball(self, x, y):
        """The person puts the ball at foot-frame (x, y) of the robot as it stands now."""
        c, s = math.cos(self.th), math.sin(self.th)
        self.obj = (self.X + c * x - s * y, self.Y + s * x + c * y)
        self.hidden = False


def standstill_steps(vx, vy, vth):
    """Stands still under 0.15 m/s and 0.2 rad/s (the sim's reading of bw-s3-wh-2); steps at the anchors, sized near the
    simulator: vy 0.20 for 2 s about 3.6 cm, vx 0.25 for 0.6 s about 4 cm; backward at a fifth of the command."""
    if math.hypot(vx, vy) < 0.15 and abs(vth) < 0.2:
        return 0.0, 0.0, 0.0
    return (vx * (0.3 if vx > 0 else 0.2)), vy * 0.095, vth * 0.5


def creeper(vx, vy, vth):
    """Creeps 2 cm/s along any small command (4 cm in 2 s); the turn creeps forward."""
    if not (vx or vy or vth):
        return 0.0, 0.0, 0.0
    if vth and not (vx or vy):
        return 0.02, 0.0, 0.0
    n = math.hypot(vx, vy)
    return 0.02 * vx / n, 0.02 * vy / n, 0.0


def weak_anchors(vx, vy, vth):
    """Stands still at slow commands, and the anchors barely move (0.5 cm)."""
    if math.hypot(vx, vy) < 0.15 and abs(vth) < 0.2:
        return 0.0, 0.0, 0.0
    return vx * 0.03, vy * 0.0125, 0.0


def make(duck, moves=rsm.MOVES, cmds=ZERO):
    pk = sp.SeePick(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                    make_approach=None, now=lambda: duck.t, log=lambda s: None)
    lines, asks = [], []
    ctl = None

    def ask(prompt):
        asks.append(prompt)
        duck.put_ball(*ctl.want_ball)

    ctl = rsm.SlowMoves(pk, duck.state, duck.send, lambda: cmds, lambda: duck.t, duck.advance, ask, lines.append,
                        moves=moves)
    ctl.lines, ctl.asks = lines, asks
    return ctl


def duck_with_ball(resp, **kw):
    return ResponseDuck((rsm.BALL_NEAR_X, 0.0), resp, **kw)


def only(name):
    return [m for m in rsm.MOVES if m.name == name]


# --- the verdicts ---------------------------------------------------------------------------------------------------
def test_a_robot_standing_still_at_slow_commands_and_stepping_at_the_anchors_passes():
    duck = duck_with_ball(standstill_steps)
    ctl = make(duck)
    res = ctl.run()
    assert res["aborted"] is None and res["refused"] is None, res
    v = res["verdict"]
    assert v["overall"] == "PASS", (v, ctl.lines)
    assert v["slow_still"] == 9 and v["anchors"]["side20"]["in_band"] >= 2 and v["anchors"]["fwd25"]["in_band"] >= 2
    assert len(res["reps"]) == 21 and all(r["valid"] for r in res["reps"])
    assert ctl.lines[-1] == "N0R 结论：PASS"
    assert any(ln.startswith("slow_fwd 第2次: 前 ") and "球 " in ln and "→" in ln for ln in ctl.lines)
    # the fwd25 prompt, in cm ahead of the toes as they stand in this run (seepick.toe_line), not a fixed toe constant
    assert any(f"约 {(rsm.BALL_FAR_X - ctl.toe) * 100:.0f} cm" in a for a in ctl.asks)
    assert res["toe_x"] == ctl.toe
    assert any("往后退" in a for a in ctl.asks)               # the warning before the back moves
    assert all(v["back_retreat_cm"][n] for n in ("back10", "back20"))


def test_a_robot_creeping_4_cm_at_slow_commands_is_killed():
    duck = duck_with_ball(creeper)
    ctl = make(duck, moves=[m for m in rsm.MOVES if m.name in rsm.SLOW_ROWS])
    v = ctl.run()["verdict"]
    assert v["overall"] == "KILL", (v, ctl.lines)
    assert v["slow_crept"] >= rsm.KILL_N
    slow = [r for r in ctl.reps if r["valid"]]
    assert all(0.03 <= math.hypot(r["dx"], r["dy"]) <= 0.05 for r in slow), [(r["dx"], r["dy"]) for r in slow]


def test_anchors_out_of_band_fail():
    duck = duck_with_ball(weak_anchors)
    ctl = make(duck, moves=[m for m in rsm.MOVES if m.deciding])
    v = ctl.run()["verdict"]
    assert v["a"] and not v["b"] and v["overall"] == "FAIL", (v, ctl.lines)


def test_verdict_counts_invalid_repeats_against_the_pass_and_a_partial_run_is_incomplete():
    still = dict(valid=True, dx=0.001, dy=0.0, dturn_deg=1.0)
    reps = [dict(still, name=n) for n in rsm.SLOW_ROWS for _ in range(3)]
    reps[0] = dict(name="slow_fwd", valid=False, dx=None, dy=None, dturn_deg=None)
    reps[1] = dict(reps[1], dturn_deg=12.0)
    reps[2] = dict(reps[2], dx=0.016)
    v = rsm.verdict(reps)
    assert v["slow_still"] == 6 and not v["a"] and v["overall"] == "INCOMPLETE"
    reps += [dict(name="side20", valid=True, dx=0.0, dy=0.03, dturn_deg=0.0)] * 3
    reps += [dict(name="fwd25", valid=True, dx=0.04, dy=0.0, dturn_deg=0.0)] * 3
    assert rsm.verdict(reps)["overall"] == "FAIL"
    reps[1], reps[2] = dict(still, name="slow_fwd"), dict(still, name="slow_fwd")
    assert rsm.verdict(reps)["overall"] == "PASS"


# --- the displacement formula ----------------------------------------------------------------------------------------
def test_displacement_recovers_a_translation_and_a_15_deg_turn_within_2_mm():
    for (bx, by), (dx, dy), deg in (((0.17, 0.02), (0.03, -0.02), 15.0), ((0.20, -0.05), (-0.04, 0.05), -15.0),
                                    ((0.15, 0.0), (0.0, 0.0), 15.0)):
        psi = math.radians(deg)
        ex, ey = apc.rotate(bx - dx, by - dy, psi)          # the same ball seen from the moved, turned body
        gx, gy, gpsi = rsm.displacement(dict(x=bx, y=by, yaw=0.3), dict(x=ex, y=ey, yaw=0.3 + psi))
        assert math.hypot(gx - dx, gy - dy) < 0.002 and abs(gpsi - psi) < 1e-9


def test_displacement_on_the_fake_robot_frame_matches_its_true_motion():
    duck = duck_with_ball(standstill_steps)
    b0 = duck.obj_robot()
    s = dict(x=b0[0], y=b0[1], yaw=duck.th)
    duck.X, duck.Y, duck.th = 0.025, -0.018, math.radians(15)
    b1 = duck.obj_robot()
    gx, gy, gpsi = rsm.displacement(s, dict(x=b1[0], y=b1[1], yaw=duck.th))
    assert math.hypot(gx - 0.025, gy + 0.018) < 0.002 and abs(math.degrees(gpsi) - 15) < 1e-6


# --- the head and the stop -------------------------------------------------------------------------------------------
def test_every_command_written_carries_the_head_pose():
    duck = duck_with_ball(standstill_steps)
    ctl = make(duck, moves=only("slow_fwd") + only("fwd25"))
    ctl.run()
    assert duck.sent
    assert all(c.get("mode") == "walk" and all(k in (c.get("head") or {}) for k in rsm.HEAD_KEYS) for _, c in duck.sent)
    moves = [c for _, c in duck.sent if c.get("vx") or c.get("vy") or c.get("vtheta")]
    assert moves and all(c["head"]["head_yaw"] == 0.0 for c in moves)


def test_a_command_without_head_keys_is_never_written():
    duck = duck_with_ball(standstill_steps)
    ctl = make(duck)
    for bad in ({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0},
                {"mode": "walk", "vx": 0.1, "vy": 0.0, "vtheta": 0.0, "head": {"head_pitch": 1.0}},
                {"mode": "stand", "head": {"head_pitch": 1.0, "head_yaw": 0.0, "neck_pitch": -0.75}}):
        try:
            ctl.send(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"sent {bad}")
    assert duck.sent == []


def test_a_fault_mid_move_writes_the_stop():
    duck = duck_with_ball(standstill_steps, fail_at=1.0)
    ctl = make(duck, moves=only("slow_fwd"))
    res = ctl.run()
    assert "fake fault" in res["aborted"]
    last = duck.sent[-1][1]
    assert last["mode"] == "walk" and not (last["vx"] or last["vy"] or last["vtheta"]) and "head" in last
    assert any("停止" in ln and "已写原地站立命令" in ln for ln in ctl.lines)


def test_loss_of_upright_mid_move_writes_the_stop():
    duck = duck_with_ball(standstill_steps, tilt_at=0.5)
    ctl = make(duck, moves=only("slow_side"))
    res = ctl.run()
    assert "没站直" in res["aborted"]
    last = duck.sent[-1][1]
    assert not (last["vx"] or last["vy"] or last["vtheta"]) and "head" in last


def test_the_brain_leaving_walk_mode_ends_the_run_and_writes_no_walk():
    duck = duck_with_ball(standstill_steps, mode_at=0.5)
    ctl = make(duck, moves=only("slow_fwd"))
    res = ctl.run()
    assert "走路模式" in res["aborted"]
    t_left = duck.move_t + 0.5
    assert not any(t > t_left + 0.06 for t, _ in duck.sent)   # nothing written once the brain was in monitor


# --- the ball ---------------------------------------------------------------------------------------------------------
def test_a_lost_ball_after_a_move_marks_the_repeat_invalid_and_asks_to_put_it_back():
    duck = duck_with_ball(standstill_steps, hide_after_move=True)
    ctl = make(duck, moves=only("slow_fwd"))
    res = ctl.run()
    assert res["aborted"] is None, res
    r1 = res["reps"][0]
    assert not r1["valid"] and r1["dx"] is None
    assert any("看不到球，这次作废" in ln for ln in ctl.lines)
    assert ctl.asks and "放到脚尖正前方" in ctl.asks[0]
    assert all(r["valid"] for r in res["reps"][1:]) and len(res["reps"]) == 3


# --- the checks before anything moves -------------------------------------------------------------------------------
def test_refuses_to_start_when_the_last_commands_are_not_a_stand():
    duck = duck_with_ball(standstill_steps)
    cmds = ZERO + [dict(mode="walk", cmd={"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0})]
    ctl = make(duck, cmds=cmds)
    res = ctl.run()
    assert res["refused"] and "不是原地站立" in res["refused"] and duck.sent == []
    ctl = make(duck_with_ball(standstill_steps), cmds=[dict(mode="stand", cmd={"mode": "stand"})])
    assert ctl.run()["refused"]


def test_refuses_to_start_when_the_ball_is_not_seen():
    duck = ResponseDuck((0.6, 0.4), standstill_steps)
    ctl = make(duck)
    res = ctl.run()
    assert res["refused"] and "看不到球" in res["refused"]
    assert not any(c.get("vx") or c.get("vy") or c.get("vtheta") for _, c in duck.sent)


def test_refuses_to_start_when_not_upright():
    duck = duck_with_ball(standstill_steps)
    duck.state_ = duck.state
    duck.state = lambda: dict(duck.state_(), gb=(-0.9, 0.0, -0.3))
    ctl = make(duck)
    res = ctl.run()
    assert res["refused"] and "没有站着" in res["refused"] and duck.sent == []


def test_dry_run_prints_the_plan_and_moves_nothing(capsys):
    assert rsm.main(["--dry-run"]) == 0
    out = capsys.readouterr().out
    assert all(m.name in out for m in rsm.MOVES)
    assert rsm.main(["--dry-run", "--only", "side20"]) == 0
    out = capsys.readouterr().out
    assert "side20" in out and "slow_fwd" not in out


# --- the press rows (--press) ---------------------------------------------------------------------------------------
def test_the_press_rows_run_head_home_and_give_a_table_and_the_route_decision():
    duck = ResponseDuck((rsm.BALL_FAR_X, 0.0), standstill_steps)
    ctl = make(duck, moves=list(rsm.PRESS_MOVES))
    res = ctl.run()
    assert res["aborted"] is None and res["refused"] is None
    reps = res["reps"]
    assert [r["name"] for r in reps] == ["press06h"] * 3 + ["press10h"] * 5 + ["turnL12", "turnR12"] * 3
    assert [r["rep"] for r in reps if r["name"] == "turnL12"] == [1, 2, 3]
    assert all(r["head_mode"] == "home" and not r["deciding"] for r in reps)
    # every press was walked with the head at the walk default, and the ball was measured again after it
    home = {k: rsm.ap.DEFAULT_HEAD[k] for k in rsm.HEAD_KEYS}
    moving = [t["sent"] for t in ctl.ticks if t.get("sent") and any(t["sent"].get(k) for k in ("vx", "vy", "vtheta"))]
    assert moving and all(all(abs(c["head"][k] - home[k]) < 1e-6 for k in home) for c in moving)
    ps = res["press"]
    assert ps["rows"]["press10h"]["valid"] == 5 and ps["rows"]["press06h"]["valid"] == 3
    assert [t[0] for t in ps["table"]] == [0.6, 1.0] and ps["table"][0][1] < ps["table"][1][1]
    assert ps["decision"] == "press route stands"       # the fake duck repeats itself exactly
    assert abs(ps["rows"]["turnL12"]["median"] + ps["rows"]["turnR12"]["median"]) < 2.0   # left and right cancel
    assert any("按一下的路线成立" in line for line in ctl.lines)
    assert not any("N0R 结论" in line for line in ctl.lines)   # no N0R verdict line for a run without deciding rows


def test_the_press_rows_leave_the_n0r_rows_and_verdict_as_they_were():
    assert [m.name for m in rsm.MOVES] == ["slow_fwd", "slow_side", "slow_turn", "side20", "fwd25", "back10", "back20"]
    assert all(m.head == "look" for m in rsm.MOVES) and not any(m.deciding for m in rsm.PRESS_MOVES)
    reps = [dict(name="press10h", valid=True, dx=0.09, dy=0.0, dturn_deg=0.0, seconds=1.0)] * 5
    assert rsm.verdict(reps)["overall"] == "INCOMPLETE"


def test_a_scattered_press_proposes_training_and_a_lost_ball_keeps_the_turn():
    reps = [dict(name="press10h", valid=True, dx=d, dy=0.0, dturn_deg=0.0, seconds=1.0) for d in (0.06, 0.08, 0.10, 0.09, 0.07)]
    reps.append(dict(name="turnL12", valid=False, dx=None, dy=None, dturn_deg=18.0, seconds=1.2))
    ps = rsm.press_summary(reps)
    assert ps["decision"] == "propose slow-step training" and ps["rows"]["press10h"]["span"] == 4.0
    assert ps["rows"]["turnL12"]["values"] == [18.0] and ps["table"] == [[1.0, 0.08]]


def test_the_alternating_turn_rows_need_no_new_ball_placement():
    """A walker that turns 20 deg per turn row: the ball swings 6 cm to the side and back; the person is not asked."""
    def turner(vx, vy, vth):
        if math.hypot(vx, vy) < 0.15 and abs(vth) < 0.2:
            return 0.0, 0.0, 0.0
        return vx * 0.3, 0.0, vth   # 0.3 rad/s for 1.2 s: 20.6 deg
    duck = ResponseDuck((rsm.BALL_NEAR_X, 0.0), turner)
    ctl = make(duck, moves=[m for m in rsm.PRESS_MOVES if m.name.startswith("turn")])
    res = ctl.run()
    assert res["aborted"] is None and len(res["reps"]) == 6 and all(r["valid"] for r in res["reps"]), res["reps"]
    assert not ctl.asks, ctl.asks
    ps = res["press"]["rows"]
    assert 17 < ps["turnL12"]["median"] < 24 and -24 < ps["turnR12"]["median"] < -17


# --- the ball track: a ball that rolls away during a move -----------------------------------------------------------
class RollDuck(ResponseDuck):
    """ResponseDuck whose ball is kicked roll_at s after the first moving command: it leaves at speed (m/s) along
    bearing (rad, in the robot's foot frame at the kick) and slows by ball_track.DECEL_M_S2 until it stops (the
    2026-11-28 21:50 robot case: a backward move knocked the ball and it rolled away in front of the camera)."""

    def __init__(self, obj, resp, roll_at, speed, bearing):
        super().__init__(obj, resp)
        self.roll_at, self.speed, self.bearing, self.ball_v = roll_at, speed, bearing, None

    def advance(self, dt=0.05):
        el = self.since_move()
        if self.ball_v is None and el is not None and el >= self.roll_at:
            a = self.th + self.bearing
            self.ball_v = [self.speed * math.cos(a), self.speed * math.sin(a)]
        if self.ball_v is not None:
            v = self.ball_v
            s = math.hypot(*v)
            if s > 0:
                ns = max(0.0, s - rsm.bt.DECEL_M_S2 * dt)
                self.obj = (self.obj[0] + v[0] * dt, self.obj[1] + v[1] * dt)
                self.ball_v = [v[0] * ns / s, v[1] * ns / s]
        super().advance(dt)


BACK30 = rsm.Move("back30", -0.30, 0.0, 0.0, 1.5, 1, False)   # the 21:50 robot move (not an N0R row)


def test_a_ball_that_rolls_away_during_a_move_is_found_again_where_the_track_predicts():
    # kicked 0.3 s into the move at 0.3 m/s, 20 deg to the left: it stops about 15 cm further on, beyond the
    # look the move holds and beyond seepick's sweep (which ends at x 0.25)
    duck = RollDuck((rsm.BALL_NEAR_X, 0.0), standstill_steps, roll_at=0.3, speed=0.3, bearing=math.radians(20))
    ctl = make(duck, moves=[BACK30])
    res = ctl.run()
    assert res["aborted"] is None and res["refused"] is None, (res, ctl.lines[-4:])
    r = res["reps"][0]
    assert r["found_by"] in ("track", "bearing"), (r["found_by"], r["track_hint"], ctl.lines)
    assert r["ball_rolled"] and not r["valid"] and r["dx"] is None        # no still landmark: not counted
    h = r["track_hint"]
    assert h is not None and h["bearing_deg"] is not None and abs(h["bearing_deg"] - 20) < 15, h
    bx, by = duck.obj_robot()
    assert math.hypot(r["end"]["x"] - bx, r["end"]["y"] - by) < 0.04, (r["end"], (bx, by))
    # regained: the only ask is the back-step warning before the move, none after it
    assert ctl.ball is r["end"] and len(ctl.asks) == 1 and "往后退" in ctl.asks[0], ctl.asks
    assert any("滚走了，又找到了" in ln for ln in ctl.lines) and not any("看不到球" in ln for ln in ctl.lines)
    rows = [t["track"] for t in ctl.ticks if "track" in t]
    assert any(t["where"][2] == "move" for t in ctl.ticks if "track" in t)  # sightings during the move itself
    assert all(set(("x", "y", "t_cap", "taken")) <= set(row) for row in rows)
    # the search only moved the head; every moving command was the move's own
    moving = [c for _, c in duck.sent if c.get("vx") or c.get("vy") or c.get("vtheta")]
    assert moving and all((c["vx"], c["vy"], c["vtheta"]) == (-0.30, 0.0, 0.0) for c in moving)


def test_without_the_track_the_same_rolling_ball_is_lost_as_on_the_robot():
    duck = RollDuck((rsm.BALL_NEAR_X, 0.0), standstill_steps, roll_at=0.3, speed=0.3, bearing=math.radians(20))
    ctl = make(duck, moves=[BACK30])
    ctl.tracking = False
    res = ctl.run()
    assert not res["reps"][0]["valid"] and res["reps"][0]["end"] is None
    assert any("动完后看不到球" in ln for ln in ctl.lines)


def test_a_still_ball_gives_the_same_repeats_lines_and_asks_with_and_without_the_track():
    moves = only("slow_fwd") + only("fwd25") + [m for m in rsm.PRESS_MOVES if m.name == "press06h"]
    keys = ("name", "rep", "valid", "dx", "dy", "dturn_deg")
    out = []
    for on in (True, False):
        duck = duck_with_ball(standstill_steps)
        ctl = make(duck, moves=moves)
        ctl.tracking = on
        res = ctl.run()
        assert res["aborted"] is None, res
        out.append(([tuple(None if r[k] is None or isinstance(r[k], str) else round(r[k], 6) if isinstance(r[k], float)
                           else r[k] for k in keys) for r in res["reps"]], ctl.lines, ctl.asks,
                    [(c["vx"], c["vy"], c["vtheta"]) for _, c in duck.sent if c.get("vx") or c.get("vy") or c.get("vtheta")],
                    res["verdict"]))
        if on:
            assert all(not r["ball_rolled"] for r in res["reps"]) and any("track" in t for t in ctl.ticks)
    assert out[0][0] == out[1][0]
    zero = [[ln.replace("-0.0 ", "+0.0 ") for ln in o[1]] for o in out]   # the sign of a 1e-12 cm reading
    assert zero[0] == zero[1] and out[0][2] == out[1][2]
    assert len(out[0][3]) == len(out[1][3]) and out[0][4] == out[1][4]


def test_verdict_ignores_rows_that_are_not_in_moves():
    reps = [dict(name="back30", valid=True, dx=-0.05, dy=0.0, dturn_deg=0.0)]
    assert rsm.verdict(reps)["overall"] == "INCOMPLETE"
    saved = rsm.MOVES
    try:
        rsm.MOVES = (BACK30,)                 # a run whose move list holds no N0R row
        v = rsm.verdict(reps)
        assert v["anchors"] == {} and v["overall"] in ("PASS", "FAIL", "INCOMPLETE")
    finally:
        rsm.MOVES = saved


# --- --self-place: nobody moves the ball ----------------------------------------------------------------------------
def creeping_turner(vx, vy, vth):
    """Steps forward at 0.3 of the command, turns at 0.8 of it and creeps 2 cm/s forward while turning in place; stands
    still at slow commands."""
    if math.hypot(vx, vy) < 0.15 and abs(vth) < 0.2:
        return 0.0, 0.0, 0.0
    return vx * 0.3 + (0.02 if vth and not vx else 0.0), vy * 0.095, vth * 0.8


def make_self(duck, moves):
    ctl = make(duck, moves=moves)
    ctl.self_place = True
    far = []
    advance = ctl.sleep

    def sleep(dt):
        advance(dt)
        far.append(math.hypot(duck.obj[0] - duck.X, duck.obj[1] - duck.Y))
    ctl.sleep, ctl.far = sleep, far
    return ctl


def test_self_place_runs_the_press_rows_with_nobody_moving_the_ball():
    duck = ResponseDuck((rsm.BALL_FAR_X, 0.0), creeping_turner)
    ball = duck.obj
    ctl = make_self(duck, list(rsm.PRESS_MOVES))
    res = ctl.run()
    assert res["aborted"] is None and res["refused"] is None, (res["aborted"], ctl.lines[-6:])
    assert not ctl.asks and duck.obj == ball                    # nobody was asked and the ball never moved
    fwd = [r for r in res["reps"] if r["name"].startswith("press")]
    assert len(fwd) == 8 and all(r["valid"] for r in fwd), [(r["name"], r["valid"]) for r in fwd]
    assert all(abs(r["dx"] - 0.075 * r["seconds"]) < 0.012 for r in fwd), [(r["seconds"], r["dx"]) for r in fwd]
    assert any(p["kind"] == "away" for p in res["placing"])     # it stepped away from the ball by itself
    assert max(ctl.far) < rsm.SELF_AWAY_MAX_M + 0.10, max(ctl.far)   # and never left the floor around the ball
    # every placing move was a robot-tested command with the head at the walk default
    home = {k: rsm.ap.DEFAULT_HEAD[k] for k in rsm.HEAD_KEYS}
    for t in ctl.ticks:
        c = t.get("sent")
        if c and t["where"][0] == "self_place" and any(c.get(k) for k in ("vx", "vy", "vtheta")):
            assert (c["vx"], c["vy"]) in ((sp.PRESS_VX, 0.0), (0.0, 0.0)) and abs(c["vtheta"]) in (0.0, sp.PRESS_VTH)
            assert not (c["vx"] and c["vtheta"]) and all(abs(c["head"][k] - home[k]) < 1e-6 for k in home)


def test_self_place_runs_the_n0r_rows_and_reaches_the_same_verdict():
    duck = duck_with_ball(standstill_steps)
    ctl = make_self(duck, list(rsm.MOVES))
    res = ctl.run()
    assert res["aborted"] is None, (res["aborted"], ctl.lines[-6:])
    assert not ctl.asks and len(res["reps"]) == 21
    plain = make(duck_with_ball(standstill_steps)).run()
    assert res["verdict"]["overall"] == plain["verdict"]["overall"]
    assert res["verdict"]["slow_still"] == plain["verdict"]["slow_still"]


def test_self_place_faces_a_ball_off_to_the_side_and_walks_up_to_a_far_one():
    duck = ResponseDuck((0.33, 0.12), creeping_turner)
    ctl = make_self(duck, only("slow_fwd"))
    ctl.ball = None
    b = None
    ctl.result = {}
    ctl.toe = sp.TOE_X
    ctl.head = dict(rsm.ap.DEFAULT_HEAD)
    ctl.ball = ctl.find(0.33, 0.12)
    assert ctl.ball is not None
    b = ctl.place(rsm.BALL_NEAR_X, "test")
    lo, hi = ctl.zone_x(rsm.BALL_NEAR_X)
    assert lo <= b["x"] <= hi and abs(b["y"]) <= rsm.ZONE_Y
    assert [p["kind"] for p in ctl.placing][0] == "face" and "forward" in [p["kind"] for p in ctl.placing]


def test_self_place_stops_when_the_ball_is_lost():
    duck = ResponseDuck((rsm.BALL_FAR_X, 0.0), creeping_turner, hide_after_move=True)
    ctl = make_self(duck, [m for m in rsm.PRESS_MOVES if m.name == "press10h"])
    res = ctl.run()
    assert res["aborted"] and "看不到球" in res["aborted"]
    last = [t["sent"] for t in ctl.ticks if t.get("sent")][-1]
    assert not any(last.get(k) for k in ("vx", "vy", "vtheta"))   # the stop was written
