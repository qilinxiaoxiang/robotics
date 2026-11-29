"""handover (R15): a tug opens the jaw and closes it again; no tug holds through the timeout; a servo read drop is not a
tug; the app's Stop ends it with the jaw closed.  python3 -m pytest test_handover.py"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import handover as ho  # noqa: E402

DT = 0.02
STAND = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0, "head": {"head_pitch": 0.2, "head_yaw": 0.1}}
SEAT = 9.8   # deg, a held ball (11-28 robot log: 9.6 to 11.0)


class Duck:
    """Brain rows at 50 Hz from jaw(t) -> (deg or None, holding); the brain takes the file's jaw key next tick."""

    def __init__(self, jaw, cmd=STAND, mode="walk"):
        self.t, self.jaw_fn, self.mode = 1000.0, jaw, mode
        self.file = dict(cmd) if cmd is not None else None
        self.jaw_goal = "grip"
        self.writes, self.pending = [], []

    def now(self):
        return self.t

    def send(self, cmd):
        self.file = dict(cmd)
        self.writes.append(dict(cmd))

    def read_cmd(self):
        return None if self.file is None else dict(self.file)

    def rows(self):
        self.t += DT
        if self.file and "jaw" in self.file:
            self.jaw_goal = self.file["jaw"]
        deg, holding = self.jaw_fn(self.t - 1000.0, self.jaw_goal)
        return [dict(t=self.t, mode=self.mode, torque=True, jaw_deg=deg, jaw_tick=None, jaw_cur_ma=-110,
                     jaw_goal=self.jaw_goal, jaw_holding=holding and self.jaw_goal == "grip", cmd=self.file)]


def run(duck, max_s=5.0, open_s=1.0, until_s=30.0, hook=None):
    ctl = ho.HandOver(duck.rows, duck.send, duck.read_cmd, now=duck.now, log=lambda s: None, max_s=max_s,
                      open_s=open_s)
    while ctl.phase != "done" and duck.t - 1000.0 < until_s:
        if hook:
            hook(duck, ctl)
        ctl.step()
    return ctl


def held(t, goal):
    return SEAT + (0.1 if int(t * 50) % 7 == 0 else 0.0), True


def pulled_at(t_pull):
    def jaw(t, goal):
        if goal == "open":
            return 20.0, False
        if goal == ho.REST_DEG:
            return 2.0, False
        if t < t_pull:
            return held(t, goal)
        return max(-1.3, SEAT - (t - t_pull) * 75.0), False   # the ball slides out: closed stop in ~0.15 s
    return jaw


def test_tug_opens_waits_and_closes():
    d = Duck(pulled_at(2.0))
    ctl = run(d)
    r = ctl.result
    assert r["ok"] and r["reason"] == "taken", r
    assert abs(r["baseline_deg"] - SEAT) < 0.2
    assert [w["jaw"] for w in d.writes] == ["open", ho.REST_DEG]
    assert 2.0 <= r["tug"]["t"] - 1000.0 <= 2.1          # within 3 ticks of the pull
    for w in d.writes:                                    # the stand and its head pose are kept, only the jaw added
        assert {k: v for k, v in w.items() if k != "jaw"} == STAND


def test_pry_open_counts_too():
    def jaw(t, goal):
        if goal != "grip":
            return 20.0, False
        return (SEAT if t < 2.0 else SEAT + 3.0), t < 2.0
    d = Duck(jaw)
    assert run(d).result["reason"] == "taken"


def test_no_tug_holds_through_timeout_without_writing():
    d = Duck(held)
    ctl = run(d, max_s=5.0)
    assert ctl.result["reason"] == "timeout_holding" and not ctl.result["ok"]
    assert d.writes == [] and d.jaw_goal == "grip"        # never drops on its own


def test_read_drops_are_not_a_tug():
    # a missed ID15 read repeats the old tick (walk_wired keeps last_tick); a row without a jaw reading, and a single
    # odd row, must not open the jaw
    def jaw(t, goal):
        k = int(round(t / DT)) % 40
        if k in (5, 6, 7, 8, 9, 30):
            return None, True            # no reading (a run of five, as after a stalled read, and single ones)
        if k == 15:
            return SEAT + 4.0, True      # one odd row
        if k in (24, 25):
            return SEAT - 3.0, True      # two odd rows in a row, still under TUG_ROWS
        return SEAT, True
    d = Duck(jaw)
    ctl = run(d, max_s=5.0)
    assert ctl.result["reason"] == "timeout_holding" and d.writes == []


def test_app_stop_before_tug_keeps_ball_closed():
    stop = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}

    def hook(duck, ctl):
        if abs(duck.t - 1002.0) < DT / 2:
            duck.file = dict(stop)
    d = Duck(held)
    ctl = run(d, hook=hook)
    assert ctl.result["reason"] == "stopped"
    assert d.writes == [] and d.jaw_goal == "grip" and d.file == stop


def test_app_stop_while_open_closes_jaw_and_keeps_stop_motion():
    stop = {"mode": "stand"}

    def hook(duck, ctl):
        if ctl.phase == "open" and "jaw" in (duck.file or {}) and duck.file.get("mode") == "walk":
            duck.file = dict(stop)
    d = Duck(pulled_at(2.0))
    ctl = run(d, open_s=2.0, hook=hook)
    assert ctl.result["reason"] == "stopped" and ctl.result["closed_after_open"]
    assert d.writes[-1] == {"mode": "stand", "jaw": ho.REST_DEG}


def test_interrupt_while_open_closes_jaw():
    d = Duck(pulled_at(1.0))
    ctl = ho.HandOver(d.rows, d.send, d.read_cmd, now=d.now, log=lambda s: None, max_s=5, open_s=3)
    while ctl.phase != "open":
        ctl.step()
    ctl._end(False, "interrupted")
    assert d.writes[-1]["jaw"] == ho.REST_DEG


def test_no_ball_writes_nothing():
    d = Duck(lambda t, g: (-1.3, False))
    ctl = run(d)
    assert ctl.result["reason"] == "no_ball" and d.writes == []


def test_brain_leaving_walk_ends_without_opening():
    d = Duck(held)

    def hook(duck, ctl):
        if duck.t - 1000.0 > 1.5:
            duck.mode = "stand"
    ctl = run(d, hook=hook)
    assert ctl.result["reason"].startswith("brain left walk") and d.writes == []


def test_walking_command_refused():
    d = Duck(held, cmd={"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0})
    assert run(d).result["reason"] == "not standing" and d.writes == []
