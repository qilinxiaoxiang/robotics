"""seepick --handback-early (EarlyHandback, HB_*) and the pick-test driver lease (pick_lease.PickLease).

Hand-back: SeePick.p_pick on a scripted brain (FakeBrain: 50 Hz rows, the pick on its 4 s phase clock, the clock hand-back
at phase 0.9, an early walk command taking effect 0.1 s after it is written), then a replay of the 19 seeing picks of
robot 2026-11-28 (analysis-1128/handback_early_rows.json). With the flag off the commands are compared byte for byte
with the committed seepick.py (git show HEAD:...).
Lease: against duck-command.py's own lease_refusal / holder / is_stop, loaded from its source.

    ../../../microduck_rl/.venv/bin/python -m pytest -q test_handback_early.py
"""
import importlib.util
import json
import math
import os
import signal
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pick_lease  # noqa: E402
import seepick as sp  # noqa: E402
from test_approach import KIN  # noqa: E402

PY = sys.executable
REPO = os.path.normpath(os.path.join(HERE, "..", "..", "..", ".."))
ROWS = os.path.join(HERE, "..", "..", "..", "extensions", "battery-walk-20261122", "near-ball-20261128", "robot-20261128",
                    "analysis-1128", "handback_early_rows.json")
DUCK_COMMAND = os.path.join(HERE, "..", "..", "..", "microduck-simulator", "desktop", "duck-command.py")
LAT_S = 0.1          # an early walk command reaches the brain this long after it is written
CLOCK_S = 3.6        # phase 0.9 x 4 s
RISE_END_S = 2.1


def gb_of(pitch_deg):
    p = math.radians(pitch_deg)
    return [math.sin(p), 0.0, -math.cos(p)]


class FakeBrain:
    """trunk(dt) -> (pitch deg, pitch rate deg/s) after RISE_END_S; jaw "empty" (-1.2 deg after the beaks meet), "hold"
    (9.6 deg) or "always_empty" (-1.2 deg from the start, the worst case for the rise check); bow False: no bite bow."""

    def __init__(self, trunk, jaw="empty", bow=True):
        self.trunk, self.jaw, self.bow = trunk, jaw, bow
        self.t, self.mode, self.sent, self.switch_at = 0.0, "seepick", [], None

    def send(self, cmd):
        self.sent.append((round(self.t, 3), json.loads(json.dumps(cmd))))
        if cmd.get("mode") == "walk" and self.mode == "seepick" and self.switch_at is None:
            self.switch_at = self.t + LAT_S

    def pose(self, dt):
        if dt < 1.0:
            return 1.0, 0.0
        if dt < 1.8:
            return (45.0 if self.bow else 20.0), 0.0
        if dt < RISE_END_S:
            return (45.0 if self.bow else 20.0) - 117.0 * (dt - 1.8), -117.0
        return self.trunk(dt)

    def jaw_deg(self, dt):
        if self.jaw == "always_empty":
            return -1.2
        if dt < 1.36:
            return 2.0 + 18.0 * min(1.0, dt / 0.4)
        return 9.6 if self.jaw == "hold" else -1.2

    def state(self):
        t = math.floor(self.t * 50 + 1e-9) / 50   # the newest 50 Hz brain row
        if self.mode == "seepick" and (t >= CLOCK_S or (self.switch_at is not None and t >= self.switch_at)):
            self.mode = "walk"
        pitch, rate = self.pose(t)
        return dict(t=t, mode=self.mode, gb=gb_of(pitch), gyro=[0.0, math.radians(rate), 0.0], q={},
                    jaw_deg=self.jaw_deg(t), jaw_holding=self.jaw == "hold" and t > 1.6,
                    sp_phase=None if self.mode != "seepick" else round(min(0.9, t / 4.0), 4))


def make_pk(brain, mod=sp, **kw):
    pk = mod.SeePick(KIN, lambda: None, brain.state, lambda t: brain.state(), brain.send, lambda f, accept=None: None,
                     make_approach=None, now=lambda: brain.t, log=lambda s: None, **kw)
    pk.obj = dict(x=0.087, y=0.0, size=0.012, t=0.0)
    pk.attempts.append(dict(try_n=1))
    pk.send_fn(pk.pick_cmd())
    pk.cmd_t = 0.0
    pk.enter("pick", "test")
    return pk


def run_pick(brain, mod=sp, until=7.0, **kw):
    pk = make_pk(brain, mod, **kw)
    while pk.phase == "pick" and brain.t < until:
        pk.p_pick(brain.state(), brain.t)
        brain.t = round(brain.t + 0.05, 3)
    return pk


def early(brain):
    return [(t, c) for t, c in brain.sent if c.get("mode") == "walk"]


QUIET = lambda dt: (12.0, 0.0)  # noqa: E731
PITCHED = lambda dt: (18.0, 0.0)  # noqa: E731
MOVING = lambda dt: (12.0, 90.0 if int(dt * 50) % 2 else -90.0)  # noqa: E731


# --- the rule --------------------------------------------------------------------------------------------------------
def test_fires_on_an_empty_jaw_with_a_quiet_trunk_after_the_rise():
    b = FakeBrain(QUIET)
    pk = run_pick(b, handback_early=True)
    w = early(b)
    assert len(w) == 1, b.sent
    t, cmd = w[0]
    assert RISE_END_S <= t <= RISE_END_S + 0.2, t
    assert cmd == {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0, "head": sp.HB_HEAD}
    assert sp.HB_HEAD == {"neck_pitch": 0.3497, "head_pitch": 0.3497, "head_yaw": 0.0}   # the walk default head
    assert pk.phase == "verify"
    assert not any(c.get("mode") == "seepick" for tt, c in b.sent if tt > t)   # no pick command after it


def test_does_not_fire_on_a_hold():
    b = FakeBrain(QUIET, jaw="hold")
    pk = run_pick(b, handback_early=True)
    assert not early(b) and pk.phase == "verify"   # the brain's clock handed back


@pytest.mark.parametrize("trunk", [PITCHED, MOVING], ids=["pitched", "moving"])
def test_does_not_fire_while_pitched_or_moving(trunk):
    b = FakeBrain(trunk)
    pk = run_pick(b, handback_early=True)
    assert not early(b) and pk.phase == "verify"


def test_never_fires_before_the_rise_is_over():
    b = FakeBrain(QUIET, jaw="always_empty")   # an empty reading and a level trunk before the bow
    run_pick(b, handback_early=True)
    t = early(b)[0][0]
    assert t >= RISE_END_S, t
    b = FakeBrain(QUIET, jaw="always_empty", bow=False)   # no bow seen at all: the clock decides
    run_pick(b, handback_early=True)
    assert not early(b)


def test_falls_back_to_the_clock():
    b = FakeBrain(lambda dt: (16.0, 5.0))
    pk = run_pick(b, handback_early=True)
    assert not early(b)
    assert pk.phase == "verify" and b.mode == "walk"


def test_the_jaw_command_is_untouched():
    for jaw in ("empty", "hold"):
        b = FakeBrain(QUIET, jaw=jaw)
        run_pick(b, handback_early=True)
        assert not any(k in c for t, c in b.sent for k in ("jaw", "jaw_mark", "jaw_torque")), b.sent


def head_module(tmp_path):
    src = subprocess.run(["git", "-C", REPO, "show", "HEAD:microduck-sim/guide/firmware/mac/seepick.py"],
                         capture_output=True, text=True, check=True).stdout
    p = tmp_path / "seepick_head.py"
    p.write_text(src)
    spec = importlib.util.spec_from_file_location("seepick_head", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize("trunk,jaw", [(QUIET, "empty"), (QUIET, "hold"), (PITCHED, "empty"), (MOVING, "empty")])
def test_flag_off_writes_the_same_bytes_as_the_committed_seepick(tmp_path, trunk, jaw):
    old = head_module(tmp_path)
    a, b = FakeBrain(trunk, jaw), FakeBrain(trunk, jaw)
    run_pick(a, mod=old)
    run_pick(b)
    assert json.dumps(a.sent) == json.dumps(b.sent)


def test_flag_off_full_run_is_the_same_as_the_committed_seepick(tmp_path, monkeypatch):
    import approach as apc
    from test_seepick import PickDuck
    old = head_module(tmp_path)
    for mod in (old, sp):   # the head-lowering ramp (HEAD_LOWER_RATE) is another change: off in both for this comparison
        if hasattr(mod, "HEAD_LOWER_RATE"):
            monkeypatch.setattr(mod, "HEAD_LOWER_RATE", float("inf"))
    out = []
    for mod in (old, sp):
        duck = PickDuck((0.6, 0.05), ["miss", "hold"])
        ctl = mod.SeePick(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(), duck.send, duck.detect,
                          make_approach=lambda: apc.Approach(KIN, lambda: duck.frame, duck.state, lambda t: duck.state(),
                                                             duck.send, duck.detect, now=lambda: duck.t, log=lambda s: None),
                          now=lambda: duck.t, log=lambda s: None)
        while ctl.phase not in ("done", "failed") and duck.t < 120.0:
            ctl.step()
            duck.advance()
        out.append(json.dumps(duck.sent, default=float))
    assert out[0] == out[1]


# --- replay of the 19 recorded picks -----------------------------------------------------------------------------------
def replay(p):
    """Client at 20 Hz over the recorded rows until it writes the early hand-back (rows after it are counterfactual)."""
    rows = p["rows"]
    t0 = p["t0"]
    t, k, sent = t0, 0, []
    pk = sp.SeePick(KIN, lambda: None, lambda: None, lambda t: None, sent.append, lambda f, accept=None: None,
                    make_approach=None, now=lambda: t, log=lambda s: None, handback_early=True)
    pk.obj, pk.cmd_t = dict(x=0.087, y=0.0, size=0.012, t=t0), t0
    pk.attempts.append(dict(try_n=1))
    pk.enter("pick", "replay")
    while k + 1 < len(rows):
        t += 0.05
        while k + 1 < len(rows) and rows[k + 1]["t"] <= t:
            k += 1
        r = rows[k]
        pk.p_pick(dict(r, q={}), t)
        if pk.hb_sent:
            return t - t0, r
        if r["mode"] != "seepick":
            return None, r
    return None, rows[-1]


@pytest.mark.skipif(not os.path.exists(ROWS), reason="analysis-1128/handback_early_rows.json not present")
def test_replay_fires_before_every_second_bow_and_never_on_a_hold():
    picks = json.load(open(ROWS))["picks"]
    assert len(picks) == 19
    fired = []
    for p in picks:
        t, r = replay(p)
        if p["hold"]:
            assert t is None, (p["stamp"], t)
            continue
        if t is not None:
            assert t >= p["rise_s"], (p["stamp"], t, p["rise_s"])
            assert sp.duck_posture.classify(r["gb"])[1]["pitch_deg"] <= sp.HB_PITCH_DEG
            fired.append(p["stamp"])
        if p["rebow_s"] is not None and not p["held_once"]:   # an empty bite that bowed again
            assert t is not None and t + LAT_S < p["rebow_s"], (p["stamp"], t, p["rebow_s"])
    assert len(fired) >= 14


# --- the lease -----------------------------------------------------------------------------------------------------------
def duck_command(cmd_path):
    """duck-command.py's functions with PATH = cmd_path (its source minus the final main() call)."""
    src = open(DUCK_COMMAND).read()
    assert src.rstrip().endswith("main()")
    ns = {"__name__": "duck_command"}
    argv = sys.argv
    sys.argv = ["duck-command.py", f"cmd={cmd_path}"]
    try:
        exec(compile(src.rstrip()[:-len("main()")], DUCK_COMMAND, "exec"), ns)
    finally:
        sys.argv = argv
    return ns


PAGE = {"id": "guest-8hcv", "name": "guest-8hcv"}


def page(cmd, **kw):
    return dict(op="set", cmd=cmd, client=PAGE, **kw)


def test_the_lease_is_taken_before_the_first_command(tmp_path):
    cmd = str(tmp_path / "duck_cmd.json")
    dc = duck_command(cmd)
    lease = pick_lease.PickLease(cmd, log=lambda s: None)
    seen = []
    send = lease.guard(lambda c: seen.append((c, (dc["holder"]() or {}).get("id"))))
    send({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0})
    assert seen[0][1] == "pick-test"


def test_a_page_stand_is_refused_while_the_test_holds_the_lease(tmp_path):
    cmd = str(tmp_path / "duck_cmd.json")
    dc = duck_command(cmd)
    with pick_lease.PickLease(cmd, log=lambda s: None):
        r = dc["lease_refusal"](page({"mode": "stand"}))
        assert r and r["busy"] and r["driver"]["name"] == "pick-test"
        assert dc["lease_refusal"](page({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}))["busy"]  # unmarked = stand
        assert dc["lease_refusal"](dict(op="supply", supply="bench", client=PAGE))["busy"]


@pytest.mark.parametrize("stop", [dict(cmd={"mode": "monitor"}), dict(cmd={"mode": "off"}),
                                  dict(cmd={"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}, stop=True)],
                         ids=["stop", "torque_off", "zero_walk_stop"])
def test_stop_and_torque_off_still_pass_and_the_test_then_stops_writing(tmp_path, stop):
    cmd = str(tmp_path / "duck_cmd.json")
    dc = duck_command(cmd)
    out = []
    with pick_lease.PickLease(cmd, log=lambda s: None) as lease:
        send = lease.guard(out.append)
        send({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0})
        assert dc["lease_refusal"](dict(op="set", client=PAGE, **stop)) is None   # passes, the page now holds it
        lease.last_renew = -1e9
        with pytest.raises(pick_lease.LeaseLost):
            send({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0})
    assert len(out) == 1
    assert dc["holder"]()["id"] == PAGE["id"]   # the release leaves the page's record


def test_a_page_take_over_ends_the_test_writes(tmp_path):
    cmd = str(tmp_path / "duck_cmd.json")
    dc = duck_command(cmd)
    with pick_lease.PickLease(cmd, log=lambda s: None) as lease:
        assert dc["lease_refusal"](dict(op="take", client=PAGE)) is None
        assert not lease.renew() and lease.lost == PAGE["name"]
    assert dc["holder"]()["id"] == PAGE["id"]


def test_the_lease_is_renewed_while_running(tmp_path, monkeypatch):
    cmd = str(tmp_path / "duck_cmd.json")
    dc = duck_command(cmd)
    with pick_lease.PickLease(cmd, renew_s=0.05, log=lambda s: None):
        a = dc["holder"]()["last"]
        time.sleep(0.3)   # nothing sent: the thread renews (pick_map waiting in input())
        b = dc["holder"]()["last"]
        assert b > a
    monkeypatch.setattr(pick_lease, "SEND_RENEW_S", 0.0)
    lease = pick_lease.PickLease(cmd, log=lambda s: None)
    send = lease.guard(lambda c: None)
    send({})
    a = dc["holder"]()["last"]
    time.sleep(0.01)
    send({})
    assert dc["holder"]()["last"] > a
    lease.release()


def test_the_lease_is_released_on_a_normal_end_and_on_an_error(tmp_path):
    cmd = str(tmp_path / "duck_cmd.json")
    dc = duck_command(cmd)
    with pick_lease.PickLease(cmd, log=lambda s: None):
        assert dc["holder"]()["id"] == "pick-test"
    assert dc["holder"]() is None and not os.path.exists(cmd + ".driver")
    with pytest.raises(ValueError):
        with pick_lease.PickLease(cmd, log=lambda s: None):
            raise ValueError("a fault in the run")
    assert not os.path.exists(cmd + ".driver")


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT, signal.SIGHUP], ids=["SIGTERM", "Ctrl-C", "SIGHUP"])
def test_the_lease_is_released_on_a_signal(tmp_path, sig):
    cmd = str(tmp_path / "duck_cmd.json")
    script = ("import sys, time; sys.path.insert(0, %r); import pick_lease\n"
              "with pick_lease.PickLease(%r, log=lambda s: None):\n"
              "    print('held', flush=True)\n"
              "    time.sleep(30)\n") % (HERE, cmd)
    p = subprocess.Popen([PY, "-c", script], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    assert p.stdout.readline().strip() == "held"
    assert os.path.exists(cmd + ".driver")
    p.send_signal(sig)
    p.wait(timeout=10)
    assert not os.path.exists(cmd + ".driver"), p.stderr.read()
