"""python3 -m pytest test_motion_blocks.py -q : timeline builder, bend/sit verdicts on fabricated brain-log rows, the sit
option check, and read_current_limit's packets and report (no robot)."""
import importlib
import json
import math
import os
import struct
import sys
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import motion_blocks as mb  # noqa: E402
import read_current_limit as rcl  # noqa: E402

PI = os.path.abspath(os.path.join(HERE, "..", "..", "..", "guide", "firmware", "pi"))


# ------------------------------------------------------------------ timeline
def test_bend_timeline():
    tl = mb.bend_timeline()
    assert [s["t"] for s in tl["steps"]] == [0.0, 5.0, 10.6]
    assert [s["cmd"].get("mode") for s in tl["steps"]] == ["walk", "groundpick", "groundpick"]
    assert [s["cmd"].get("phase") for s in tl["steps"][1:]] == [0.4, 1.0]
    assert tl["end_s"] == 20.0
    assert all(s["cmd"].get("mode") != "stand" for s in tl["steps"])


def test_sit_timeline():
    tl = mb.sit_timeline()
    assert [(s["t"], s["cmd"]["mode"]) for s in tl["steps"]] == [(0.0, "walk"), (4.0, "sit"), (12.0, "walk")]
    assert tl["steps"][2]["cmd"] == mb.ZERO and tl["end_s"] == 24.0
    with pytest.raises(ValueError):
        mb.sit_timeline(sit_at=12, up_at=4)


def test_bend_timeline_order_checked():
    with pytest.raises(ValueError):
        mb.bend_timeline(end_s=8.0)


# ------------------------------------------------------------------ verdicts
def run(block, case):
    R, t0 = mb.fake_rows(block, case)
    return mb.verdict(block, R, t0, mb.timeline(block))


def test_bend_complete():
    v = run("bend", "complete")
    assert v["complete"] and v["went_down"] and v["came_back"] and v["stood_5s"]
    assert not v["fall"] and not v["brain_stop"] and v["max_action"] == 1.6


def test_bend_fell():
    v = run("bend", "fell")
    assert v["fall"] and not v["complete"] and v["t_fall"] is not None


def test_bend_brain_stop():
    v = run("bend", "brain_stop")
    assert v["brain_stop"] and v["stop_mode"] == "monitor" and not v["complete"] and not v["fall"]


def test_bend_never_rose():
    v = run("bend", "never_rose")
    assert v["went_down"] and not v["came_back"] and not v["complete"]


def test_sit_complete():
    v = run("sit", "complete")
    assert v["complete"] and v["seated"] and v["rose"] and v["stood_5s"] and v["seated_s"] > 4
    assert v["peak_tilt"] > 30 and not v["fall"]      # the 37 deg sway is not a fall in sit mode


def test_sit_fell():
    v = run("sit", "fell")
    assert v["fall"] and not v["complete"]


def test_sit_brain_stop():
    v = run("sit", "brain_stop")
    assert v["brain_stop"] and not v["complete"] and not v["seated"]


def test_sit_never_sat():
    v = run("sit", "never_sat")
    assert not v["seated"] and not v["complete"] and not v["fall"] and not v["brain_stop"]


def test_sit_sat_never_rose():
    v = run("sit", "never_rose")
    assert v["seated"] and not v["rose"] and not v["complete"]


def test_sit_stalled_is_not_seated():
    R, t0 = mb.fake_rows("sit", "complete")
    R = [dict(r, sit_stalled=True) if r["sit_phase"] == "seated" else r for r in R]
    v = mb.verdict_sit(R, t0, mb.sit_timeline())
    assert v["stalled"] and not v["seated"] and not v["complete"]


def test_walk_tilt_over_30_is_fall():
    R, t0 = mb.fake_rows("bend", "complete")
    a = math.radians(35)
    R = [dict(r, tilt=35.0, gb=[math.sin(a), 0, -math.cos(a)]) if r["mode"] == "walk" and r["t"] - t0 > 15 else r
         for r in R]
    v = mb.verdict_bend(R, t0, mb.bend_timeline())
    assert v["fall"] and not v["complete"]


def test_motion_row_reads_brain_fields():
    r = mb.motion_row({"q": [0] * 14, "t": 5.0, "gb": [0.07, 0.0, -0.997], "mode": "sit", "cmd": {"mode": "sit"},
                       "sit_phase": "seated", "sit_stalled": False, "action": [0.1, -4.0], "loop_ms": 21.0})
    assert r["sit_phase"] == "seated" and r["amax"] == 4.0 and r["key"] == (0.0, 0.0, 0.0)
    assert 3.5 < r["pitch"] < 4.5 and 3.5 < r["tilt"] < 4.5


def test_summary_line():
    res = [run("sit", c) for c in mb.CASES]
    assert mb.summary_line(res) == "5 attempts, 1 complete, 1 falls, 1 brain stops"


# ------------------------------------------------------------------ sit options
ARGV = ["/home/radxa/.venvs/duck-policy/bin/python", "walk_wired.py", "--port", "/dev/ttyAS2"]


def test_sit_options_widened_without_file():
    assert mb.sit_option_check(ARGV + ["--hard-max-action", "4.5", "--max-tilt-sit", "45"], None)[0]
    assert mb.sit_option_check(ARGV + ["--hard-max-action-sit", "4.5", "--max-tilt-sit", "45"], None)[0]


def test_sit_options_default_refused():
    assert not mb.sit_option_check(ARGV, None)[0]
    assert not mb.sit_option_check(ARGV + ["--max-tilt-sit", "45"], None)[0]
    assert mb.sit_option_check(ARGV, None, allow_default=True)[0]


def test_sit_options_from_brain_args():
    ba = "--hard-max-action 4.5 --max-tilt-sit 45\n"
    assert mb.sit_option_check(ARGV + ["--hard-max-action", "4.5", "--max-tilt-sit", "45.0"], ba)[0]
    ok, msg = mb.sit_option_check(ARGV + ["--max-tilt-sit", "45"], ba)
    assert not ok and "--hard-max-action" in msg


# ------------------------------------------------------------------ --enter-walk
SIDE = [0.0, -0.94, -0.34]     # lying on its side, about 70 deg
UP = [0.0, 0.0, -1.0]


class FakeLink:
    """Answers hello / tail / zero / brainout like a7z_agent.py. mode_after_zero: the mode the brain log reports once
    the zero command has been written (None: it stays in the starting mode)."""

    def __init__(self, mode, gb, cmd=None, mode_after_zero="walk"):
        self.mode, self.gb, self.cmd = mode, gb, cmd or {"mode": mode}
        self.mode_after_zero = mode_after_zero
        self.calls = []
        self.t = 100.0

    def call(self, op, **kw):
        self.calls.append((op, kw))
        if op == "hello":
            return dict(brain=dict(argv=ARGV + ["--hard-max-action", "4.5", "--max-tilt-sit", "45"], models="m"),
                        models="/home/radxa/models-bw-k1-skills", slots=dict(groundpick61="ab", sitstand61="cd"),
                        lease=None, brain_args=None), None
        if op == "zero":
            if self.mode_after_zero:
                self.mode, self.gb, self.cmd = self.mode_after_zero, UP, dict(kw["cmd"])
            return dict(t_write=self.t), None
        if op == "brainout":
            return {}, b"started\n"
        if op == "tail":
            self.t += 0.25
            row = json.dumps({"q": [0.0] * 14, "t": self.t, "gb": self.gb, "mode": self.mode, "cmd": self.cmd})
            return {"len": 0}, (row + "\n").encode()
        raise AssertionError(op)

    def zeros(self):
        return [kw for op, kw in self.calls if op == "zero"]


def args_for(block="bend"):
    return types.SimpleNamespace(block=block, policy="bw-k1-skills", sit_default_guards=False, enter_walk=True)


@pytest.fixture(autouse=False)
def no_sleep(monkeypatch):
    monkeypatch.setattr(mb.time, "sleep", lambda s: None)


def test_enter_walk_already_walking_sends_nothing(no_sleep):
    link = FakeLink("walk", UP, cmd=dict(mb.ZERO))
    h = mb.prepare(link, args_for())
    assert link.zeros() == [] and h["models"].endswith("bw-k1-skills")
    assert all(op != "put" for op, _ in link.calls)


def test_enter_walk_monitor_upright_sends_once_then_preflight(no_sleep, capsys):
    link = FakeLink("monitor", UP)
    mb.prepare(link, args_for("sit"))
    assert link.zeros() == [dict(cmd=mb.ZERO)]
    assert link.calls[-1][0] == "tail" and ("brainout", {}) in link.calls   # preflight ran after the switch
    out = capsys.readouterr().out
    assert "   3\n   2\n   1\n" in out and "它在走路模式零速站着" in out


def test_enter_walk_monitor_tilted_refuses(no_sleep):
    link = FakeLink("monitor", SIDE)
    with pytest.raises(SystemExit) as e:
        mb.prepare(link, args_for())
    assert "扶正" in str(e.value) and link.zeros() == []
    assert all(op in ("hello", "tail") for op, _ in link.calls)


def test_enter_walk_never_reports_walk_refuses(no_sleep):
    link = FakeLink("monitor", UP, mode_after_zero=None)
    with pytest.raises(SystemExit) as e:
        mb.prepare(link, args_for())
    assert "5 秒内大脑没有报走路模式" in str(e.value) and len(link.zeros()) == 1
    assert ("brainout", {}) not in link.calls       # preflight never ran


def test_enter_walk_off_keeps_old_behaviour(no_sleep):
    a = args_for()
    a.enter_walk = False
    with pytest.raises(SystemExit) as e:
        mb.prepare(FakeLink("monitor", UP), a)
    assert "先让它在走路模式零速站稳" in str(e.value)


# ------------------------------------------------------------------ register reader
def test_packet_matches_check_voltage_limit():
    if "serial" not in sys.modules:
        try:
            importlib.import_module("serial")
        except ImportError:
            stub = types.ModuleType("serial")   # check_voltage_limit annotates with serial.Serial at def time
            stub.Serial, stub.SerialException = object, OSError
            sys.modules["serial"] = stub
    sys.path.insert(0, PI)
    cvl = importlib.import_module("check_voltage_limit")
    for i in range(1, 15):
        assert rcl.read_packet(i) == cvl.read_packet(i)
    assert cvl.START <= rcl.ADDR_CURRENT_LIMIT < cvl.START + cvl.LENGTH - 1


def test_current_limit_offset_and_report():
    data = bytearray(rcl.LENGTH)
    struct.pack_into("<H", data, rcl.ADDR_CURRENT_LIMIT - rcl.START, 1750)
    assert rcl.current_limit(bytes(data)) == 1750
    lines, code = rcl.report({i: 1750 for i in rcl.ROLES})
    assert code == 0 and lines[-1].endswith("yes") and "1.750 A" in lines[1]
    lines, code = rcl.report({**{i: 1750 for i in rcl.ROLES}, 3: 1470, 9: None})
    assert code == 1 and any("minimum 1470" in l and l.endswith("no") for l in lines)


def test_reader_sends_no_write():
    for i in rcl.ROLES:
        assert rcl.read_packet(i)[7] == rcl.INST_READ
