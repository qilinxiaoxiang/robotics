"""Acceptance tests for ducklog (run: ~/.venvs/microduck-dyn/bin/python -m pytest -q test_ducklog.py)."""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ducklog as D  # noqa: E402

LOGS = os.path.join(D.BW, "michael-compare-20261124", "logs-evening")
L1701 = os.path.join(LOGS, "duck_wired_log_steprcn030-1124-170111.jsonl")
L1718 = os.path.join(LOGS, "duck_wired_log_app1124-171856.jsonl")
Y4 = os.path.join(D.BW, "walk-supplement-20261124", "y4-out", "bw-y4-aws-3", "y4_replay.json")


def test_roll_pct_matches_compare():
    rng = np.random.default_rng(0)
    t = np.cumsum(rng.uniform(0.015, 0.03, 600))
    z = rng.normal(size=600)
    assert np.allclose(D.roll_pct(t, z), D.C.roll_pct(t, z), atol=1e-12)


@pytest.mark.skipif(not (os.path.exists(L1701) and os.path.exists(Y4)), reason="17:01 log or y4_replay.json not here")
def test_presses_zero_after_release_matches_y4():
    robot = json.load(open(Y4))["cells"]["1701_s1"]["robot_zero_after_release"]
    ours = [x["zero_after"] for x in D.press_records(D.load(L1701)) if "zero_after" in x]
    assert len(ours) == len(robot)
    for a, b in zip(ours, robot):
        assert abs(a["dur_s"] - b["dur_s"]) <= 0.011
        assert abs(a["jumps_s"] - b["jumps_s"]) <= 0.011
        assert abs(a["swings_per_s_foot"] - b["swings_per_s_foot"]) <= 0.011


@pytest.mark.skipif(not os.path.exists(L1718), reason="17:18 log not here")
def test_falls_1718():
    F = D.fall_list(D.load(L1718))
    assert [round(x["log_s"], 0) for x in F] == [76, 89, 135, 351]
    for x, t, rel in zip(F, (75.7, 89.0, 134.6, 350.6), (0.22, 0.88, 5.42, 3.89)):
        assert abs(x["log_s"] - t) < 0.1
        assert abs(x["release_s_before"] - rel) <= 0.011
    assert F[0]["verdict"] == "already tipping at the release"
    assert abs(F[0]["at_release"]["pitch"] - 11.5) < 0.5
    assert [x["verdict"] for x in F[1:]] == ["released first"] * 3
