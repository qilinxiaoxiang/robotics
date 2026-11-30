"""Delayed camera polls must integrate the same brain history as an individual poll per tick."""
from collections import deque

import numpy as np

import approach as ap


def test_fusion_prediction_is_independent_of_camera_poll_rate():
    rows = [
        dict(t=i * 0.02, yaw=i * 0.005, ok=i != 9, q={}, gb=(0.0, 0.0, -1.0),
             gyro=(0.0, 0.0, 0.25), cmd={"vx": 0.25 if 4 <= i < 12 else 0.0},
             acc=(0, (-1)**i * 0.2, 9.8), quat_raw=(1.0, 0.0, 0.0, 0.0))
        for i in range(16)
    ]
    tail = ap.LogTail.__new__(ap.LogTail)
    tail.rows = deque(rows)  # includes future ticks relative to an intermediate poll
    def tracker(history):
        app = ap.Approach(None, None, None, None, None, None, fusion=True, states_since=history)
        app.fusion_predict(rows[0])
        app.est = (0.34, 0.02)
        return app

    reference, batched = tracker(None), tracker(tail.since)
    for row in rows[1:]:
        if row["ok"]:
            reference.fusion_predict(row)
    for i in (6, 6, 12, 15):
        batched.fusion_predict(rows[i])

    assert [s[0] for s in batched.bf.hist] == [s[0] for s in reference.bf.hist]
    np.testing.assert_allclose(batched.bf.m, reference.bf.m)
    np.testing.assert_allclose(batched.bf.P, reference.bf.P)
    assert batched.walked == reference.walked


def test_cached_sole_centres_and_heights_match_full_vertex_transforms():
    from ball_fusion import LegOdometry
    from duck_kin import DuckKin
    from test_approach import STAND
    kin = DuckKin()
    legs = LegOdometry(kin=kin)
    for angle in (-0.15, 0.1):
        q = dict(STAND, left_hip_roll=angle, right_knee=angle / 2)
        gb = (0.05, 0.02, -0.9985)
        Rs, ps = kin.place(q, gb)
        for g, (centre, lowest) in zip(kin.feet, legs.feet(q, gb)):
            world = (g["v"] @ g["R"].T + g["p"]) @ Rs[g["body"]].T + ps[g["body"]]
            np.testing.assert_allclose(centre, world.mean(0)[:2], atol=1e-12)
            np.testing.assert_allclose(lowest, world[:, 2].min(), atol=1e-12)
