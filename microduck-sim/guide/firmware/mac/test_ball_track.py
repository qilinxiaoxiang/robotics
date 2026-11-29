"""ball_track.BallTrack on synthetic sightings at the robot camera's 10 frames/s with 1 cm noise.

    ../../../microduck_rl/.venv/bin/python -m pytest -q test_ball_track.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ball_track as bt  # noqa: E402

FPS = 10.0
NOISE_M = 0.01


def roll(p0, speed, bearing, t):
    """The true ball t s after a kick at p0: speed slowed by ball_track.DECEL_M_S2 until it stops."""
    tau = min(t, speed / bt.DECEL_M_S2)
    d = speed * tau - 0.5 * bt.DECEL_M_S2 * tau ** 2
    return p0[0] + d * math.cos(bearing), p0[1] + d * math.sin(bearing)


def test_a_still_ball_is_held_to_its_place_and_counts_as_still():
    rng = np.random.default_rng(1)
    tr = bt.BallTrack()
    for k in range(30):
        r = tr.update(k / FPS, (0.175 + rng.normal(0, NOISE_M), 0.01 + rng.normal(0, NOISE_M)))
        assert r["taken"], (k, r)
    s = tr.state()
    assert abs(s["x"] - 0.175) < 0.01 and abs(s["y"] - 0.01) < 0.01, s
    assert s["speed"] < 0.15, s          # the filter's velocity of a still ball: 1 cm noise at 10 frames/s
    h = tr.search_hint(2.9 + 2.0)        # 2 s after the last sighting: the refit calls it still, it stays put
    assert h["source"] == "refit still" and h["bearing_deg"] is None and h["speed_m_s"] == 0.0, h
    assert math.hypot(h["x"] - 0.175, h["y"] - 0.01) < 0.015 and h["sigma_m"] < 0.1, h


def test_a_ball_rolling_away_out_of_view_gives_its_bearing_and_stop_point():
    rng = np.random.default_rng(2)
    tr = bt.BallTrack()
    p0, speed, bearing = (0.175, 0.0), 0.5, math.radians(30)
    t = 0.0
    for _ in range(10):                      # 1 s still at the toes
        tr.update(t, (p0[0] + rng.normal(0, NOISE_M), p0[1] + rng.normal(0, NOISE_M)))
        t += 1 / FPS
    t_kick = t - 0.05                        # kicked between two frames
    while t - t_kick <= 0.4:                 # in the picture for 0.4 s
        x, y = roll(p0, speed, bearing, t - t_kick)
        r = tr.update(t, (x + rng.normal(0, NOISE_M), y + rng.normal(0, NOISE_M)))
        t += 1 / FPS
    for _ in range(5):                       # then out of view
        tr.update(t, None)
        t += 1 / FPS
    h = tr.search_hint(t)
    assert h is not None and h["lost"] and h["bearing_deg"] is not None, h
    assert abs(h["bearing_deg"] - 30.0) <= 10.0, h
    assert 0.3 <= h["speed_m_s"] <= 0.7, h
    true_stop = roll(p0, speed, bearing, 10.0)
    travel = math.hypot(true_stop[0] - p0[0], true_stop[1] - p0[1])
    px, py, sig = tr.predict(t + 10.0)
    err = math.hypot(px - true_stop[0], py - true_stop[1])
    assert err <= 0.3 * travel, (px, py, true_stop, err, travel)
    assert sig > h["sigma_m"] * 0.99 and sig < 0.5, (sig, h)   # the uncertainty has grown, and stays usable


def test_the_rolling_case_over_100_noise_draws():
    """The same roll with 100 noise draws: how often bearing and stop point are both inside the lines. With 4 frames
    in the picture and 1 cm noise the velocity alone is about 9 % uncertain (least squares), so this cannot be 100 %."""
    ok = 0
    for seed in range(100):
        rng = np.random.default_rng(100 + seed)
        tr = bt.BallTrack()
        p0, speed, bearing = (0.175, 0.0), 0.5, math.radians(30)
        t = 0.0
        for _ in range(10):
            tr.update(t, (p0[0] + rng.normal(0, NOISE_M), p0[1] + rng.normal(0, NOISE_M)))
            t += 1 / FPS
        t_kick = t - 0.05
        while t - t_kick <= 0.4:
            x, y = roll(p0, speed, bearing, t - t_kick)
            tr.update(t, (x + rng.normal(0, NOISE_M), y + rng.normal(0, NOISE_M)))
            t += 1 / FPS
        t += 0.5
        h = tr.search_hint(t)
        true_stop = roll(p0, speed, bearing, 10.0)
        travel = math.hypot(true_stop[0] - p0[0], true_stop[1] - p0[1])
        px, py, _ = tr.predict(t + 10.0)
        ok += (h["bearing_deg"] is not None and abs(h["bearing_deg"] - 30) <= 10
               and math.hypot(px - true_stop[0], py - true_stop[1]) <= 0.3 * travel)
    assert ok >= 70, ok


def test_an_outlier_box_15_cm_from_the_track_is_not_taken():
    rng = np.random.default_rng(3)
    tr = bt.BallTrack()
    for k in range(10):
        tr.update(k / FPS, (0.175 + rng.normal(0, NOISE_M), rng.normal(0, NOISE_M)))
    before = tr.state()
    r = tr.update(1.0, (0.175, 0.15))        # a box on a foot, 15 cm to the side
    assert not r["taken"] and r["why"] == "outside the gate", r
    after = tr.state()
    assert after["x"] == before["x"] and after["y"] == before["y"] and after["rejected"] == 1
    r = tr.update(1.1, (0.175 + 0.003, 0.002))   # the ball again: taken
    assert r["taken"], r


def test_a_ball_kicked_faster_than_the_gate_is_reacquired_from_two_sightings():
    tr = bt.BallTrack()
    for k in range(10):
        tr.update(k / FPS, (0.175, 0.0))
    # 1 m/s straight ahead from t 0.95: 15 cm and 25 cm on the next frames (both outside the gate of a still track)
    assert not tr.update(1.1, (0.325, 0.0))["taken"]
    r = tr.update(1.2, (0.425, 0.0))
    assert r["taken"] and r["why"].startswith("re-acquired"), r
    h = tr.search_hint(1.6)
    assert abs(h["bearing_deg"]) < 5 and 0.8 < h["speed_m_s"] < 1.2, h


def test_no_detection_at_all_gives_no_hint():
    tr = bt.BallTrack()
    for k in range(20):
        assert not tr.update(k / FPS, None)["taken"]
    assert tr.search_hint(2.0) is None and tr.predict(2.0) is None and tr.state() is None
