"""Synthetic checks of ball_fusion.BallFusion: a still ball seen with noise, an IMU turn, a walk with the true speed
unknown to the filter, a late sighting, a false sighting gated, a moved ball re-seeded, the blind-and-uncertain flag.

    python3 -m pytest -q ball-fusion-20261128/test_ball_fusion.py      (from guide/firmware/mac)
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import ball_fusion as bf  # noqa: E402

STAND = {"mode": "walk", "vx": 0.0, "vtheta": 0.0}
FWD = {"mode": "walk", "vx": 0.25, "vtheta": 0.0}
TURN = {"mode": "walk", "vx": 0.0, "vtheta": 0.3}


def sighting(rng, xy, sd=0.008):
    return np.asarray(xy) + rng.normal(0, sd, 2)


def test_still_ball_converges_and_covers():
    rng = np.random.default_rng(1)
    f = bf.BallFusion()
    truth = np.array([0.30, 0.05])
    for k in range(60):
        t = k * 0.02
        f.predict(t, 0.0, 0.0, STAND)
        if k % 5 == 0:
            f.update(t, sighting(rng, truth))
    x, y, P = f.estimate()
    err = math.hypot(x - truth[0], y - truth[1])
    assert err < 0.01
    assert err < 3 * math.sqrt(max(np.linalg.eigvalsh(P)))


def test_imu_turn_rotates_ball_without_sightings():
    f = bf.BallFusion()
    f.predict(0.0, 0.0, 0.0, STAND)
    f.update(0.0, (0.40, 0.0))
    yaw = 0.0
    for k in range(1, 101):      # turn left 0.3 rad/s for 2 s, in place, the body does not move in truth
        yaw += 0.3 * 0.02
        f.predict(k * 0.02, yaw, 0.3, STAND)    # command given as standing so the prior carries no forward drift
    x, y, _ = f.estimate()
    # the robot turned left 0.6 rad: the ball is now to the right
    assert abs(math.atan2(y, x) + 0.6) < math.radians(1)
    assert abs(math.hypot(x, y) - 0.40) < 0.01


def test_walk_speed_learned_from_camera():
    """True speed 0.08 m/s while the prior says 0.12: with sightings the filter tracks it, and the blind prediction
    after the sightings stop is better than the command alone."""
    rng = np.random.default_rng(2)
    f = bf.BallFusion()
    truth = np.array([0.60, 0.0])
    v_true = 0.08
    t = 0.0
    for k in range(150):         # 3 s with sightings every 0.1 s
        t = k * 0.02
        truth = truth - np.array([v_true * 0.02, 0.0])
        f.predict(t, 0.0, 0.5, FWD)
        if k % 5 == 0:
            f.update(t, sighting(rng, truth), {"walking": True})
    u, w, Pu = f.speed()
    assert abs(u - v_true) < 0.03, u
    for k in range(150, 200):    # 1 s blind
        t = k * 0.02
        truth = truth - np.array([v_true * 0.02, 0.0])
        f.predict(t, 0.0, 0.5, FWD)
    x, y, P = f.estimate()
    cmd_only_err = abs((0.60 - 0.12 * 4.0) - truth[0])
    assert abs(x - truth[0]) < 0.5 * cmd_only_err
    assert abs(x - truth[0]) < 3 * math.sqrt(P[0, 0])


def test_late_sighting_moved_into_current_frame():
    """A sighting captured 0.5 s ago, before a 0.15 rad turn, lands where the ball is now."""
    f = bf.BallFusion(imu_delay_s=0.0)
    f.predict(0.0, 0.0, 0.0, STAND)
    f.update(0.0, (0.30, 0.0))
    yaw = 0.0
    for k in range(1, 26):
        yaw += 0.15 / 25
        f.predict(k * 0.02, yaw, 0.2, STAND)
    f.update(0.0, (0.30, 0.0))            # stamped at capture 0.0, arriving at 0.5
    x, y, _ = f.estimate()
    assert abs(math.atan2(y, x) + 0.15) < math.radians(0.5)


def test_false_sighting_rejected_then_moved_ball_reseeded():
    rng = np.random.default_rng(3)
    f = bf.BallFusion()
    truth = np.array([0.20, 0.0])
    for k in range(30):
        f.predict(k * 0.02, 0.0, 0.0, STAND)
        if k % 5 == 0:
            f.update(k * 0.02, sighting(rng, truth))
    foot = (0.05, -0.04)                  # the own-foot case: an orange thing at the toes
    r = f.update(0.6, foot)
    assert not r["accepted"] and r["d2"] > bf.GATE_D2
    x, y, _ = f.estimate()
    assert math.hypot(x - truth[0], y - truth[1]) < 0.01
    # the ball is kicked to (0.35, 0.10): two agreeing sightings re-seed
    f.predict(0.62, 0.0, 0.0, STAND)
    assert not f.update(0.62, (0.35, 0.10))["accepted"]
    f.predict(0.64, 0.0, 0.0, STAND)
    r = f.update(0.64, (0.352, 0.101))
    assert r["accepted"] and "re-seeded" in r["why"]
    x, y, _ = f.estimate()
    assert math.hypot(x - 0.35, y - 0.10) < 0.01


def test_blind_walk_raises_stop_and_look():
    f = bf.BallFusion()
    f.predict(0.0, 0.0, 0.0, STAND)
    f.update(0.0, (0.40, 0.0))
    assert not f.status()["stop_and_look"]
    grow = f.sigma_after(2.0, FWD)
    assert grow > bf.BLIND_SIGMA_M        # walking 2 s blind at vx 0.25 is not affordable
    assert f.sigma_after(2.0, STAND) < 0.02
    k = 1
    while not f.status()["stop_and_look"] and k < 500:
        f.predict(k * 0.02, 0.0, 0.0, FWD)
        k += 1
    s = f.status()
    assert s["stop_and_look"] and 0.5 < k * 0.02 < 2.0, (k, s)


def test_range_noise_grows_with_range():
    near = bf.measurement_cov((0.12, 0.0))
    far = bf.measurement_cov((0.70, 0.0))
    assert far[0, 0] > 4 * near[0, 0]
    moving = bf.measurement_cov((0.12, 0.0), {"head_rate": 2.0})
    assert moving[0, 0] > near[0, 0]


def test_static_target_has_no_drift_or_kick():
    """static=True: a target at the toes under a forward walk grows only by the robot's motion, less than a ball."""

    sig = {}
    for static in (False, True):
        f = bf.BallFusion(static=static)
        f.predict(0.0, 0.0)
        f.reset((0.04, 0.0), 0.01)
        for i in range(1, 51):
            f.predict(i * 0.02, 0.0, cmd={"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0})
        sig[static] = math.sqrt(f.estimate()[2][0, 0])
    assert sig[True] < sig[False]
    stand = {"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": 0.0}
    held = {}
    for static in (False, True):     # standing 5 s: the ball drifts, the static target does not
        f = bf.BallFusion(static=static)
        f.predict(0.0, 0.0)
        f.reset((0.5, 0.0), 0.01)
        for i in range(1, 251):
            f.predict(i * 0.02, 0.0, cmd=stand)
        held[static] = math.sqrt(f.estimate()[2][0, 0])
    assert held[True] < held[False]


def test_clear_drops_the_track_and_the_next_sighting_seeds_a_new_one():
    f = bf.BallFusion()
    f.predict(0.0, 0.0)
    f.reset((0.3, 0.0), 0.01)
    f.predict(0.02, 0.0)
    f.clear()
    assert f.estimate() is None and f.m is None and f.P is None and f.last_update_t is None and not f.rejected
    f.predict(0.04, 0.0)
    assert f.estimate() is None
    r = f.update(0.03, (0.5, 0.1), {})
    assert r["accepted"]
    x, y, _ = f.estimate()
    assert abs(x - 0.5) < 0.01 and abs(y - 0.1) < 0.01
