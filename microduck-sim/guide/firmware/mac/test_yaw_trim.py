"""Straight-walk heading hold in walk_brain.Brain: the yaw trim is learned from plain forward walks only, kept in its file
and read back by the next Brain, and every turn command stays within walk61's trained range. brain_sim_check.py
--yaw-torque checks the same logic in the as-built model.

  ~/.venvs/microduck-walk/bin/python -m unittest test_yaw_trim -v
"""
import json
import math
import os
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "pi"))
import walk_brain as wb  # noqa: E402

MODELS = os.path.join(wb.WHOLE, "runtime-overlay", "models")


class YawTrimTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.dir.name, "yaw_trim.json")

    def tearDown(self):
        self.dir.cleanup()

    def seg(self, mean, secs=2.0, manual=False):
        n = int(secs / 0.02)
        return {"t0": 0.0, "t": secs, "sum": mean * n, "n": n, "manual": manual}

    def test_learns_from_forward_walks_and_keeps_it(self):
        b = wb.Brain(MODELS, yaw_trim_file=self.path)
        self.assertEqual(b.yaw_trim, 0.0)
        b.learn_yaw_trim(self.seg(-0.8))
        self.assertAlmostEqual(b.yaw_trim, -0.4)
        with open(self.path) as f:
            self.assertAlmostEqual(json.load(f)["yaw_trim"], -0.4)
        self.assertAlmostEqual(wb.Brain(MODELS, yaw_trim_file=self.path).yaw_trim, -0.4)

    def test_ignores_manual_turns_and_short_walks(self):
        b = wb.Brain(MODELS, yaw_trim_file=self.path)
        b.learn_yaw_trim(self.seg(-0.8, manual=True))
        b.learn_yaw_trim(self.seg(-0.8, secs=0.5))
        self.assertEqual(b.yaw_trim, 0.0)
        self.assertFalse(os.path.exists(self.path))

    def test_trim_and_file_stay_in_trained_range(self):
        with open(self.path, "w") as f:
            json.dump({"yaw_trim": -3.0}, f)
        self.assertEqual(wb.load_yaw_trim(self.path), -wb.TURN_MAX)
        self.assertEqual(wb.load_yaw_trim(os.path.join(self.dir.name, "missing.json")), 0.0)
        self.assertEqual(wb.load_yaw_trim(None), 0.0)


def qinv(q):
    return (q[0], -q[1], -q[2], -q[3])


def raw_quat(yaw):
    """A raw BNO085 quaternion for an upright trunk at this yaw (inverts walk_brain.body_quat)."""
    trim_inv = qinv(wb.IMU_PITCH_TRIM)
    mount = wb.qmul(wb.qmul(wb.MOUNT_FIX, wb.IMU_MOUNT_QUAT), trim_inv)
    rz = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
    return wb.qmul(rz, qinv(mount))


class TrainedCommandTest(unittest.TestCase):
    """The walk/stand policy never sees a velocity command outside its trained ranges (CMD_WZ_MAX note): robot
    2026-11-22, C2 froze at the -1.25 spin clamp and fell after |turn| 1.4-1.9 while walking."""

    def setUp(self):
        self.b = wb.Brain(MODELS)
        self.cmds = []

        def policy(name, obs):
            self.cmds.append(tuple(float(v) for v in obs[48:51]))  # 6 imu + 14 q + 14 dq + 14 last action
            return np.zeros(14, dtype=np.float32)

        self.b.run_policy = policy
        self.pos = [wb.to_tick(n, self.b.default.get(n, wb.STAND[n])) for n in wb.NAMES]
        self.t = 0.0

    def run_for(self, want, secs, yaw=lambda t: 0.0):
        for _ in range(int(secs / 0.02)):
            self.t += 0.02
            self.b.tick(want, self.t, self.pos, [0] * len(wb.NAMES), raw_quat(yaw(self.t)), (0.0, 0.0, 0.0), True,
                        0.01, 0.01)

    def assert_in_range(self, wz_max=wb.CMD_WZ_MAX):
        self.assertTrue(self.cmds)
        for vx, vy, wz in self.cmds:
            self.assertLessEqual(abs(vx), wb.CMD_VX_MAX + 1e-6)
            self.assertLessEqual(abs(vy), wb.CMD_VY_MAX + 1e-6)
            self.assertLessEqual(abs(wz), wz_max + 1e-6)

    def test_trained_ranges_match_the_training_config(self):
        self.assertEqual((wb.CMD_VX_MAX, wb.CMD_VY_MAX, wb.CMD_WZ_MAX), (0.4, 0.3, 1.0))
        self.assertLessEqual(wb.TURN_MAX, wb.CMD_WZ_MAX)
        self.assertEqual((wb.SPIN_TURN_MAX, wb.SPIN_CMD_MAX), (1.25, 1.25))  # turns in place keep 1.25 (option a)

    def test_stalled_turn_in_place_keeps_the_spin_clamp_and_its_cap(self):
        self.run_for({"mode": "walk", "vx": 0.0, "vy": 0.0, "vtheta": -0.5, "spin_max": 1.6}, 3.0)  # robot never turns
        self.assert_in_range(wb.SPIN_CMD_MAX)
        self.assertAlmostEqual(min(c[2] for c in self.cmds), -wb.SPIN_CMD_MAX)

    def test_stalled_walking_turn_stays_in_range_and_the_heading_does_not_run_ahead(self):
        self.run_for({"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": -0.5}, 3.0)  # robot never turns
        self.assert_in_range()
        self.assertAlmostEqual(min(c[2] for c in self.cmds), -wb.CMD_WZ_MAX)
        base = self.b.yaw_trim - 0.5 + wb.HEADING_KI * self.b.heading_i
        lead = math.atan2(math.sin(self.b.heading), math.cos(self.b.heading))  # robot yaw stays 0
        self.assertLessEqual(abs(lead), (wb.CMD_WZ_MAX - abs(base)) / wb.HEADING_KP + 0.5 * 0.02 + 1e-6)

    def test_out_of_range_walk_command_is_clipped(self):
        self.run_for({"mode": "walk", "vx": 0.7, "vy": -0.6, "vtheta": 1.5}, 1.0)
        self.assert_in_range()
        self.assertAlmostEqual(self.cmds[-1][0], wb.CMD_VX_MAX, places=5)
        self.assertAlmostEqual(self.cmds[-1][1], -wb.CMD_VY_MAX, places=5)

    def test_straight_walk_keeps_its_heading_while_the_correction_sits_at_the_clamp(self):
        self.run_for({"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0}, 0.2)
        start = self.b.heading
        self.run_for({"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0}, 2.0, yaw=lambda t: 0.6)  # pushed left
        self.assert_in_range()
        self.assertAlmostEqual(self.cmds[-1][2], -wb.CMD_WZ_MAX, places=5)  # turns back at the trained limit
        self.assertAlmostEqual(self.b.heading, start)  # and still aims at the start heading


if __name__ == "__main__":
    unittest.main()
