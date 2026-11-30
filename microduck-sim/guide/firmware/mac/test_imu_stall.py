"""IMU stall guard (FAULTS.json imu-bno085-stall-1p9s): walk_brain.Brain and walk_wired.smooth_walk_cmd while the
BNO085 is silent. 2026-11-22: the policy resumed at once from its pre-stall action history and vx 0.25, and a
control-file stand switch 3 ticks after the samples returned dropped the robot (21:08:02).

  ~/.venvs/microduck-walk/bin/python -m unittest test_imu_stall -v
"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "pi"))
import walk_brain as wb  # noqa: E402
from test_yaw_trim import MODELS, raw_quat  # noqa: E402

WALK = {"mode": "walk", "vx": 0.25, "vy": 0.0, "vtheta": 0.0}


class BrainStall(unittest.TestCase):
    def setUp(self):
        self.b = wb.Brain(MODELS)
        self.calls = []  # (policy, command slots, last-action slots) per policy call

        def policy(name, obs):
            self.calls.append((name, tuple(float(v) for v in obs[48:51]), obs[34:48].copy()))
            return np.full(14, 0.3, dtype=np.float32)

        self.b.run_policy = policy
        self.pos = [wb.to_tick(n, self.b.default.get(n, wb.STAND[n])) for n in wb.NAMES]
        self.t = 0.0
        self.age = 0.01

    def run_for(self, want, secs, age=None, yaw=0.0):
        out = []
        for _ in range(int(round(secs / 0.02))):
            self.t += 0.02
            a = self.age if age is None else age
            n = len(self.calls)
            self.b.tick(want, self.t, self.pos, [0] * len(wb.NAMES), raw_quat(yaw), (0.0, 0.0, 0.0), True, 0.01, a)
            out.append(len(self.calls) > n)
        return out

    def stall(self, secs):
        """The age grows tick by tick as in a real stall (the frame's timestamp is the last sample's)."""
        ran = []
        for k in range(int(round(secs / 0.02))):
            ran += self.run_for(WALK, 0.02, age=0.01 + 0.02 * (k + 1))
        return ran

    def test_forward_model_waits_for_zero_and_does_not_start_on_a_released_key(self):
        from walk_wired import smooth_walk_cmd
        self.b.sessions["walkfwd"] = self.b.sessions["walk"]  # run_policy records the slot and its real input
        smooth = [0.0, 0.0, 0.0]

        def apply(vx, seconds):
            nonlocal smooth
            calls = []
            for _ in range(round(seconds / 0.02)):
                raw = dict(WALK, vx=vx)
                smooth = smooth_walk_cmd(smooth, raw, False)
                target = wb.walk_target_slot(vx, 0, 0)
                cmd = dict(raw, vx=smooth[0], vy=smooth[1], vtheta=smooth[2], _walk_target_slot=target)
                self.run_for(cmd, 0.02)
                calls.append(self.calls[-1][:2])
            return calls

        reverse = apply(-0.4, 0.4)
        assert all(name == "walk" and cmd[0] < 0 for name, cmd in reverse)
        short_forward = apply(0.25, 0.35)
        release = apply(0.0, 1.4)
        assert all(cmd[0] <= 0.001 for _, cmd in short_forward + release)
        apply(-0.4, 1.0)
        sustained = apply(0.25, 1.5)
        assert all(name == "walkfwd" for name, cmd in sustained if cmd[0] > 0.001)
        assert sustained[-1][0] == "walkfwd" and sustained[-1][1][0] > 0.2

    def test_policy_skipped_while_blind_and_for_the_resume_wait(self):
        self.run_for(WALK, 1.0)
        self.assertTrue(self.calls)
        n = len(self.calls)
        ran = self.stall(1.9)
        self.assertFalse(any(ran[3:]))  # past IMU_STALE_S nothing runs
        self.assertEqual(self.b.mode, "walk")
        back = self.run_for(WALK, 0.3)
        first = back.index(True)
        self.assertGreaterEqual(first * 0.02 + 0.02, wb.IMU_RESUME_S - 1e-9)  # waits ~0.1 s of fresh samples
        self.assertLess(first * 0.02, wb.IMU_RESUME_S + 0.05)
        name, cmd, last = self.calls[n + sum(ran)]
        self.assertTrue(np.all(last == 0.0), "the first call after a stall must see a zero action history")
        self.assertEqual(cmd, (0.0, 0.0, 0.0), "the first call after a stall must see a zero walk command")

    def test_command_stays_zero_for_the_holdoff_then_comes_back(self):
        self.run_for(WALK, 1.0)
        self.stall(0.5)
        n = len(self.calls)
        self.run_for(WALK, wb.IMU_RESUME_S + wb.IMU_STAND_HOLDOFF_S - 0.06)
        self.assertTrue(all(c[1][0] == 0.0 for c in self.calls[n:]))
        self.run_for(WALK, 0.2)
        self.assertGreater(self.calls[-1][1][0], 0.0)
        self.assertIsNone(self.b.imu_stall)

    def test_switch_to_stand_held_back_during_stall_and_holdoff(self):
        self.run_for(WALK, 1.0)
        self.stall(1.9)
        stand = {"mode": "stand"}
        self.run_for(stand, 0.06)  # the 21:08 case: stand arrives 3 ticks after the samples return
        self.assertEqual(self.b.mode, "walk")
        self.run_for(stand, wb.IMU_RESUME_S + wb.IMU_STAND_HOLDOFF_S)
        self.assertEqual(self.b.mode, "stand")  # the operator's stand still happens, after the holdoff

    def test_heading_reference_restarts_after_a_stall(self):
        self.run_for(WALK, 1.0, yaw=0.0)
        self.assertIsNotNone(self.b.heading)
        self.stall(1.9)
        # a BNO self reset restarts the game rotation vector yaw: 1.2 rad off the old reference
        self.run_for(WALK, wb.IMU_RESUME_S + wb.IMU_STAND_HOLDOFF_S + 0.2, yaw=1.2)
        self.assertAlmostEqual(self.b.heading, 1.2, places=2)
        self.assertLess(abs(self.calls[-1][1][2]), 0.2)  # no hard turn toward the stale heading

    def test_single_late_sample_is_not_a_stall(self):
        self.run_for(WALK, 1.0)
        self.run_for(WALK, 0.02, age=0.05)  # one 50 ms sample: skipped by MAX_AGE, below IMU_STALE_S
        self.assertIsNone(self.b.imu_stall)
        n = len(self.calls)
        self.run_for(WALK, 0.1)
        self.assertEqual(len(self.calls) - n, 5)
        self.assertGreater(self.calls[-1][1][0], 0.0)

    def test_servo_miss_with_fresh_imu_is_not_a_stall(self):
        self.run_for(WALK, 1.0)
        for _ in range(3):  # walk_wired hands tick() imu_valid AND servo freshness: a missed servo read
            self.t += 0.02
            self.b.tick(WALK, self.t, self.pos, [0] * len(wb.NAMES), raw_quat(0.0), (0.0, 0.0, 0.0), False, 0.01, 0.01)
        self.assertIsNone(self.b.imu_stall)

    def test_stand_mode_untouched(self):
        self.run_for({"mode": "stand"}, 0.5)
        self.run_for({"mode": "stand"}, 1.0, age=2.0)
        self.assertIsNone(self.b.imu_stall)
        self.assertEqual(self.b.mode, "stand")


class WiredCommand(unittest.TestCase):
    def setUp(self):
        import walk_wired as ww
        self.ww = ww

    def test_blind_zeroes_the_ema(self):
        self.assertEqual(self.ww.smooth_walk_cmd([0.2, 0.0, 0.1], WALK, True), [0.0, 0.0, 0.0])

    def test_sighted_ema_unchanged(self):
        out = self.ww.smooth_walk_cmd([0.0, 0.0, 0.0], WALK, False)
        self.assertAlmostEqual(out[0], self.ww.CMD_ALPHA * 0.25)
        self.assertEqual(out[1:], [0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
