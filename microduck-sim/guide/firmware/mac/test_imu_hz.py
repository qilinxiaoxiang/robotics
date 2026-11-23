"""brain_sim_check.py --imu-hz: the IMU reading the Brain gets is refreshed only at that rate (held between refreshes)
and then goes through the --sensor-delay queue. At 25 Hz on the 50 Hz brain the quaternion and gyro repeat on alternate
ticks and imu_age carries the hold; without the flag they change every tick and imu_age is the plain sensor age.
Runs the as-built model for 1.5 s per case, so run it on the Mac mini, under the interpreter brain_sim_check.py
re-executes itself in (SIM_PYTHON, the patched bam):

  ~/.venvs/microduck-dyn/bin/python -m unittest test_imu_hz -v
"""
import contextlib
import io
import os
import sys
import unittest
import unittest.mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import brain_sim_check as bsc  # noqa: E402
import walk_brain  # noqa: E402

SKIP = 3  # the delay queue starts filled with copies of the first sample


def brain_imu(extra):
    """(quat, gyro, imu_age) the Brain received on each tick of a short as-built walk."""
    seen, real_tick = [], walk_brain.Brain.tick

    def spy(self, want, now, pos_t, vel_t, quat, gyro, imu_valid, joint_age, imu_age):
        seen.append((tuple(quat), tuple(gyro), imu_age))
        return real_tick(self, want, now, pos_t, vel_t, quat, gyro, imu_valid, joint_age, imu_age)

    argv = ["brain_sim_check.py", "--model", "asbuilt", "--manifest", "current", "--vx", "0.25", "--stand-s", "0",
            "--walk-at", "0.5", "--walk-s", "1.0", "--after-walk", "0", "--seed", "0"] + extra
    with unittest.mock.patch.object(walk_brain.Brain, "tick", spy), unittest.mock.patch.object(sys, "argv", argv), \
            contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        bsc.main()
    return seen[SKIP:]


class ImuHz(unittest.TestCase):
    def test_25hz_repeats_on_alternate_ticks(self):
        seen = brain_imu(["--imu-hz", "25"])
        self.assertGreater(len(seen), 60)
        same = [a[:2] == b[:2] for a, b in zip(seen, seen[1:])]
        # exactly alternating: held for one tick, then a fresh reading
        self.assertTrue(all(s != n for s, n in zip(same, same[1:])), same)
        ages = sorted({round(x[2], 4) for x in seen})
        self.assertEqual(ages, [0.024, 0.044])  # one tick of queue delay + 4 ms, plus 20 ms when held

    def test_default_changes_every_tick(self):
        seen = brain_imu([])
        self.assertGreater(len(seen), 60)
        self.assertTrue(all(a[0] != b[0] and a[1] != b[1] for a, b in zip(seen, seen[1:])))
        self.assertEqual({round(x[2], 4) for x in seen}, {0.024})


if __name__ == "__main__":
    unittest.main()
