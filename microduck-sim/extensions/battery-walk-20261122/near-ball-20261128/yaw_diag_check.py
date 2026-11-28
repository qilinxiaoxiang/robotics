"""cmu/simcheck/noisy_check.py (and so brain_sim_check.py) unchanged, with the trunk's true world yaw added to every
--tick-diag row: diag.trunk_yaw (deg, atan2 of the trunk x axis, the axis tick_diag itself takes as forward) and
diag.trunk_quat (w, x, y, z). brain_sim_check.tick_diag logs the trunk position but not its orientation; the near-ball
reader needs the heading. Arguments are noisy_check.py's. Run from microduck_rl like noisy_check.py:
  $PY <this file> <noisy_check.py / brain_sim_check.py arguments>
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CMU = os.path.join(HERE, "..", "..", "..", "microduck_rl", "cmu")
sys.path.insert(0, os.path.join(CMU, "mac"))
sys.path.insert(0, os.path.join(CMU, "simcheck"))

import brain_sim_check as bsc  # noqa: E402

_orig = bsc.tick_diag


def tick_diag(m, d, trunk, va):
    out = _orig(m, d, trunk, va)
    R = d.xmat[trunk].reshape(3, 3)
    out["trunk_yaw"] = round(math.degrees(math.atan2(float(R[1, 0]), float(R[0, 0]))), 3)
    out["trunk_quat"] = [round(float(v), 5) for v in d.xquat[trunk]]
    return out


bsc.tick_diag = tick_diag

import noisy_check  # noqa: E402

if __name__ == "__main__":
    noisy_check.main()
