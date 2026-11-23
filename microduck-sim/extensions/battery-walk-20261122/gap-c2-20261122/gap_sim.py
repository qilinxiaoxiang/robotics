"""jitter_sim.py (fitted-cell switches) with two extra tick-diag fields for the C2 attempt replays: the trunk heading
("yaw", deg, world) and the actuator torque per servo in servo ID order ("tau_servo", N m). Everything else is
jitter_sim.py / brain_sim_check.py unchanged. Run with the microduck-dyn interpreter (jitter_sim re-execs otherwise).
  python gap_sim.py --mac DIR [jitter_sim / brain_sim_check arguments]
--mac: the firmware/mac directory to import (a copy holding the walk_brain.py version that ran on the robot).
"""
import math
import os
import sys

argv = sys.argv[1:]


def take(flag, default):
    if flag not in argv:
        return default
    i = argv.index(flag)
    v = argv[i + 1]
    del argv[i:i + 2]
    return v


mac = os.path.abspath(take("--mac", None))
# --vel-noise-dq K / --vel-noise SD: joint velocity noise on the leg readings the Brain gets, sd = hypot(SD, K x rms
# leg joint speed), as microduck_rl cmu/simcheck/noisy_check.py does (GAP-AUDIT 1.1: robot dq carries ~0.5 rad/s sd
# beyond the sim's)
VEL_DQ = float(take("--vel-noise-dq", 0.0))
VEL_SD = float(take("--vel-noise", 0.0))
seed = int(argv[argv.index("--seed") + 1]) if "--seed" in argv else 0
sys.argv = [os.path.join(mac, "jitter-20261018", "jitter_sim.py")] + argv
sys.path.insert(0, os.path.join(mac, "jitter-20261018"))
sys.path.insert(0, mac)

import jitter_sim  # noqa: E402

bsc = jitter_sim.bsc
orig = bsc.tick_diag
dofs = {}


def tick_diag(m, d, trunk, va):
    out = orig(m, d, trunk, va)
    R = d.xmat[trunk].reshape(3, 3)
    out["yaw"] = round(math.degrees(math.atan2(R[1, 0], R[0, 0])), 2)
    if not dofs:
        for n in bsc.NAMES:
            dofs[n] = int(m.joint(n).dofadr[0])
    out["tau_servo"] = [round(float(d.qfrc_actuator[dofs[n]]), 3) for n in bsc.NAMES]
    return out


bsc.tick_diag = tick_diag
if VEL_DQ > 0 or VEL_SD > 0:
    import numpy as np
    wb = jitter_sim.walk_brain
    legs_idx = [k for k, n in enumerate(wb.NAMES) if n not in jitter_sim.HEAD]
    vrng = np.random.default_rng(2000 + seed)
    orig_tick = wb.Brain.tick

    def tick(self, want, t, pos_t, vel_t, quat, gyro, imu_valid, joint_age, imu_age):
        legs = np.array([vel_t[k] * wb.VEL_UNIT for k in legs_idx], float)
        vsd = math.hypot(VEL_SD, VEL_DQ * float(np.sqrt(np.mean(np.square(legs)))))
        vel_t = list(vel_t)
        for k in legs_idx:
            vel_t[k] = vel_t[k] + float(vrng.normal(0.0, vsd)) / wb.VEL_UNIT
        return orig_tick(self, want, t, pos_t, vel_t, quat, gyro, imu_valid, joint_age, imu_age)

    wb.Brain.tick = tick
jitter_sim.main()
