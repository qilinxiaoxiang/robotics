"""Offline check of q1_pick_judge's --skill-gyro-table patch (no sim): the proxy hypot is called from a function compiled
under noisy_check.py's file name and named `tick`, written exactly as noisy_check's two hypot lines and its 3-normal
draw; 20000 ticks per grid point. Pass: sampled sd within 3 % of the table in seepick mode, of the walking model
hypot(0.02, 0.35 x rms) outside it, and the joint-speed sd always the walking model. Also checks that noisy_check.py
still has the two lines in that order (the patch relies on it).

  ~/.venvs/microduck-walk/bin/python check_skill_gyro.py
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
Q1 = os.path.dirname(HERE)
sys.path.insert(0, Q1)
import q1_pick_judge as J  # noqa: E402

NOISY = str(J.CMU / "simcheck" / "noisy_check.py")
N = 20000
TOL = 0.03

src = open(NOISY).read()
gl = "        gsd = math.hypot(mine.gyro_noise, mine.gyro_noise_dq * rms)\n"
vl = "        vsd = math.hypot(mine.vel_noise, mine.vel_noise_dq * rms)\n"
assert gl in src and vl in src and src.index(gl) < src.index(vl), "noisy_check.py hypot lines changed"
assert "nrng.normal(0.0, gsd, 3)" in src, "noisy_check.py gyro draw changed"

table = json.load(open(os.path.join(HERE, "skill_gyro_table.json")))
proxy = J.make_skill_math(table, math, NOISY)
ns = {"math": proxy}
exec(compile(
    "def tick(self, want, rms, mine, nrng):\n"
    "    legs = None\n"
    + gl[4:] + vl[4:] +
    "    return gsd, vsd, nrng.normal(0.0, gsd, 3), nrng.normal(0.0, vsd)\n", NOISY, "exec"), ns)
tick = ns["tick"]


class Mine:
    gyro_noise, gyro_noise_dq, vel_noise, vel_noise_dq = 0.02, 0.35, 0.02, 0.26


class Brain:
    def __init__(self, mode, ph):
        self.mode, self.sp_phase = mode, ph


rng = np.random.default_rng(7)
fails, lines = 0, []
edges = table["bin_edges"]
speeds = [0.5 * (lo + min(hi, 3.0)) for lo, hi in zip(edges[:-1], edges[1:])]
for mode, phases in (("seepick", (0.1, 0.36, 0.6)), ("walk", (0.0,)), ("groundpick", (0.36,))):
    for ph in phases:
        for rms in speeds:
            b = Brain(mode, ph)
            g = np.empty((N, 3))
            v = np.empty(N)
            for k in range(N):
                gsd, vsd, g[k], v[k] = tick(b, None, rms, Mine, rng)
            want_g = J.table_sd(table, ph, rms) if mode == "seepick" else math.hypot(0.02, 0.35 * rms)
            want_v = math.hypot(0.02, 0.26 * rms)
            sg, sv = float(g.std()), float(v.std())
            eg, ev = sg / want_g - 1, sv / want_v - 1
            ok = abs(eg) <= TOL and abs(ev) <= TOL
            fails += not ok
            lines.append(f"{mode:10s} phase {ph:4.2f} ({J.skill_phase_name(ph) if mode == 'seepick' else 'walking model':13s}) "
                         f"rms {rms:5.3f}: gyro sd {sg:.5f} want {want_g:.5f} ({100 * eg:+.2f} %), joint vel sd {sv:.5f} "
                         f"want {want_v:.5f} ({100 * ev:+.2f} %) {'ok' if ok else 'FAIL'}")
# outside noisy_check's tick: plain hypot even in seepick mode
assert proxy.hypot(3.0, 4.0) == 5.0
print("\n".join(lines))
print(f"{len(lines) - fails}/{len(lines)} grid points within {100 * TOL:.0f} %")
sys.exit(1 if fails else 0)
