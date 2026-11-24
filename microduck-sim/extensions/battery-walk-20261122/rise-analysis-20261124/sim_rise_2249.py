"""Sim rises of the deployed sit policy (bw-k1-sit-s2r model_2249, read bw-k1-reads-g, 100 episodes, robot conditions):
how the rise ends as a function of the trunk pitch just after the knees straighten. MacBook, read-only.
Usage: ~/.venvs/microduck-dyn/bin/python sim_rise_2249.py DIR > sim_rise_2249.txt
DIR holds sit_s2r_2249_ticks.npz and sit_s2r_2249_episodes.json copied from
mac-mini:~/code/microduck-train-aws/bw-k1-reads-g/out/runs/bw-k1-reads-g/reads/.
Robot reference (rise1.txt, rise2.txt): pitch 0.55 s after the stand-up command +10.0 and +8.7 deg (the robot's pitch
carries the +4 deg IMU trim; the sim's does not), then the dive onto the forehead, both attempts.
Stuck = the rise ends (2.0 s after the stand-up flag) with tilt > 25 deg and the right knee > 0.4 rad: the robot's
resting-on-the-forehead pose (robot: tilt 28 to 30 deg, right knee 0.72 to 0.73, left 0.01)."""
import json
import os
import sys

import numpy as np

d = np.load(os.path.join(sys.argv[1], "sit_s2r_2249_ticks.npz"), allow_pickle=True)
ep = json.load(open(os.path.join(sys.argv[1], "sit_s2r_2249_episodes.json")))
dt = float(d["dt"])
names = [str(n) for n in d["joint_names"]]
kR, kL = names.index("right_knee"), names.index("left_knee")
pitch, tilt, cmd, q = d["pitch"], d["tilt"], d["cmd"], d["q"]
print("joints", names, "dt", round(dt, 3), "cmd values", np.unique(np.round(cmd, 2))[:6])
rows = []
for e in range(pitch.shape[1]):
    c = cmd[:, e]
    down = np.where((c[:-1] > 0.5) & (c[1:] < 0.5))[0]
    if not len(down) or d["fell"][e] and d["fall_t"][e] < (down[0] + 1) * dt:
        continue
    i0 = down[0] + 1
    at = lambda s: min(i0 + int(round(s / dt)), pitch.shape[0] - 1)
    seat = np.degrees(pitch[i0 - 1, e]) if abs(pitch[i0 - 1, e]) < 3.2 else pitch[i0 - 1, e]
    unit = 1.0 if np.nanmax(np.abs(pitch)) > 3.2 else 180 / np.pi
    p = pitch[:, e] * unit
    t_ = tilt[:, e] * (1.0 if np.nanmax(np.abs(tilt)) > 3.2 else 180 / np.pi)
    end = at(2.0)
    stuck = t_[end] > 25 and q[end, e, kR] > 0.4
    fell = bool(d["fell"][e]) and d["fall_t"][e] <= end * dt
    up = (not stuck) and (not fell) and t_[end] < 15 and abs(q[end, e, kR]) < 0.3 and abs(q[end, e, kL]) < 0.3
    seated = abs(q[i0 - 1, e, kR]) > 1.0 and abs(q[i0 - 1, e, kL]) > 1.0
    rows.append(dict(env=e, seated=seated, seat_pitch=p[i0 - 1], p55=p[at(0.55)], p40=p[at(0.4)], stuck=stuck, up=up,
                     fell=fell, peak=np.max(p[i0:end + 1])))
S = [r for r in rows if r["seated"]]
print(f"episodes with a stand-up flag {len(rows)}; seated when it came {len(S)}")
print(f"of those: up at 2 s {sum(r['up'] for r in S)}, stuck on the forehead {sum(r['stuck'] for r in S)}, fell "
      f"{sum(r['fell'] for r in S)}, other {sum(not (r['up'] or r['stuck'] or r['fell']) for r in S)}")
for name in ("up", "stuck"):
    g = [r for r in S if r[name]]
    if g:
        f = lambda k: f"median {np.median([r[k] for r in g]):+.1f} (range {min(r[k] for r in g):+.1f} to {max(r[k] for r in g):+.1f})"
        print(f"  {name:5s} n {len(g)}: seated pitch {f('seat_pitch')}; pitch at 0.40 s {f('p40')}; at 0.55 s {f('p55')}; "
              f"peak {f('peak')} deg")
print("outcome by trunk pitch 0.55 s after the stand-up flag (deg):")
for lo, hi in ((-90, 0), (0, 4), (4, 8), (8, 12), (12, 90)):
    g = [r for r in S if lo <= r["p55"] < hi]
    if g:
        print(f"  {lo:+4d} to {hi:+3d}: n {len(g):2d}, up {sum(r['up'] for r in g):2d}, stuck {sum(r['stuck'] for r in g):2d}, "
              f"fell {sum(r['fell'] for r in g)}")
