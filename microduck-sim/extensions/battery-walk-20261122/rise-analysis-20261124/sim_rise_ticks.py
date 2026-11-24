"""Rise phase of a skill_reads.py sit read (--ticks-out npz): per env, from the stand-up flag (cmd 1 -> 0):
time until both knees |q| < 0.2, peak pitch in the first 2 s, pitch at 0.5/0.6/0.8/1.0/2.0 s, knee tracking error
(q - q_target) at 0.5-0.9 s, and the end state at 2 s (knees, pitch). Numpy only.

    ~/.venvs/microduck-dyn/bin/python sim_rise_ticks.py FILE_ticks.npz
"""
import sys

import numpy as np

z = np.load(sys.argv[1])
dt = float(z["dt"])
names = list(z["joint_names"])
q, qt, pitch, cmd = (z[k].astype(np.float32) for k in ("q", "q_target", "pitch", "cmd"))
pitch_deg = np.degrees(pitch) if np.abs(pitch).max() < 3.5 else pitch
print("dt", dt, "joints", names)
kR, kL = names.index("right_knee"), names.index("left_knee")
rows = []
for e in range(q.shape[1]):
    c = cmd[:, e]
    idx = np.where((c[:-1] > 0.5) & (c[1:] < 0.5))[0]
    if len(idx) == 0:
        continue
    i0 = idx[0] + 1
    n = int(2.0 / dt)
    if i0 + n >= q.shape[0]:
        continue
    seg = slice(i0, i0 + n)
    kn = np.maximum(np.abs(q[seg, e, kR]), np.abs(q[seg, e, kL]))
    seated = abs(q[i0 - 1, e, kR]) > 0.9
    straight = np.where(kn < 0.2)[0]
    p = pitch_deg[seg, e]
    at = {s: float(p[min(int(s / dt), n - 1)]) for s in (0.5, 0.6, 0.8, 1.0, 1.98)}
    w = slice(i0 + int(0.5 / dt), i0 + int(0.9 / dt))
    err = (q[w, e, [kR, kL]] - qt[w, e, [kR, kL]]).mean(0)
    rows.append(dict(e=e, seated=seated, t_straight=straight[0] * dt if len(straight) else None, peak=float(p.max()),
                     at=at, err=err, kend=(float(q[i0 + n - 1, e, kR]), float(q[i0 + n - 1, e, kL]))))
for r in rows:
    if not r["seated"]:
        continue
    stuck = r["kend"][0] > 0.5 and r["at"][1.98] > 25
    print(f"env {r['e']:3d} {'STUCK' if stuck else 'ok   '} knees<0.2 at {r['t_straight']} s  peak pitch {r['peak']:+5.1f}  "
          f"pitch@0.5/0.6/0.8/1.0/2.0 " + "/".join(f"{v:+.0f}" for v in r["at"].values()) +
          f"  knee err R/L 0.5-0.9 s {r['err'][0]:+.2f}/{r['err'][1]:+.2f}  knees@2s {r['kend'][0]:+.2f}/{r['kend'][1]:+.2f}")
ok = [r for r in rows if r["seated"] and not (r["kend"][0] > 0.5 and r["at"][1.98] > 25)]
st = [r for r in rows if r["seated"] and (r["kend"][0] > 0.5 and r["at"][1.98] > 25)]
for lab, g in (("ok", ok), ("stuck", st)):
    if not g:
        continue
    ts = [r["t_straight"] for r in g if r["t_straight"] is not None]
    print(f"{lab}: n {len(g)}  t_straight median {np.median(ts):.2f}  peak pitch median {np.median([r['peak'] for r in g]):+.1f}  "
          f"pitch@0.6 median {np.median([r['at'][0.6] for r in g]):+.1f} @1.0 {np.median([r['at'][1.0] for r in g]):+.1f}  "
          f"knee err R/L median {np.median([r['err'][0] for r in g]):+.2f}/{np.median([r['err'][1] for r in g]):+.2f}")
