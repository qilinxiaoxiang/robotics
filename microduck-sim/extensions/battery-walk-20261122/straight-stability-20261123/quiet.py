"""Slow yaw rate in windows >= 0.6 s where the heading term barely moves (|turn - trim| < 0.15). Usage: python quiet.py"""
import numpy as np
from summarize import R, T, ROBOT, slow
for g in ROBOT:
    v, n, dur = [], 0, 0.0
    for p, k in zip(R[g]["presses"], T[g]):
        t = np.array(k["t"], float); y = np.array(k["y"], float)
        tu = np.array([np.nan if x is None else x for x in k["tu"]], float)
        tr = p.get("trim") or 0.0
        sr = slow(t, y); q = np.abs(tu - tr) < 0.15
        i = 0
        while i < len(t):
            if not q[i]:
                i += 1; continue
            j = i
            while j + 1 < len(t) and q[j + 1]:
                j += 1
            if t[j] - t[i] >= 0.6:
                s = sr[i:j + 1]; s = s[np.isfinite(s)]
                v += list(s); n += 1; dur += t[j] - t[i]
            i = j + 1
    print(f"{g}: windows {n}, {dur:.1f} s, slow yaw sd {np.std(v) if v else float('nan'):.1f} deg/s, |slow yaw| peak {np.max(np.abs(v)) if v else float('nan'):.1f}")
