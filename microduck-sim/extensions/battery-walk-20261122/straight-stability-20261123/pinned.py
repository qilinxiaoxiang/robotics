"""Open-loop windows inside straight presses: runs where the heading hold's turn sits at the +-1.0 clamp (or +-2.0
before 11-22) for >= 0.2 s, so the input is constant. Yaw rate (heading change / time) over each run, deg/s, and its
sign against the input. Also yaw over the first 0.3 s of each press (input = trim, heading error ~ 0).
Usage: python pinned.py"""
import numpy as np

from summarize import R, T, ROBOT, SIMG

for g in ROBOT + SIMG:
    runs, first = [], []
    for p, k in zip(R[g]["presses"], T[g]):
        if k.get("window") not in (None, "whole"):
            continue
        t = np.array(k["t"], float)
        y = np.array(k["y"], float)
        tu = np.array([np.nan if v is None else v for v in k["tu"]], float)
        if not np.isfinite(tu).any():
            continue
        m = t < 0.3
        if m.sum() > 5:
            first.append((round(float(tu[0]), 2), round(float((y[m][-1] - y[m][0]) / (t[m][-1] - t[m][0])), 1)))
        lim = np.nanmax(np.abs(tu))
        if lim < 0.99:
            continue
        pin = np.abs(tu) >= lim - 0.01
        i = 0
        while i < len(t):
            if not pin[i]:
                i += 1
                continue
            j = i
            while j + 1 < len(t) and pin[j + 1] and np.sign(tu[j + 1]) == np.sign(tu[i]):
                j += 1
            if t[j] - t[i] >= 0.2:
                runs.append((float(np.sign(tu[i]) * lim), round(float(t[j] - t[i]), 2),
                             round(float((y[j] - y[i]) / (t[j] - t[i])), 1)))
            i = j + 1
    agree = sum(1 for s, d, r in runs if np.sign(r) == np.sign(s))
    print(f"{g}: pinned runs {len(runs)}, yaw in the commanded direction {agree}; runs (input, s, deg/s): {runs[:14]}")
    print(f"   first 0.3 s (turn input, yaw rate deg/s): {first[:20]}")
