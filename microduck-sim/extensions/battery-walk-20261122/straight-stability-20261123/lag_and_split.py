"""Pooled lagged relation slow turn input -> slow yaw rate per group, and best single-threshold split of good presses
(walk61 11-17..21) against all bad presses per measure. Reads res.json / res_ticks.json. Usage: python lag_and_split.py"""
import json
import os

import numpy as np

from summarize import R, T, ROBOT, SIMG, GOOD, BAD, KEYS, slow, vals

print("Pooled within-press relation: slow turn(t) (0.6 s mean) vs slow yaw rate(t+L) (0.6 s heading change), deg/s")
for g in ROBOT + SIMG:
    out = []
    for L in (0.0, 0.1, 0.2, 0.3, 0.4, 0.6):
        X, Y = [], []
        for k in T[g]:
            if k.get("window") not in (None, "whole"):
                continue
            t = np.array(k["t"], float)
            y = np.array(k["y"], float)
            tu = np.array([np.nan if v is None else v for v in k["tu"]], float)
            if not np.isfinite(tu).any():
                continue
            sr = slow(t, y)
            st = slow(t, np.nan_to_num(tu, nan=np.nanmean(tu)), diff=False)
            n = int(round(L / 0.02))
            if len(t) <= n + 20:
                continue
            a, b = st[:len(st) - n] if n else st, sr[n:]
            ok = np.isfinite(a) & np.isfinite(b)
            # remove each press's own mean so press-level bias does not drive the slope
            X.append(a[ok] - a[ok].mean())
            Y.append(b[ok] - b[ok].mean())
        if X:
            X, Y = np.concatenate(X), np.concatenate(Y)
            r = float(np.corrcoef(X, Y)[0, 1])
            s = float(np.polyfit(X, Y, 1)[0])
            out.append(f"L{L:.1f} r {r:+.2f} slope {s:+.0f}")
    print(f"  {g}: " + "; ".join(out))

print()
print("Best single threshold per measure, good (walk61 11-17..21) vs all bad presses (bad1122 + am + pm):")
for k, lab in KEYS:
    g = np.array(vals(GOOD, k), float)
    b = np.array(sum((vals(x, k) for x in BAD), []), float)
    if not len(g) or not len(b):
        continue
    best = None
    for th in np.unique(np.concatenate([g, b])):
        for sgn in (1, -1):
            acc_g = np.mean(sgn * g < sgn * th)
            acc_b = np.mean(sgn * b >= sgn * th)
            bal = (acc_g + acc_b) / 2
            if best is None or bal > best[0]:
                best = (bal, th, sgn, acc_g, acc_b)
    bal, th, sgn, ag, ab = best
    print(f"  {lab:28s} bad if {'>=' if sgn > 0 else '<='} {th:.2f}: good kept {ag:.2f} ({len(g)}), bad caught {ab:.2f} ({len(b)}), balanced {bal:.2f}")

print()
ev = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot-logs-20261123", "seed2-nohip", "extra_nohip.json")))
print("Evening turn presses (nohip_extra): kind vtheta dur yaw_rate_dps (cmd deg/s)")
for p in ev["presses"]:
    if p["kind"] in ("left", "right"):
        print(f"  {p['kind']} {p['vtheta']} {p['dur']} {p.get('yaw_rate_dps')} ({np.degrees(p['vtheta']):.1f})")
