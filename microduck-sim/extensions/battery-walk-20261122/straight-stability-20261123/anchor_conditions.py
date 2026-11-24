"""Reviewer check 2026-11-23 evening: are S2's robot anchors comparable with what S2 will run under?

walk61's good days were logged with the walking turn clamp at 2.0 (before 2026-11-22); S2 runs at 1.0. This reads
res.json / res_ticks.json (written by straight_stability.py) and prints, per group:
  - how many presses ever had |turn| > 1.0,
  - the medians of the three steadiness measures over all presses and over the presses that stayed within 1.0
    (those ran exactly as they would have under the 1.0 clamp),
  - the turn-input sd and clamp share recomputed with the logged input clipped to +-1.0,
  - the same medians over presses held at least 4 s (S2's routine uses 5 s presses),
  - the net heading change per press (deg) and per second.
Read-only. Usage: python3 anchor_conditions.py > anchor_conditions.txt
"""
import json
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
R = json.loads((HERE / "res.json").read_text())
T = json.loads((HERE / "res_ticks.json").read_text())
SLOW = 0.3


def slow(t, x, half=SLOW):
    # the same computation as summarize.py slow(diff=True), so the numbers match summary.txt
    t, x = np.asarray(t, float), np.asarray(x, float)
    lo = np.searchsorted(t, t - half)
    hi = np.clip(np.searchsorted(t, t + half, side="right") - 1, 0, len(t) - 1)
    dt = t[hi] - t[lo]
    return np.where(dt > 0.3, (x[hi] - x[lo]) / np.where(dt > 0, dt, 1), np.nan)


def med(v):
    v = [x for x in v if x is not None and not np.isnan(x)]
    return float(np.median(v)) if v else float("nan")


GROUPS = ["w61_good_1117_1121", "w61_good_650_1104_1106", "w61_bad_1122", "s2_morning", "s2_evening"]
print("group | n | presses with |turn|>1.0 | medians all: turn sd / slow yaw sd / jumps first 3 s | medians within 1.0 (n) | "
      "clipped to 1.0: turn sd / share at clamp | held >= 4 s (n): turn sd / slow sd / jumps | net heading |deg| per press / per s")
for g in GROUPS:
    P, K = R[g]["presses"], T[g]
    assert len(P) == len(K), g
    rows = []
    for p, k in zip(P, K):
        t, y, tu = np.asarray(k["t"], float), np.asarray(k["y"], float), np.asarray(k["tu"], float)
        tu = np.nan_to_num(tu, nan=np.nanmean(tu))
        clip = np.clip(tu, -1.0, 1.0)
        rows.append(dict(dur=p["dur"], j3=p["j3"], turn_sd=float(np.std(tu)), slow_sd=float(np.nanstd(slow(t, y))),
                         over=bool(np.max(np.abs(tu)) > 1.0), clip_sd=float(np.std(clip)),
                         clip_share=float(np.mean(np.abs(clip) >= 0.999)), yaw=abs(float(y[-1] - y[0])),
                         yaw_rate=abs(float(y[-1] - y[0])) / max(float(t[-1] - t[0]), 1e-6)))
    inside = [r for r in rows if not r["over"]]
    long = [r for r in rows if r["dur"] >= 4.0]
    f = lambda rs, k: med([r[k] for r in rs])
    print(f"{g} | {len(rows)} | {sum(r['over'] for r in rows)} | "
          f"{f(rows, 'turn_sd'):.2f} / {f(rows, 'slow_sd'):.1f} / {f(rows, 'j3'):.2f} | "
          f"{f(inside, 'turn_sd'):.2f} / {f(inside, 'slow_sd'):.1f} / {f(inside, 'j3'):.2f} ({len(inside)}) | "
          f"{f(rows, 'clip_sd'):.2f} / {f(rows, 'clip_share'):.2f} | "
          f"({len(long)}) {f(long, 'turn_sd'):.2f} / {f(long, 'slow_sd'):.1f} / {f(long, 'j3'):.2f} | "
          f"{f(rows, 'yaw'):.1f} / {f(rows, 'yaw_rate'):.1f}")
    under = sum(1 for r in rows if r["clip_sd"] <= 0.40 and r["slow_sd"] <= 19.0)
    print(f"   presses under both lines (clipped turn sd <= 0.40 and slow yaw sd <= 19): {under} of {len(rows)}; "
          f"net heading per press, sorted: {' '.join(f'{r:.0f}' for r in sorted(x['yaw'] for x in rows))}")
