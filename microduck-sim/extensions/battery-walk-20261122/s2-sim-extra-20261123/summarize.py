"""Summarise run_extra.sh outputs: python3 summarize.py <folder> > summary.txt

Speed = dist_x / walk window (trunk world x; the robot starts facing +x, heading change reported beside it).
Start cells: a seed "does not start" when |yaw_walk_deg| < 30 (turn cells) or dist_x < 0.1 m (vx cell) in the 6 s.
Toe-out: mean left/right hip yaw joint angle (deg) in the fwd025 tick logs, walk command + 1 s to its end, walk mode.
q in the tick log is in walk_brain NAMES order (servo IDs 1..14): right_hip_yaw = ID 5 (index 4), left_hip_yaw = ID 10
(index 9).
"""
import json
import math
import os
import sys

D = sys.argv[1]
RUNS = ["bw-s2c-b1", "bw-s2c-b2", "bw-s2c-a1", "bw-s2c-a2"]
SEEDS = range(12)


def row(stem):
    p = os.path.join(D, "out", stem + ".out")
    try:
        lines = [ln for ln in open(p) if ln.startswith("{")]
        return json.loads(lines[-1]) if lines else None
    except OSError:
        return None


def mean(v):
    return sum(v) / len(v) if v else float("nan")


for r in RUNS:
    print(r)
    for cell, ws in (("back04", 10.0), ("back02", 10.0), ("fwd025", 10.0)):
        rs = [row(f"{r}_{cell}_s{k}") for k in SEEDS]
        ok = [x for x in rs if x is not None]
        fell = sum(1 for x in ok if x.get("fell_at") is not None)
        sp = [x["dist_x"] / ws for x in ok if x.get("fell_at") is None and x.get("dist_x") is not None]
        yw = [x["yaw_walk_deg"] for x in ok if x.get("yaw_walk_deg") is not None]
        print(f"  {cell}: runs {len(ok)}/12 falls {fell} speed mean {mean(sp):+.3f} m/s (min {min(sp, default=float('nan')):+.3f} max {max(sp, default=float('nan')):+.3f}) heading change mean {mean(yw):+.1f} deg")
    for cell in ("st_tn", "st_tp", "st_vx"):
        rs = [row(f"{r}_{cell}_s{k}") for k in SEEDS]
        ok = [x for x in rs if x is not None]
        fell = sum(1 for x in ok if x.get("fell_at") is not None)
        if cell == "st_vx":
            vals = [x.get("dist_x") or 0.0 for x in ok]
            stuck = sum(1 for v in vals if v < 0.1)
            print(f"  {cell}: runs {len(ok)}/12 falls {fell} walked < 0.1 m in 6 s: {stuck}/12 (dist mean {mean(vals):.3f} m, min {min(vals, default=float('nan')):.3f})")
        else:
            vals = [x.get("yaw_walk_deg") or 0.0 for x in ok]
            stuck = sum(1 for v in vals if abs(v) < 30)
            print(f"  {cell}: runs {len(ok)}/12 falls {fell} turned < 30 deg in 6 s: {stuck}/12 (turn mean {mean(vals):+.1f} deg, min |turn| {min((abs(v) for v in vals), default=float('nan')):.1f})")
    L, R = [], []
    for k in SEEDS:
        p = os.path.join(D, "ticks", f"{r}_fwd025_s{k}.jsonl")
        if not os.path.exists(p):
            continue
        for ln in open(p):
            t = json.loads(ln)
            if 7.0 <= t["t"] < 16.0 and t.get("mode") == "walk" and "q" in t:
                L.append(math.degrees(t["q"][9]))
                R.append(math.degrees(t["q"][4]))
    print(f"  toe-out fwd025 hip yaw mean L {mean(L):+.1f} deg R {mean(R):+.1f} deg ({len(L)} ticks)")
