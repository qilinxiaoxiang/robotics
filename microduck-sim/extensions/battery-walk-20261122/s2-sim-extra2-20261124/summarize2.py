"""Summarise run_extra2.sh outputs: python3 summarize2.py <folder> > summary.txt

Started (same criterion as s2-sim-extra-20261123/summarize.py): a turn seed starts when |yaw_walk_deg| >= 30 in the
6 s of command; the vx seed starts when dist_x >= 0.1 m.
First step (same definition as robot-logs-20261123/s2-routine/turn_start_table.py, so sim and robot compare): t0 = the
first tick at or after the command (t >= 6.0) whose brain turn input |turn| > 0.05 (vx cell: t = 6.0); first step = first
time after t0 that the trunk roll (from gb) leaves a 2 deg band around its mean over the 15 ticks before t0.
Input max = largest |turn| (the brain's turn input to the policy) during the command.
"""
import json
import math
import os
import statistics
import sys

D = sys.argv[1]
SUF = sys.argv[2] if len(sys.argv) > 2 else ""  # "_sm" for the smoothed-command cells (run_sm.sh)
RUNS = ["bw-s2c-b1", "bw-s2c-b2"]
CELLS = [("st_tn", "right -0.5"), ("st_tp", "left +0.5"), ("st_tn10", "right -1.0"), ("st_tp10", "left +1.0"),
         ("st_vx", "straight vx 0.25")]
SEEDS = range(12)
WALK_AT, WALK_S = 6.0, 6.0


def row(stem):
    try:
        lines = [ln for ln in open(os.path.join(D, "out", stem + ".out")) if ln.startswith("{")]
        return json.loads(lines[-1]) if lines else None
    except OSError:
        return None


def roll(g):
    return math.degrees(math.atan2(g[1], -g[2]))


def ticks(stem, turn_cell):
    rows = []
    try:
        for ln in open(os.path.join(D, "ticks", stem + ".jsonl")):
            r = json.loads(ln)
            if r.get("gb") is not None:
                rows.append(r)
    except OSError:
        return None, None
    i0 = None
    for i, r in enumerate(rows):
        if r["t"] >= WALK_AT - 1e-6 and (not turn_cell or abs(r.get("turn", 0) or 0) > 0.05):
            i0 = i
            break
    if i0 is None or i0 < 15:
        return None, 0.0
    r0 = sum(roll(r["gb"]) for r in rows[i0 - 15:i0]) / 15
    t0, first, smax = rows[i0]["t"], None, 0.0
    for r in rows[i0:]:
        if r["t"] >= WALK_AT + WALK_S:
            break
        smax = max(smax, abs(r.get("turn", 0) or 0))
        if first is None and abs(roll(r["gb"]) - r0) > 2.0:
            first = r["t"] - t0
    return first, smax


for r in RUNS:
    print(r)
    for cell, label in CELLS:
        turn_cell = cell != "st_vx"
        started, n, fell, firsts, never, smaxes, vals = 0, 0, 0, [], 0, [], []
        for k in SEEDS:
            stem = f"{r}_{cell}{SUF}_s{k}"
            x = row(stem)
            if x is None:
                continue
            n += 1
            fell += x.get("fell_at") is not None
            v = (x.get("yaw_walk_deg") or 0.0) if turn_cell else (x.get("dist_x") or 0.0)
            vals.append(v)
            started += (abs(v) >= 30) if turn_cell else (v >= 0.1)
            f, sm = ticks(stem, turn_cell)
            if f is None:
                never += 1
            else:
                firsts.append(f)
            if sm is not None:
                smaxes.append(sm)
        if n == 0:
            continue
        med = f"{statistics.median(firsts):.2f} s" if firsts else "n/a"
        unit = "deg" if turn_cell else "m"
        print(f"  {cell} ({label}): started {started}/{n} falls {fell} | {'turn' if turn_cell else 'dist'} mean "
              f"{(sum(vals) / len(vals)) if vals else float('nan'):+.2f} {unit}, min |.| "
              f"{min((abs(v) for v in vals), default=float('nan')):.2f} | first step median {med} "
              f"(min {min(firsts, default=float('nan')):.2f} max {max(firsts, default=float('nan')):.2f}, never {never}) "
              f"| input max median {statistics.median(smaxes) if smaxes else float('nan'):.2f} "
              f"(max {max(smaxes, default=float('nan')):.2f})")
