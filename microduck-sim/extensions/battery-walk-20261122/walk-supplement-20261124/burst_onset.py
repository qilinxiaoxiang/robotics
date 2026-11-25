#!/usr/bin/env python3
"""What starts an action-shaking burst: servo tracking/current, or the policy output?

Read-only on one cached brain log (ducklog cache). For each burst of `ducklog.py bursts` (same burst_list), in the
window 1.0 s before its start to 0.3 s after (walk-mode rows only), find the first:
  (a) leg joint |goal - measured| above its baseline p99 for >= 2 consecutive ticks,
  (b) leg joint |current| above its baseline p99 for >= 2 consecutive ticks,
  (c) action jump > 0.5 on any channel (ducklog's jump definition), and the first on a leg channel,
  (d) body tilt (compare.tilt of gb) > 12 deg.
Baseline: walk mode, nonzero command, more than 1 s from every burst, tilt <= 30 deg.
Goal angle: ducklog.goal_rad with the pos_tick->q offset fitted over all walk rows; measured = q.
Order call: leg action jump vs earliest of (a)/(b); rows within one tick (|row difference| <= 1) are unresolved.
For each (a)/(b) event the driver is tagged: 'goal' if the goal moved more than the joint over the tick into the event,
'joint' otherwise (the joint moved away from its goal).

    ~/.venvs/microduck-dyn/bin/python burst_onset.py [LOG]
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DL = os.path.abspath(os.path.join(HERE, "..", "..", "..", "guide", "firmware", "mac", "ducklog"))
sys.path.insert(0, DL)
_argv, sys.argv = sys.argv, sys.argv[:1]
import ducklog as D  # noqa: E402
sys.argv = _argv
C = D.C

LOG = os.path.join(HERE, "..", "michael-compare-20261124", "logs-evening", "duck_wired_log_app1124-171856.jsonl")
LEG = list(range(10))
PRE, POST, TILT = 1.0, 0.3, 12.0
SHORT = {"right_ankle": "Rank", "right_knee": "Rkne", "right_hip_pitch": "Rhp", "right_hip_roll": "Rhr",
         "right_hip_yaw": "Rhy", "left_ankle": "Lank", "left_knee": "Lkne", "left_hip_pitch": "Lhp",
         "left_hip_roll": "Lhr", "left_hip_yaw": "Lhy", "head_pitch": "Hp", "neck_pitch": "Np", "head_yaw": "Hy",
         "head_roll": "Hr"}


def first_run(over, rows, n=2):
    """First row (index into rows) where `over` (rows x joints) holds for n consecutive ticks; returns (i, joint)."""
    best = None
    for j in range(over.shape[1]):
        o = over[:, j]
        run = np.convolve(o.astype(int), np.ones(n, int), "valid") == n
        idx = np.where(run)[0]
        if len(idx) and (best is None or idx[0] < best[0]):
            best = (int(idx[0]), j)
    return best


def main(path):
    d = D.load(path)
    t, t0 = d["t"], float(d["t_first"])
    walk = d["mode"] == "walk"
    tick = float(np.median(np.diff(t)))
    g, resid = D.goal_rad(d, np.where(walk)[0])
    G = np.full_like(d["q"], np.nan)
    G[walk] = g
    gap = np.abs(G - d["q"])
    cur = np.abs(d["cur"])
    tl = C.tilt(d["gb"])
    da = np.abs(np.diff(d["act"], axis=0))
    jall = np.concatenate([[False], np.isfinite(da).all(axis=1) & (np.nan_to_num(da).max(axis=1) > 0.5)])
    jleg = np.concatenate([[False], np.isfinite(da[:, LEG]).all(axis=1) & (np.nan_to_num(da[:, LEG]).max(axis=1) > 0.5)])
    jch = np.concatenate([[-1], np.argmax(np.nan_to_num(da), axis=1)])
    jchl = np.concatenate([[-1], np.argmax(np.nan_to_num(da[:, LEG]), axis=1)])

    B = D.burst_list(d)["bursts"]
    spans = []
    for b in B:
        s = int(np.argmin(np.abs(t - (t0 + b["log_s"]))))
        e = int(np.argmin(np.abs(t - (t0 + b["log_s"] + b["dur_s"] - 0.02))))
        spans.append((s, e, b))
    nz = np.any(np.round(d["cmd"], 3) != 0, axis=1)
    base = walk & nz & (tl <= 30)
    for s, e, _ in spans:
        base &= ~((t >= t[s] - 1.0) & (t <= t[e] + 1.0))
    P = {k: np.nanpercentile(v[base][:, LEG], [50, 95, 99], axis=0) for k, v in (("gap", gap), ("cur", cur))}
    gth, cth = P["gap"][2], P["cur"][2]

    out = []
    pr = out.append
    pr(f"burst_onset.py: {os.path.basename(path)}  rows {len(t)}  tick median {tick*1000:.1f} ms  "
       f"goal fit residual {np.degrees(resid):.2f} deg  baseline rows {int(base.sum())} ({base.sum()*tick:.1f} s)")
    pr("Baseline (walk, cmd held, >1 s from bursts): |goal-meas| rad p50/p95/p99 ; |cur| mA p50/p95/p99")
    for j in LEG:
        pr(f"  {SHORT[D.NAMES[j]]:4s} gap {P['gap'][0][j]:.3f}/{P['gap'][1][j]:.3f}/{P['gap'][2][j]:.3f}   "
           f"cur {P['cur'][0][j]:4.0f}/{P['cur'][1][j]:4.0f}/{P['cur'][2][j]:4.0f}")
    pr("Per burst, ms from burst start (window -1000..+300, walk rows): gap(a) cur(b) jump-any(c) jump-leg(c) tilt>12(d)")
    tally = {"servo_first": [], "jump_first": [], "unresolved": [], "none": []}
    drivers = {"goal": 0, "joint": 0}
    for n, (s, e, b) in enumerate(spans, 1):
        k = np.where((t >= t[s] - PRE) & (t <= t[s] + POST) & walk)[0]
        ev = {}
        for name, arr, th in (("gap", gap, gth), ("cur", cur, cth)):
            fr = first_run(arr[k][:, LEG] > th, k)
            if fr:
                kk, j = k[fr[0]], LEG[fr[1]]
                dg = np.nansum(np.abs(np.diff(G[kk - 3:kk + 1, j])))
                dm = np.nansum(np.abs(np.diff(d["q"][kk - 3:kk + 1, j])))
                drv = "goal" if dg > dm else "joint"
                drivers[drv] += 1
                ev[name] = (kk, f"{SHORT[D.NAMES[j]]}/{drv}", fr[0] < 2)
        for name, m, ch in (("ja", jall, jch), ("jl", jleg, jchl)):
            i = np.where(m[k])[0]
            if len(i):
                kk = k[i[0]]
                ev[name] = (kk, SHORT[D.NAMES[ch[kk] if name == "ja" else LEG[ch[kk]]]], i[0] < 2)
        i = np.where(tl[k] > TILT)[0]
        if len(i):
            ev["tilt"] = (k[i[0]], "", i[0] < 2)

        def f(x):
            if x not in ev:
                return "  none"
            return f"{'<' if ev[x][2] else ''}{(t[ev[x][0]] - t[s]) * 1000:+.0f}{(' ' + ev[x][1]) if ev[x][1] else ''}"
        sv = [ev[x] for x in ("gap", "cur") if x in ev]
        sv = min(sv, key=lambda z: z[0]) if sv else None
        if "jl" not in ev and sv is None:
            call, key = "none", "none"
        elif "jl" not in ev or (sv is not None and sv[0] < ev["jl"][0] - 1):
            call, key = f"servo first by {(t[ev['jl'][0]] - t[sv[0]]) * 1000:.0f} ms" if "jl" in ev else "servo only", "servo_first"
        elif sv is None or ev["jl"][0] < sv[0] - 1:
            call, key = (f"jump first by {(t[sv[0]] - t[ev['jl'][0]]) * 1000:.0f} ms" if sv else "jump only"), "jump_first"
        else:
            call, key = f"unresolved ({sv[0] - ev['jl'][0]:+d} rows)", "unresolved"
        tally[key].append((n, b["ended"] == "fall"))
        pr(f" {n:2d} {b['log_s']:6.2f} {b['ended'][:4]:4s} gap {f('gap'):>15s}| cur {f('cur'):>15s}| "
           f"any {f('ja'):>10s}| leg {f('jl'):>9s}| tilt {f('tilt'):>5s}| {call}")
    pr("'<' = event in the window's first 2 walk rows: already over threshold there, true onset may be earlier.")
    pr(f"Driver of the 3 ticks into each gap/current event: goal moved more {drivers['goal']}, joint moved more {drivers['joint']}.")
    pr("Totals (leg action jump vs earliest gap/current event; |rows| <= 1 unresolved):")
    for key in ("servo_first", "jump_first", "unresolved", "none"):
        v = tally[key]
        pr(f"  {key:11s} all {len(v):2d}  falls {sum(x[1] for x in v)}/4   bursts {[x[0] for x in v]}")
    bmax = np.nanmax(cur[np.concatenate([np.arange(s, e + 1) for s, e, _ in spans])][:, LEG], axis=0)
    basemax = np.nanmax(cur[base][:, LEG], axis=0)
    ratio = bmax / basemax
    top = np.argsort(-ratio)[:3]
    pr("Peak |current| inside bursts vs baseline max (top 3 ratio): " + "; ".join(
        f"{SHORT[D.NAMES[LEG[j]]]} {bmax[j]:.0f}/{basemax[j]:.0f} mA = {ratio[j]:.2f}" for j in top))
    pr("Burst starts (s): " + " ".join(f"{b['log_s']:.2f}" for _, _, b in spans))
    print("\n".join(out))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else LOG)
