"""Group table, separation test, evening veer anatomy and sim comparison from res.json / res_ticks.json
(straight_stability.py output). Runs anywhere. Usage: python summarize.py > tables.txt"""
import json
import os

import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
R = json.load(open(os.path.join(H, "res.json")))
T = json.load(open(os.path.join(H, "res_ticks.json")))
GOOD, GOOD650 = "w61_good_1117_1121", "w61_good_650_1104_1106"
BAD = ("w61_bad_1122", "s2_morning", "s2_evening")
ROBOT = (GOOD, GOOD650) + BAD
SIMG = ("sim_s2_caseP_918", "sim_w61_caseM_918", "sim_s2_check1_mu1_918")
SLOW = 0.3  # half window, s: slow yaw rate = heading change over 0.6 s (about two gait cycles)


def slow(t, x, half=SLOW, diff=True):
    t, x = np.asarray(t, float), np.asarray(x, float)
    lo = np.searchsorted(t, t - half)
    hi = np.clip(np.searchsorted(t, t + half, side="right") - 1, 0, len(t) - 1)
    if diff:
        dt = t[hi] - t[lo]
        return np.where(dt > 0.3, (x[hi] - x[lo]) / np.where(dt > 0, dt, 1), np.nan)
    c = np.concatenate([[0], np.cumsum(x)])
    return (c[hi + 1] - c[lo]) / (hi - lo + 1)


def add_slow(g, presses, ticks):
    for p, k in zip(presses, ticks):
        t = np.array(k["t"], float)
        y = np.array(k["y"], float)
        sr = slow(t, y)
        p["slow_sd"] = float(np.nanstd(sr))
        p["slow_peak"] = float(np.nanmax(np.abs(sr)))
        p["abs_yaw_mean"] = abs(p["yaw_mean"]) if p.get("yaw_mean") is not None else None
        if p.get("half_L") and p.get("half_R"):
            p["half_asym"] = p["half_L"] - p["half_R"]
        p["step_period"] = 1 / p["step_hz"] if p.get("step_hz") else None


for g in ROBOT:
    add_slow(g, R[g]["presses"], T[g])
for g in SIMG:
    add_slow(g, R[g]["presses"], T[g])

KEYS = [("dur", "dur s"), ("j3", "jumps/s first 3 s"), ("jall", "jumps/s press"), ("yaw_mean", "yaw rate mean deg/s"),
        ("abs_yaw_mean", "|yaw rate mean|"), ("yaw_sd", "yaw rate sd (0.2 s) deg/s"), ("yaw_peak", "yaw rate peak (0.2 s)"),
        ("slow_sd", "slow yaw rate sd (0.6 s)"), ("slow_peak", "slow yaw rate peak (0.6 s)"),
        ("turn_mean", "turn mean rad/s"), ("turn_sd", "turn sd"), ("turn_peak", "|turn| peak"),
        ("frac_turn_gt035", "share |turn|>0.35"), ("frac_turn_ge1", "share |turn|>=1.0"),
        ("roll_sd", "roll sd deg"), ("pitch_sd", "pitch sd deg"), ("step_period", "step period s (1/step_hz)"),
        ("half_L", "L-swing half cycle s"), ("half_R", "R-swing half cycle s"), ("half_asym", "half L - R s")]


def vals(g, k, window=None):
    return [p[k] for p in R[g]["presses"] if p.get(k) is not None and (window is None or p.get("window") == window)]


def fmt(v):
    if not v:
        return "n0"
    return f"med {np.median(v):.2f} [{min(v):.2f},{max(v):.2f}]"


print("Robot straight presses (vx 0.25, >= 1 s), n per group:", {g: len(R[g]["presses"]) for g in ROBOT})
print("other-vx straight presses skipped:", {g: R[g].get("other_vx_straight") for g in ROBOT})
for k, lab in KEYS:
    line = f"{lab:28s}"
    for g in ROBOT:
        line += f" | {g[:14]} {fmt(vals(g, k))}"
    g0 = vals(GOOD, k)
    sep, sep650 = [], []
    for b in BAD:
        bv = vals(b, k)
        if g0 and bv:
            sep.append("hi" if min(bv) > max(g0) else "lo" if max(bv) < min(g0) else "-")
            g1 = g0 + vals(GOOD650, k)
            sep650.append("hi" if min(bv) > max(g1) else "lo" if max(bv) < min(g1) else "-")
    print(line + f" || sep vs good(bad1122,am,pm) {sep} with650 {sep650}")
print()
print("Press-level fit yaw_mean = a + b * turn_mean (feedback-confounded):")
for g in ROBOT + SIMG:
    x, y = np.array(vals(g, "turn_mean")), np.array(vals(g, "yaw_mean"))
    if len(x) >= 3 and np.std(x) > 1e-6:
        b, a = np.polyfit(x, y, 1)
        print(f"  {g}: n {len(x)} a {a:+.1f} deg/s b {b:+.1f} deg/s per rad/s; tick reg {R[g].get('reg')}")
print()
print("Sim windows (whole = 20 s or 15 s walk, first5 = first 5 s):")
for g in SIMG:
    for w in ("whole", "first5"):
        line = f"  {g} {w}:"
        for k, lab in KEYS:
            v = vals(g, k, w)
            if v:
                line += f" {k} {np.median(v):.2f}[{min(v):.2f},{max(v):.2f}]"
        print(line)
print()
print("Evening presses, slow-signal anatomy (yaw from quaternion, + left; turn + left):")
for p, k in zip(R["s2_evening"]["presses"], T["s2_evening"]):
    t = np.array(k["t"], float)
    y = np.array(k["y"], float)
    tu = np.array([np.nan if v is None else v for v in k["tu"]], float)
    yr = np.array([np.nan if v is None else v for v in k["yr"]], float)
    sr = slow(t, y)
    st = slow(t, np.nan_to_num(tu, nan=np.nanmean(tu)), diff=False)
    on = next((t[i] for i in range(len(t)) if abs(y[i]) > 5), None)
    dev = next((t[i] for i in range(len(t)) if abs(tu[i] - tu[0]) > 0.1), None)
    ok = np.isfinite(sr) & np.isfinite(st)
    a = (st[ok] - st[ok].mean()) / (st[ok].std() or 1)
    b = (sr[ok] - sr[ok].mean()) / (sr[ok].std() or 1)
    best = (0, 0.0)
    for L in range(-50, 51):
        c = float(np.mean(a[:len(a) - L] * b[L:])) if L >= 0 else float(np.mean(a[-L:] * b[:len(b) + L]))
        if abs(c) > abs(best[1]):
            best = (L, c)
    first05 = t < 0.5
    near0 = np.abs(tu) < 0.1
    seg = []
    for t0, t1 in ((0, 0.5), (0.5, 1.0), (1.0, 2.0), (2.0, 3.0), (3.0, 6.0)):
        m = (t >= t0) & (t < t1)
        if m.sum() > 5:
            seg.append(f"{t0:.1f}-{t1:.1f}s yaw {y[m][-1] - y[m][0]:+.1f}deg turn {np.nanmean(tu[m]):+.2f}")
    print(f"  t0 {p['t0']} dur {p['dur']} yaw {p['yaw_deg']:+.1f} trim {p['trim']} turn start {tu[0]:+.3f} "
          f"min {np.nanmin(tu):+.2f} max {np.nanmax(tu):+.2f}; |yaw|>5 deg at {on} s, turn moved 0.1 at {dev} s; "
          f"yaw first 0.5 s {y[first05][-1]:+.1f} deg; xcorr slow turn->slow yaw rate best lag {best[0] * 0.02:+.2f} s r {best[1]:+.2f}; "
          f"yaw rate on ticks |turn|<0.1: {np.nanmean(yr[near0]) if near0.sum() > 5 else None} (n {int(near0.sum())})")
    print("     " + "; ".join(seg))
