"""Straight-walk stability per press, robot and sim, read-only on existing logs (2026-11-23).
Runs on the Mac mini. Usage: python straight_stability.py OUT.json
Robot press: walk mode, nonzero command, same (vx, vy, vtheta) key, ticks <= 0.1 s apart (nohip_extra.py rule);
straight = vx 0.25 (+-0.005), vy 0, vtheta 0; rows cut at a fall onset minus fa.LEAD_END (IMU tilt > 30 deg, c1.attempts);
kept when >= 1.0 s of rows remain. Jumps: fa.jumps_per_s / fa.first_metrics (action change > 0.5 rad on one joint in
one tick). Yaw: gap_metrics.robot_yaw (BNO quaternion about world up, + = left); rate = centred 0.2 s difference.
Cross-check: integral of gyro_body z. Turn: the row's `turn` (trim + heading hold; what the brain handed the command
builder; clipped to +-1.0 into the observation from 2026-11-22, +-2.0 TURN_MAX before). Step: knee difference
q[6]-q[1] zero crossings (gap_metrics step_hz rule); half cycles with q[6] > q[1] (left knee more bent, left swing
proxy) and the other sign (right swing proxy), medians.
Sim: tick logs of noisy_check / brain_sim_check (case M/P form, 918 g body); window from the first policy=walk tick
for walk_s seconds, cut at tilt > 30 deg minus LEAD_END; yaw from the integral of gyro_body z (no quaternion in the
tick log)."""
import glob
import json
import math
import os
import sys

import numpy as np

EM = os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122")
sys.path.insert(0, os.path.join(EM, "fall-anatomy-20261123"))
sys.path.insert(0, os.path.join(EM, "gap-c2-20261122"))
import fall_anatomy as fa  # noqa: E402
from gap_metrics import robot_yaw  # noqa: E402

C, ra = fa.c1, fa.ra
RAW = os.path.expanduser("~/duck-walks/raw/duck_wired_log_")
RL = os.path.join(EM, "robot-logs-20261123")
GROUPS = {
    "w61_good_1117_1121": [RAW + s + ".jsonl" for s in (
        "app1117-163111", "app1117-192353", "app1117-204457", "app1117-nooffset", "app1119-174443", "walk61",
        "w61apptest", "w61apptest2", "w61appball", "w61appball2", "w61appball3", "w61appball4", "walk611121-193057")],
    "w61_good_650_1104_1106": [RAW + s + ".jsonl" for s in (
        "app1104-105329", "app1104-111127", "app1106-135049", "app1106-140057", "app1106-140704", "app1106-154805")],
    "w61_bad_1122": [RAW + s + ".jsonl" for s in (
        "app1122-184800", "app1122-192008", "app1122-192543", "app1122-noshift", "app1122-pitch6", "app1122-pitch8",
        "app1122-shift")],
    "s2_morning": [os.path.join(RL, "seed2", "log_trim.jsonl")],
    "s2_evening": [os.path.join(RL, "seed2-nohip", "duck_wired_log_app1123-nohip-165437.jsonl")],
}
SIM = {
    "sim_s2_caseP_918": (sorted(glob.glob(os.path.join(EM, "w918-screen-20261123", "fa_ticks", "bw-s1-cur-s2_FPg20cell_s*.jsonl"))), 20.0),
    "sim_w61_caseM_918": (sorted(glob.glob(os.path.join(EM, "w918-anchors-20261123", "fa_ticks", "bw-s1-ref-walk61_FOg20cell_s*.jsonl"))), 20.0),
    "sim_s2_check1_mu1_918": (sorted(glob.glob(os.path.join(EM, "w918-screen-20261123", "sim", "s2shiftB_mu1.0_s*.jsonl"))), 15.0),
}
KEEP = ("t", "mode", "cmd", "gb", "action", "q", "quat", "gyro_body", "turn", "yaw_trim", "torque", "policy")


def load(path):
    rows = []
    for r in C.robot_rows(path):
        if r.get("mode") == "walk":
            rows.append({k: r.get(k) for k in KEEP})
    rows.sort(key=lambda r: r["t"])
    return rows


def rate(t, y, half=0.1):
    t, y = np.asarray(t, float), np.asarray(y, float)
    lo = np.searchsorted(t, t - half)
    hi = np.clip(np.searchsorted(t, t + half, side="right") - 1, 0, len(t) - 1)
    dt = t[hi] - t[lo]
    out = np.where(dt > 0.05, (y[hi] - y[lo]) / np.where(dt > 0, dt, 1), np.nan)
    return out


def halves(t, x):
    x = x - x.mean()
    s = np.sign(x)
    idx = np.where(s[1:] != s[:-1])[0]
    pos, neg = [], []
    for a, b in zip(idx[:-1], idx[1:]):
        d = t[b] - t[a]
        (pos if x[a + 1] > 0 else neg).append(d)
    return pos, neg


def metrics(W, robot=True):
    t = np.array([r["t"] for r in W], float)
    d = dict(dur=round(float(t[-1] - t[0] + 0.02), 2))
    m = fa.first_metrics(W, t[0], t[-1] + 0.02, robot)
    d["j3"] = m.get("jumps_s")
    d["jall"] = fa.jumps_per_s(W)
    p, ro = fa.pr([r["gb"] for r in W])
    d["pitch_sd"], d["roll_sd"] = round(float(p.std()), 2), round(float(ro.std()), 2)
    d["pitch_mean"] = round(float(p.mean()), 2)
    gz = np.array([(r.get("gyro_body") or [0, 0, 0])[2] for r in W], float)
    gint = np.degrees(np.concatenate([[0], np.cumsum(gz[:-1] * np.diff(t))]))
    if robot:
        y = np.array(robot_yaw(W), float)
        d["gyro_int_deg"] = round(float(gint[-1]), 1)
    else:
        y = gint
    yr = rate(t, y)
    ok = ~np.isnan(yr)
    d["yaw_deg"] = round(float(y[-1] - y[0]), 1)
    d["yaw_mean"] = round(float((y[-1] - y[0]) / (t[-1] - t[0])), 1) if t[-1] > t[0] else None
    d["yaw_sd"] = round(float(np.nanstd(yr)), 1)
    d["yaw_peak"] = round(float(np.nanmax(np.abs(yr))), 1)
    tu = np.array([r.get("turn") if r.get("turn") is not None else np.nan for r in W], float)
    if np.isfinite(tu).any():
        d["turn_mean"], d["turn_sd"] = round(float(np.nanmean(tu)), 3), round(float(np.nanstd(tu)), 3)
        d["turn_peak"] = round(float(np.nanmax(np.abs(tu))), 3)
        d["turn_start"] = round(float(tu[np.isfinite(tu)][0]), 3)
        d["frac_turn_gt035"] = round(float(np.nanmean(np.abs(tu) > 0.35)), 2)
        d["frac_turn_ge1"] = round(float(np.nanmean(np.abs(tu) >= 0.999)), 2)
    tr = [r.get("yaw_trim") for r in W if r.get("yaw_trim") is not None]
    d["trim"] = round(float(tr[0]), 3) if tr else None
    if d["dur"] >= 1.0:
        x = np.array([r["q"][6] - r["q"][1] for r in W], float)
        xc = x - x.mean()
        zc = int((np.sign(xc[1:]) != np.sign(xc[:-1])).sum())
        d["step_hz"] = round(zc / 2 / d["dur"], 2)
        pos, neg = halves(t, x)
        d["half_L"] = round(float(np.median(pos)), 3) if pos else None
        d["half_R"] = round(float(np.median(neg)), 3) if neg else None
    # cross-correlation turn vs yaw rate (deg/s), lag in ticks; + lag = yaw rate follows turn
    if np.isfinite(tu).all() and ok.sum() > 60 and np.std(tu) > 1e-6:
        a = (tu - tu.mean()) / tu.std()
        b = np.where(ok, yr, np.nanmean(yr))
        b = (b - b.mean()) / (b.std() or 1)
        best = None
        for L in range(-25, 26):
            if L >= 0:
                c = float(np.mean(a[:len(a) - L] * b[L:]))
            else:
                c = float(np.mean(a[-L:] * b[:len(b) + L]))
            if best is None or abs(c) > abs(best[1]):
                best = (L, c)
        d["xc_lag_ticks"], d["xc_r"] = best[0], round(best[1], 2)
        d["xc_r0"] = round(float(np.mean(a * b)), 2)
    d["_t"], d["_yr"], d["_tu"], d["_y"] = t - t[0], yr, tu, y - y[0]
    return d


def robot_log(path):
    rows = load(path)
    falls = [a["t0"] + a["fall"]["t"] for a in C.attempts(path) if a.get("fall")]
    runs, cur = [], None
    for r in rows:
        c = r.get("cmd") or {}
        if ra.nz(c):
            key = (round(float(c.get("vx") or 0), 3), round(float(c.get("vy") or 0), 3), round(float(c.get("vtheta") or 0), 3))
            if cur and r["t"] - cur[1] <= 0.1 and key == cur[2]:
                cur[1] = r["t"]
            else:
                if cur:
                    runs.append(tuple(cur))
                cur = [r["t"], r["t"], key]
    if cur:
        runs.append(tuple(cur))
    out, other_vx = [], 0
    for i, (t0, t1, k) in enumerate(runs):
        vx, vy, vt = k
        if not (vx > 0 and vy == 0 and vt == 0):
            continue
        if abs(vx - 0.25) > 0.005:
            other_vx += 1
            continue
        nxt = runs[i + 1][0] if i + 1 < len(runs) else 1e18
        fall = next((ft for ft in falls if t0 <= ft < nxt), None)
        end = min(t1 + 0.02, fall - fa.LEAD_END) if fall else t1 + 0.02
        W = [r for r in rows if t0 <= r["t"] < end and r.get("gb") and r.get("action") is not None and ra.nz(r.get("cmd"))]
        if len(W) < 50 or W[-1]["t"] - W[0]["t"] < 0.98:
            continue
        d = metrics(W, True)
        d.update(log=os.path.basename(path).replace("duck_wired_log_", ""), t0=round(t0, 2),
                 fell=bool(fall and fall < t1 + 3.0))
        out.append(d)
    return out, other_vx


def sim_log(path, walk_s):
    R = [json.loads(l) for l in open(path)]
    W0 = next((i for i, r in enumerate(R) if r.get("policy") == "walk"), None)
    if W0 is None:
        return []
    ts = R[W0]["t"]
    W = []
    for r in R[W0:]:
        if r["t"] >= ts + walk_s or not r.get("gb"):
            break
        p, ro = fa.pr([r["gb"]])
        if math.hypot(p[0], ro[0]) > 30:
            W = [w for w in W if w["t"] < r["t"] - fa.LEAD_END]
            break
        if r.get("action") is not None:
            W.append(r)
    if len(W) < 50:
        return []
    res = []
    for lab, lo, hi in (("whole", 0, 1e9), ("first5", 0, 5.0)):
        S = [r for r in W if lo <= r["t"] - ts < hi]
        d = metrics(S, False)
        d.update(log=os.path.basename(path), window=lab)
        res.append(d)
    return res


def strip(d):
    return {k: v for k, v in d.items() if not k.startswith("_")}


def main():
    OUT = sys.argv[1]
    res, ticks = {}, {}
    for g, paths in GROUPS.items():
        P, ov = [], 0
        for p in paths:
            if not os.path.exists(p):
                print("MISSING", p, flush=True)
                continue
            o, n = robot_log(p)
            P += o
            ov += n
            print(g, os.path.basename(p), len(o), flush=True)
        # tick pool for the turn -> yaw-rate regression
        T = np.concatenate([d["_tu"] for d in P]) if P else np.array([])
        Y = np.concatenate([d["_yr"] for d in P]) if P else np.array([])
        ok = np.isfinite(T) & np.isfinite(Y)
        reg = None
        if ok.sum() > 100:
            b, a = np.polyfit(T[ok], Y[ok], 1)
            near0 = ok & (np.abs(T) < 0.1)
            reg = dict(a_dps_at_turn0=round(float(a), 1), b_dps_per_rad=round(float(b), 1), n_ticks=int(ok.sum()),
                       yaw_rate_when_turn_abs_lt01=round(float(np.mean(Y[near0])), 1) if near0.sum() > 20 else None,
                       n_ticks_turn_abs_lt01=int(near0.sum()))
        res[g] = dict(presses=[strip(d) for d in P], other_vx_straight=ov, reg=reg)
        ticks[g] = [dict(log=d["log"], t0=d["t0"], t=np.round(d["_t"], 3).tolist(),
                         yr=[None if not np.isfinite(v) else round(float(v), 1) for v in d["_yr"]],
                         tu=[None if not np.isfinite(v) else round(float(v), 3) for v in d["_tu"]],
                         y=np.round(d["_y"], 1).tolist()) for d in P]
    for g, (paths, ws) in SIM.items():
        P = []
        for p in paths:
            P += sim_log(p, ws)
        res[g] = dict(presses=[strip(d) for d in P])
        ticks[g] = [dict(log=d["log"], window=d["window"], t=np.round(d["_t"], 3).tolist(),
                         yr=[None if not np.isfinite(v) else round(float(v), 1) for v in d["_yr"]],
                         tu=[None if not np.isfinite(v) else round(float(v), 3) for v in d["_tu"]],
                         y=np.round(d["_y"], 1).tolist()) for d in P]
        print(g, len(P), flush=True)
    json.dump(ticks, open(OUT.replace(".json", "_ticks.json"), "w"))
    json.dump(res, open(OUT, "w"), indent=0, default=float)


if __name__ == "__main__":
    main()
