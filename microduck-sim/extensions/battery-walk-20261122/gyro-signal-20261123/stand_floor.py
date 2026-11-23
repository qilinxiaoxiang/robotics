"""Gyro white part while the robot stands at zero command, and a floor + slope fit (2026-11-23, robot logs only).

Usage (Mac mini): python stand_floor.py OUT.json > stand_floor_run.txt
Same split as gyro_signal_post.py: white sd^2 = D (rho_m - rho) / (1 + 2 rho_m), D = var(diff(gyro)), rho = lag-1
autocorrelation of diff(gyro), rho_m = that of noise-free sim motion (walk61, from gyro_signal.json).
Stand stretches (zero command, torque on, IMU valid, tilt < 20 deg, gaps < 0.08 s, first 1 s and last 1 s dropped,
>= 3 s kept), three kinds:
  balance  walk mode, policy field "stand" (stand61 or the save's stand policy runs the zero command)
  stepping walk mode, policy field "walk" at zero command (the walk policy stepping in place)
  fixed    mode "stand": open-loop fixed stand pose, KP 400, no policy (legs held by the servos)
Walking stretches: the robot per-stretch rows of gyro_signal_post.json.
Fit per axis: s^2 = floor^2 + K^2 L^2 (L = rms leg speed of the logged dq), duration-weighted least squares on s^2.
"""
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.dirname(HERE)
RHO_M = [a[0] for a in json.load(open(os.path.join(HERE, "gyro_signal.json")))["groups"]
         ["sim_bw-s1-ref-walk61_nonoise_fric1"]["acf_d"]]
COSZ = -math.cos(math.radians(20))

# (pack, policy set) per log; sources: TRAIN-CONTRACT.json robot_result, stability-scorecard-20261122/scorecard.py
LOGS = []
for f in sorted(glob.glob(os.path.join(BASE, "stability-scorecard-20261122", "ref650", "duck_wired_log_app110[46]-*.jsonl"))):
    LOGS.append(("old650", "walk61/stand61", f))
R = os.path.join(BASE, "robot-logs-20261122")
for n in ("app1122-184800", "app1122-192008", "app1122-192543", "app1122-noshift", "app1122-pitch6", "app1122-pitch8",
          "app1122-shift"):
    LOGS.append(("new3000", "walk61/stand61", os.path.join(R, f"duck_wired_log_{n}.jsonl")))
C = os.path.join(BASE, "c1-robot")
LOGS += [("new3000", "C1", os.path.join(C, "duck_wired_log_c1s1-1122.slice.jsonl")),
         ("new3000", "C1", os.path.join(C, "duck_wired_log_c1s1b-1122.slice.jsonl")),
         ("new3000", "C1", os.path.join(C, "duck_wired_log_c1s1b-1122b.slice.jsonl")),
         ("new3000", "C2-s1b", os.path.join(C, "duck_wired_log_c2s1b-1122.slice.jsonl")),
         ("new3000", "C2-s1b", os.path.join(R, "duck_wired_log_hdg1122.jsonl")),
         ("new3000", "C2-s1b", os.path.join(R, "duck_wired_log_bat1122c.jsonl")),
         ("new3000", "C2-s2b", os.path.join(R, "duck_wired_log_c2s2b1122.jsonl"))]


def kind_of(r):
    c = r.get("cmd") or {}
    if any((c.get("vx") or 0, c.get("vy") or 0, c.get("vtheta") or 0)) or not r.get("torque"):
        return None
    if r.get("mode") == "stand":
        return "fixed"
    if r.get("mode") == "walk":
        return {"stand": "balance", "walk": "stepping"}.get(r.get("policy"))
    return None


def stretches(path):
    cur, last_t, key = [], None, None
    with open(path, "rb") as fh:
        for raw in fh:
            if b'"torque": true' not in raw:
                if cur:
                    yield key, cur
                cur, last_t, key = [], None, None
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            k = kind_of(r)
            gb, g = r.get("gb"), r.get("gyro_body")
            ok = k is not None and r.get("imu_valid") and g and gb and r.get("dq") and gb[2] < COSZ
            if not ok or (last_t is not None and r["t"] - last_t > 0.08) or (key is not None and k != key):
                if cur:
                    yield key, cur
                cur, key = [], None
            if ok:
                cur.append((r["t"], g, r["dq"][:10]))
                last_t, key = r["t"], k
            else:
                last_t = None
    if cur:
        yield key, cur


def white(g):
    d = np.diff(g, axis=0)
    out = []
    for a in range(3):
        x = d[:, a] - d[:, a].mean()
        v = float(np.dot(x, x))
        rho = float(np.dot(x[:-1], x[1:]) / v) if v > 0 else -0.5
        D = float(np.var(d[:, a]))
        out.append(math.sqrt(max(0.0, D * (RHO_M[a] - rho) / (1 + 2 * RHO_M[a]))))
    return out, d.std(0).tolist()


def main():
    rows, seen = [], set()
    for pack, pol, path in LOGS:
        if not os.path.exists(path):
            print("MISSING", path, flush=True)
            continue
        n = 0
        for k, S in stretches(path):
            t = np.array([s[0] for s in S])
            m = (t - t[0] >= 1.0) & (t[-1] - t >= 1.0)
            S = [s for s, ok in zip(S, m) if ok]
            if len(S) < 150:
                continue
            key = (pol, round(S[0][0], 1))
            if key in seen:  # overlapping slices of one A7Z log
                continue
            seen.add(key)
            g = np.array([s[1] for s in S], float)
            dq = np.array([s[2] for s in S], float)
            w, dsd = white(g)
            rows.append(dict(pack=pack, policy=pol, kind=k, file=os.path.basename(path), t0=S[0][0],
                             dur=float(S[-1][0] - S[0][0]), leg_rms=float(np.sqrt(np.mean(dq ** 2))),
                             white_sd=w, diff_sd=dsd, gyro_sd=g.std(0).tolist()))
            n += 1
        print(pack, pol, os.path.basename(path), "stand stretches", n, flush=True)
    post = json.load(open(os.path.join(HERE, "gyro_signal_post.json")))
    for p in post["per_stretch"]:
        if p["group"].startswith("robot"):
            pack = "old650" if "old650" in p["group"] else "new3000"
            rows.append(dict(pack=pack, policy=p["group"].split("|")[1], kind="walking", file=p["file"], dur=p["dur"],
                             leg_rms=p["leg_rms"], white_sd=p["white_sd"], diff_sd=p["diff_sd"]))
    res = {"rho_m": RHO_M, "groups": {}, "rows": rows}
    keys = sorted({(r["pack"], r["policy"], r["kind"]) for r in rows})
    for key in keys:
        rr = [r for r in rows if (r["pack"], r["policy"], r["kind"]) == key]
        W = np.array([r["dur"] for r in rr])
        res["groups"]["|".join(key)] = dict(
            seconds=float(W.sum()), stretches=len(rr),
            leg_rms=float(np.average([r["leg_rms"] for r in rr], weights=W)),
            white_sd=[float(np.average([r["white_sd"][a] for r in rr], weights=W)) for a in range(3)],
            white_sd_range=[[float(min(r["white_sd"][a] for r in rr)), float(max(r["white_sd"][a] for r in rr))]
                            for a in range(3)])
    st = [r for r in rows if r["kind"] != "walking"]
    res["stand_white_sd_median"] = [float(np.median([r["white_sd"][a] for r in st])) for a in range(3)]
    res["stand_white_sd_p90"] = [float(np.percentile([r["white_sd"][a] for r in st], 90)) for a in range(3)]
    for kd in ("balance", "fixed", "stepping"):
        s2 = [r for r in st if r["kind"] == kd]
        if s2:
            res[f"{kd}_white_sd_median_p90"] = [[float(np.median([r["white_sd"][a] for r in s2])),
                                                  float(np.percentile([r["white_sd"][a] for r in s2], 90))] for a in range(3)]
            res[f"{kd}_leg_rms_median"] = float(np.median([r["leg_rms"] for r in s2]))
    # fits
    L2 = np.array([r["leg_rms"] ** 2 for r in rows])
    Wt = np.array([r["dur"] for r in rows])
    fits = {}
    for a in range(3):
        y = np.array([r["white_sd"][a] ** 2 for r in rows])
        X = np.vstack([np.ones_like(L2), L2]).T
        sw = np.sqrt(Wt)
        b, *_ = np.linalg.lstsq(X * sw[:, None], y * sw, rcond=None)
        b = np.maximum(b, 0)
        pred = np.sqrt(X @ b)
        ratio = np.array([r["white_sd"][a] for r in rows]) / np.maximum(pred, 1e-6)
        stand_m = np.array([r["kind"] != "walking" for r in rows])
        fits[a] = dict(floor=float(math.sqrt(b[0])), K=float(math.sqrt(b[1])),
                       ratio_obs_fit_p10_p50_p90=np.percentile(ratio, [10, 50, 90]).tolist(),
                       stand_ratio_p10_p50_p90=np.percentile(ratio[stand_m], [10, 50, 90]).tolist(),
                       walk_ratio_p10_p50_p90=np.percentile(ratio[~stand_m], [10, 50, 90]).tolist())
    res["fit_per_axis"] = fits
    # one floor for all axes, per-axis K: least squares over all axes jointly
    Y, XX, WW = [], [], []
    for a in range(3):
        for r in rows:
            row = [1.0, 0, 0, 0]
            row[1 + a] = r["leg_rms"] ** 2
            XX.append(row); Y.append(r["white_sd"][a] ** 2); WW.append(r["dur"])
    XX, Y, WW = np.array(XX), np.array(Y), np.sqrt(np.array(WW))
    b, *_ = np.linalg.lstsq(XX * WW[:, None], Y * WW, rcond=None)
    b = np.maximum(b, 0)
    pred = np.sqrt(XX @ b)
    ratio = Y ** 0.5 / np.maximum(pred, 1e-6)
    n = len(rows)
    res["fit_common_floor"] = dict(floor=float(math.sqrt(b[0])), K=[float(math.sqrt(x)) for x in b[1:]],
                                   ratio_p10_p50_p90_per_axis=[np.percentile(ratio[a * n:(a + 1) * n], [10, 50, 90]).tolist()
                                                               for a in range(3)])
    json.dump(res, open(sys.argv[1], "w"), indent=1)
    f = lambda v: "/".join(f"{x:.3f}" for x in v)
    for k, g in res["groups"].items():
        print(f"{k:38s} {g['seconds']:7.1f}s n={g['stretches']:3d} leg {g['leg_rms']:.2f} white {f(g['white_sd'])}")
    print("stand white sd median", f(res["stand_white_sd_median"]), "p90", f(res["stand_white_sd_p90"]))
    for kd in ("balance", "fixed", "stepping"):
        if f"{kd}_white_sd_median_p90" in res:
            print(kd, res[f"{kd}_white_sd_median_p90"], "leg median", res[f"{kd}_leg_rms_median"])
    for a, x in fits.items():
        print("axis", a, {k: (round(v, 3) if isinstance(v, float) else [round(z, 2) for z in v]) for k, v in x.items()})
    print("common floor", res["fit_common_floor"])


main()
