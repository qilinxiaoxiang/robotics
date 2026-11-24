"""S2 robot trial of one policy: straight presses with the S2 pass-line measures, every press by command, and attempts().
Runs on the Mac mini. Usage: python analyse.py LOG.jsonl OUT_PREFIX"""
import json
import os
import sys

import numpy as np

EM = os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122")
sys.path.insert(0, os.path.join(EM, "straight-stability-20261123"))
import straight_stability as ss  # noqa: E402

LOG, PRE = sys.argv[1], sys.argv[2]


def slow(t, x, half=0.3):
    t, x = np.asarray(t, float), np.asarray(x, float)
    lo = np.searchsorted(t, t - half)
    hi = np.clip(np.searchsorted(t, t + half, side="right") - 1, 0, len(t) - 1)
    dt = t[hi] - t[lo]
    return np.where(dt > 0.3, (x[hi] - x[lo]) / np.where(dt > 0, dt, 1), np.nan)


out = {}
P, ov = ss.robot_log(LOG)
for d in P:
    sr = slow(d["_t"], d["_y"])
    d["slow_sd"] = round(float(np.nanstd(sr)), 1) if np.isfinite(sr).any() else None
pr = [ss.strip(d) for d in P]
out["straight_presses"] = pr
out["other_vx_straight"] = ov


def med(k, rows):
    v = [p[k] for p in rows if p.get(k) is not None]
    return round(float(np.median(v)), 3) if v else None


long5 = [p for p in pr if p["dur"] >= 5.0 and not p["fell"]]
for lab, rows in (("all_ge1s", pr), ("held_ge5s", long5)):
    out["median_" + lab] = dict(n=len(rows), j3=med("j3", rows), slow_sd=med("slow_sd", rows), turn_sd=med("turn_sd", rows),
                                frac_turn_ge1_max=max([p.get("frac_turn_ge1") or 0 for p in rows], default=None),
                                abs_yaw_mean=round(float(np.median([abs(p["yaw_mean"]) for p in rows if p.get("yaw_mean") is not None])), 2) if rows else None,
                                fell=sum(p["fell"] for p in rows))

# every press, by command
rows = ss.load(LOG)
runs, cur = [], None
for r in rows:
    c = r.get("cmd") or {}
    if ss.ra.nz(c):
        key = (round(float(c.get("vx") or 0), 3), round(float(c.get("vy") or 0), 3), round(float(c.get("vtheta") or 0), 3))
        if cur and r["t"] - cur[1] <= 0.1 and key == cur[2]:
            cur[1] = r["t"]
        else:
            if cur:
                runs.append(cur)
            cur = [r["t"], r["t"], key]
if cur:
    runs.append(cur)
t_start = rows[0]["t"] if rows else 0
out["presses_by_command"] = [dict(t=round(a - t_start, 1), dur=round(b - a + 0.02, 2), vx=k[0], vy=k[1], vtheta=k[2]) for a, b, k in runs]

A = ss.C.attempts(LOG)
keep = ("kind", "outcome", "dur", "presses", "policy", "max_tilt")
out["attempts"] = [dict({k: a.get(k) for k in keep}, t=round(a["t0"] - t_start, 1),
                        fall_t=round(a["fall"]["t"], 2) if a.get("fall") else None) for a in A]
json.dump(out, open(PRE + "_result.json", "w"), indent=1, default=float)
print(json.dumps({k: v for k, v in out.items() if k.startswith("median")}, indent=1))
print("straight presses:", [(p["t0"], p["dur"], p["j3"], p.get("slow_sd"), p.get("turn_sd"), p.get("frac_turn_ge1"), p.get("yaw_mean"), p["fell"]) for p in pr])
from collections import Counter
print("presses by command:", Counter((p["vx"], p["vy"], p["vtheta"]) for p in out["presses_by_command"]))
print("attempts:", Counter((a["kind"], a["outcome"]) for a in out["attempts"]))
for a in out["attempts"]:
    print("  ", a)
