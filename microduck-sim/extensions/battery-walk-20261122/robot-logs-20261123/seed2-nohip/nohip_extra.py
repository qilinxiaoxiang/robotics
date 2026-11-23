"""Seed-2 no-hip-shift trial (2026-11-23 16:54 brain): per-press table, straight-walk sway/yaw, stand pitch, stalls,
open-loop stand segments. Read-only, runs on the Mac mini; the same code is run on this morning's seed2 log_trim.jsonl
so both columns come from one definition.
Usage: python nohip_extra.py LOG.jsonl OUT.out RESULT.json
Uses c1_robot_vs_sim.attempts / robot_segments, fall_anatomy first_metrics / jumps_per_s / pr, yardstick.feats.
Yaw: heading change about world z from the IMU quaternion (R(t) R(t0)^T), + = left (CCW from above); cross-checked
with the integral of gyro_body z (rad/s, + = left assumed)."""
import json
import math
import os
import re
import sys
import time

import numpy as np

EM = os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122")
sys.path.insert(0, os.path.join(EM, "fall-anatomy-20261123"))
sys.path.insert(0, os.path.join(EM, "model-yardstick-20261123"))
import fall_anatomy as fa  # noqa: E402
import yardstick as Y  # noqa: E402

C, ra = fa.c1, fa.ra
LOG, OUT, RES = sys.argv[1], sys.argv[2], sys.argv[3]
hms = lambda t: time.strftime("%H:%M:%S", time.localtime(t)) + ".%02d" % int((t % 1) * 100)  # noqa: E731


def qmat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def heading_series(rows):
    """Unwrapped heading change (deg) about world z relative to the first row."""
    Q = [r for r in rows if r.get("quat")]
    if len(Q) < 2:
        return None, None
    R0 = qmat(Q[0]["quat"])
    h = []
    for r in Q:
        D = qmat(r["quat"]) @ R0.T
        h.append(math.atan2(D[1, 0], D[0, 0]))
    h = np.degrees(np.unwrap(np.array(h)))
    return np.array([r["t"] for r in Q]), h


def trim(rows):
    acc = np.array([r["acc"] for r in rows if r.get("acc") and r.get("gb")], float)
    gb = np.array([r["gb"] for r in rows if r.get("acc") and r.get("gb")], float)
    if not len(acc):
        return None
    u = acc / np.linalg.norm(acc, axis=1, keepdims=True)
    raw = -np.degrees(np.arctan2(u[:, 1], u[:, 0]))
    pol = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2]))
    return float(np.median(raw - pol))


rows = list(C.robot_rows(LOG))
rows.sort(key=lambda r: r["t"])

# ---- IMU stalls: contiguous rows with imu_age > 0.2 s (or imu_valid False) outside monitor; and log gaps > 0.2 s
stalls, cur = [], None
for r in rows:
    bad = (r.get("imu_age") or 0) > 0.2 or r.get("imu_valid") is False
    if bad:
        if cur is None:
            cur = dict(t0=r["t"], t1=r["t"], age=r.get("imu_age") or 0, mode=r.get("mode"))
        cur["t1"] = r["t"]; cur["age"] = max(cur["age"], r.get("imu_age") or 0)
    elif cur is not None:
        stalls.append(cur); cur = None
if cur:
    stalls.append(cur)
gaps = [(rows[i]["t"], rows[i + 1]["t"] - rows[i]["t"]) for i in range(len(rows) - 1) if rows[i + 1]["t"] - rows[i]["t"] > 0.2]

# ---- falls (IMU tilt > 30 deg decides) from attempts
A = list(C.attempts(LOG))
falls = [(a["t0"] + a["fall"]["t"], a["fall"]["dir"]) for a in A if a.get("fall")]

# ---- brain STOP events: walk -> stand transitions in the log
stops = []
for i in range(1, len(rows)):
    if rows[i - 1].get("mode") == "walk" and rows[i].get("mode") == "stand":
        stops.append(rows[i]["t"])

# ---- press runs (same rule as s1_trial.press_runs)
runs, cur = [], None
for r in rows:
    c = r.get("cmd") or {}
    if r.get("mode") == "walk" and ra.nz(c):
        key = (round(float(c.get("vx") or 0), 3), round(float(c.get("vy") or 0), 3), round(float(c.get("vtheta") or 0), 3))
        if cur and r["t"] - cur[1] <= 0.1 and key == cur[2]:
            cur[1] = r["t"]
        else:
            if cur:
                runs.append(tuple(cur))
            cur = [r["t"], r["t"], key]
if cur:
    runs.append(tuple(cur))


def kind(k):
    vx, vy, vt = k
    if vx > 0 and not vy and not vt:
        return "straight"
    if not vx and not vy and vt > 0:
        return "left"
    if not vx and not vy and vt < 0:
        return "right"
    return "other"


presses = []
for i, (t0, t1, k) in enumerate(runs):
    nxt = runs[i + 1][0] if i + 1 < len(runs) else 1e18
    fall = next(((ft, d) for ft, d in falls if t0 <= ft < nxt), None)
    stop = next((s for s in stops if t0 <= s < nxt), None)
    end = min(t1 + 0.02, fall[0] - fa.LEAD_END) if fall else t1 + 0.02
    W = [r for r in rows if t0 <= r["t"] < end and r.get("mode") == "walk" and r.get("gb") and ra.nz(r.get("cmd"))]
    rec = dict(i=i, t0=hms(t0), kind=kind(k), vx=k[0], vtheta=k[2], dur=round(t1 - t0 + 0.02, 2))
    if fall:
        rec["fell"] = dict(dir=fall[1], after_press=round(fall[0] - t0, 2),
                           after_release=round(fall[0] - (t1 + 0.02), 2) if fall[0] > t1 + 0.02 else None)
    if stop and (not fall or stop <= fall[0] + 0.05):
        rec["stop_after_press"] = round(stop - t0, 2)
    m = fa.first_metrics(W, t0, end, True)
    rec["jumps3"] = m.get("jumps_s")
    rec["jumps_all"] = fa.jumps_per_s(W) if len(W) >= 25 else None
    if len(W) >= 25:
        p, ro = fa.pr([r["gb"] for r in W])
        rec.update(pitch_mean=round(float(p.mean()), 2), pitch_sd=round(float(p.std()), 2),
                   roll_mean=round(float(ro.mean()), 2), roll_sd=round(float(ro.std()), 2))
        tq, h = heading_series(W)
        if h is not None:
            rec["yaw_drift_deg"] = round(float(h[-1]), 1)
            rec["yaw_rate_dps"] = round(float(h[-1] / (tq[-1] - tq[0])), 1) if tq[-1] > tq[0] else None
        gz = [(r["t"], r["gyro_body"][2]) for r in W if r.get("gyro_body")]
        if len(gz) > 2:
            tt = np.array([g[0] for g in gz]); zz = np.array([g[1] for g in gz])
            rec["gyro_z_int_deg"] = round(float(np.degrees(np.sum(zz[:-1] * np.diff(tt)))), 1)
        tr = [r.get("turn") for r in W if r.get("turn") is not None]
        rec["turn_cmd_mean"] = round(float(np.mean(tr)), 3) if tr else None
        bv = [r["battery_dv"] for r in W if r.get("battery_dv")]
        rec["V"] = round(float(np.median(bv)) / 10, 2) if bv else None
    rec["stall_overlap"] = [hms(s["t0"]) for s in stalls if s["t0"] <= (fall[0] if fall else t1 + 3) and s["t1"] >= t0]
    presses.append(rec)

# ---- yardstick-style posture: straight walk segments without fall, zero-command stands on the walk policy
segs = C.robot_segments(LOG, keep_rows=True)
walkf, zerof, standf = [], [], []
for s in segs:
    R = s["rows"]
    if s["cls"] == "walk" and len(R) >= 50 and not s["fall"]:
        f = Y.feats(R, True); f["trim"] = trim(R); walkf.append(f)
    if s["cls"] == "stand" and s["policy"] == "walk" and not s["fall"]:
        r2 = [r for r in R if r["t"] - R[0]["t"] >= 1.0]
        if len(r2) >= 100:
            f = Y.feats(r2, True); f["trim"] = trim(r2); f["t0"] = hms(r2[0]["t"]); zerof.append(f)


def agg(fs, k):
    v = [f[k] for f in fs if f.get(k) is not None and not (isinstance(f[k], float) and math.isnan(f[k]))]
    return dict(n=len(v), med=round(float(np.median(v)), 2) if v else None,
                sd=round(float(np.std(v, ddof=1)), 2) if len(v) > 1 else None)


posture = dict(walk_nofall=dict(k=len(walkf), dur=round(sum(f["dur"] for f in walkf), 1), pitch=agg(walkf, "pitch"),
                                trim=agg(walkf, "trim"), jumps3=agg(walkf, "jumps3")),
               zero_walkpolicy=dict(k=len(zerof), dur=round(sum(f["dur"] for f in zerof), 1), pitch=agg(zerof, "pitch"),
                                    roll=agg(zerof, "roll"), trim=agg(zerof, "trim"),
                                    segs=[(f["t0"], f["dur"], round(f["pitch"], 2)) for f in zerof]))

# ---- open-loop stand segments (mode stand, torque on) >= 1 s
olseg, cur = [], []
for r in rows + [{"t": 1e18, "mode": None}]:
    if r.get("mode") == "stand" and r.get("torque") and r.get("q"):
        if cur and r["t"] - cur[-1]["t"] > 0.2:
            olseg.append(cur); cur = []
        cur.append(r)
    elif cur:
        olseg.append(cur); cur = []
stand_list = []
for S in olseg:
    d = S[-1]["t"] - S[0]["t"] + 0.02
    if d < 1.0:
        continue
    q = np.degrees(np.array([r["q"] for r in S], float).mean(0))
    g = [r["gb"] for r in S if r.get("gb")]
    p, ro = fa.pr(g) if g else (np.array([np.nan]), np.array([np.nan]))
    tilt_max = float(np.max(np.hypot(p, ro))) if g else None
    stand_list.append(dict(t0=hms(S[0]["t"]), dur=round(d, 1), pitch=round(float(np.mean(p)), 2),
                           roll=round(float(np.mean(ro)), 2), tilt_max=round(tilt_max, 1) if tilt_max is not None else None,
                           q_deg=[round(float(x), 1) for x in q]))

# ---- loop and misses
wl = [r["loop_ms"] for r in rows if r.get("mode") == "walk" and r.get("loop_ms") is not None]
wt = np.diff([r["t"] for r in rows if r.get("mode") == "walk"])
wt = wt[wt < 0.2]
miss_rows = sum(1 for r in rows if r.get("mode") == "walk" and r.get("missing"))
nwalk = sum(1 for r in rows if r.get("mode") == "walk")
out_lines = open(OUT, errors="replace").read().splitlines()
bats = [float(m.group(1)) for ln in out_lines for m in [re.search(r"battery ([0-9.]+) V", ln)] if m]
misses = [int(m.group(1)) for ln in out_lines for m in [re.search(r"misses (\d+)", ln)] if m]
hz_walk = [float(m.group(1)) for ln in out_lines if ln.startswith("walk") for m in [re.search(r"walk\s+([0-9.]+) Hz", ln)] if m]
info = dict(log=os.path.basename(LOG), start=hms(rows[0]["t"]), end=hms(rows[-1]["t"]),
            modes={m: sum(1 for r in rows if r.get("mode") == m) for m in {r.get("mode") for r in rows}},
            battery_out_first_last=(bats[0], bats[-1]) if bats else None, battery_out_min=min(bats) if bats else None,
            out_misses_last=misses[-1] if misses else None, out_misses_max=max(misses) if misses else None,
            walk_rows_with_missing=miss_rows, walk_rows=nwalk,
            walk_loop_ms_med=round(float(np.median(wl)), 1) if wl else None,
            walk_loop_ms_p99=round(float(np.percentile(wl, 99)), 1) if wl else None,
            walk_tick_hz=round(1 / float(np.median(wt)), 1) if len(wt) else None,
            out_walk_hz_med=round(float(np.median(hz_walk)), 1) if hz_walk else None,
            out_walk_hz_min=min(hz_walk) if hz_walk else None,
            stalls=[dict(t0=hms(s["t0"]), dur=round(s["t1"] - s["t0"] + 0.02, 2), age_max=round(s["age"], 2), mode=s["mode"])
                    for s in stalls],
            log_gaps_gt02=[(hms(t), round(g, 2)) for t, g in gaps],
            falls=[(hms(t), d) for t, d in falls], stops=[hms(s) for s in stops],
            attempts=[dict(t0=hms(a["t0"]), kind=a["kind"], outcome=a["outcome"], dur=a["dur"], policy=a.get("policy"))
                      for a in A],
            yaw_trim_lines=[ln for ln in out_lines if "yaw trim" in ln])
res = dict(info=info, presses=presses, posture=posture, open_loop_stand=stand_list)
json.dump(res, open(RES, "w"), indent=1)
print(json.dumps(info, indent=1))
for p in presses:
    print(json.dumps(p))
print(json.dumps(posture))
for s in stand_list:
    print(json.dumps(s))
