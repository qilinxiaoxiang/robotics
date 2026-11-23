"""Brain log around the 2026-11-23 17:06-17:08 scan: mode per second, joints, IMU pitch/roll (trimmed gb and raw acc), sway.
Read-only. Usage: python -I log_scan_window.py <slice.jsonl> <out_dir> [t_start_hhmmss t_end_hhmmss]
Writes poses.json (scan-20261101 format: q in IDS order, gb mean) for the chosen still window."""
import datetime as dt
import json
import math
import sys

import numpy as np

IDS = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
       "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
src, out = sys.argv[1], sys.argv[2]
day = dt.date(2026, 11, 23)


def ts(hms):
    h, m, s = map(int, hms.split(":"))
    return dt.datetime(day.year, day.month, day.day, h, m, s).timestamp()


t0, t1 = ts("17:03:30"), ts("17:10:00")
w0, w1 = (ts(sys.argv[3]), ts(sys.argv[4])) if len(sys.argv) > 4 else (None, None)
rows = []
with open(src) as f:
    for line in f:
        if not line.startswith("{"):
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if t0 <= r.get("t", 0) <= t1 and r.get("q") and r.get("gb"):
            rows.append(r)
print("rows in window", len(rows))
loc = lambda x: dt.datetime.fromtimestamp(x).strftime("%H:%M:%S")


def kind(r):
    c = r.get("cmd")
    if isinstance(c, dict) and c.get("mode") == "walk":
        z = all(abs(float(c.get(k, 0) or 0)) < 1e-6 for k in ("vx", "vy", "vtheta"))
        return "walk0" if z else "walkcmd"
    return str(c.get("mode") if isinstance(c, dict) else c)


def pr(gb):
    gb = np.asarray(gb, float)
    return np.degrees(np.arctan2(gb[..., 0], -gb[..., 2])), np.degrees(np.arctan2(-gb[..., 1], -gb[..., 2]))


T = np.array([r["t"] for r in rows])
Q = np.array([r["q"][:14] for r in rows], float)
GB = np.array([r["gb"] for r in rows], float)
ACC = np.array([r.get("acc") or [np.nan] * 3 for r in rows], float)
DQ = np.array([(r.get("dq") or [0] * 14)[:10] for r in rows], float)
P, Rl = pr(GB)
rawp = np.degrees(np.arctan2(-ACC[:, 1], ACC[:, 0]))
print("per-second: time mode/policy/cmdkind kp torque | gb pitch roll | raw pitch | leg rms speed | max leg joint step")
for s in np.arange(math.floor(T[0]), T[-1], 1.0):
    m = (T >= s) & (T < s + 1)
    if m.sum() < 3:
        continue
    r = rows[int(np.where(m)[0][0])]
    print(f"{loc(s)} {r.get('mode')}/{r.get('policy')}/{kind(r)} kp {r.get('kp') if not isinstance(r.get('kp'), dict) else 'dict'} tq {r.get('torque')} "
          f"| {P[m].mean():+.2f} {Rl[m].mean():+.2f} | {np.nanmean(rawp[m]):+.2f} | {np.sqrt((DQ[m] ** 2).mean()):.3f} | "
          f"{np.ptp(Q[m][:, :10], axis=0).max():.3f} hold {r.get('hold_s')} cmd {json.dumps(r.get('cmd'))[:70]}")
if w0:
    m = (T >= w0) & (T < w1)
    res = {"window": [loc(w0), loc(w1)], "n": int(m.sum()), "rate_hz": float(m.sum() / (w1 - w0)),
           "modes": sorted({f"{r.get('mode')}/{r.get('policy')}/{kind(r)}" for r, k in zip(rows, m) if k}),
           "q_mean": dict(zip(IDS, Q[m].mean(0).round(4).tolist())), "q_sd": dict(zip(IDS, Q[m].std(0).round(4).tolist())),
           "q_p2p": dict(zip(IDS, np.ptp(Q[m], axis=0).round(4).tolist())),
           "gb_mean": GB[m].mean(0).tolist(), "gb_pitch_deg": [float(P[m].mean()), float(P[m].std())],
           "gb_roll_deg": [float(Rl[m].mean()), float(Rl[m].std())], "gb_pitch_p2p": float(np.ptp(P[m])),
           "raw_pitch_deg": [float(np.nanmean(rawp[m])), float(np.nanstd(rawp[m]))], "implied_trim": float(np.nanmean(rawp[m]) - P[m].mean()),
           "leg_rms_speed": float(np.sqrt((DQ[m] ** 2).mean()))}
    # sway: 1 s block means of trunk pitch
    blk = np.array([P[m][(T[m] >= b) & (T[m] < b + 1)].mean() for b in np.arange(w0, w1, 1.0) if ((T[m] >= b) & (T[m] < b + 1)).sum() > 5])
    res["pitch_1s_block_sd"] = float(blk.std())
    print(json.dumps(res, indent=1))
    json.dump(res, open(f"{out}/log_window.json", "w"), indent=1)
    json.dump({"scan": {"q": Q[m].mean(0).round(4).tolist(), "gb": (GB[m].mean(0) / np.linalg.norm(GB[m].mean(0))).round(5).tolist()}},
              open(f"{out}/poses.json", "w"))
