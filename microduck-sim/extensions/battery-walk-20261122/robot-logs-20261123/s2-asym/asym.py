"""Left/right stance and turn-in-place comparison per brain log (read-only, 2026-11-24).
Usage: python asym.py LABEL=PATH [LABEL=PATH ...]   (one JSON line per log to stdout, plus asym_out.jsonl)
Servo order (q, pos_tick, goal_tick, cur_ma): 0 R_ankle 1 R_knee 2 R_hip_pitch 3 R_hip_roll 4 R_hip_yaw
5 L_ankle 6 L_knee 7 L_hip_pitch 8 L_hip_roll 9 L_hip_yaw.
Stand: walk mode, |vx|,|vy|,|vtheta| < 1e-3, run of >= 150 rows (3 s) with every leg joint change < 0.002 rad/tick
and tick gap < 0.1 s; per-stand medians, then median over stands.
Turn press: walk mode, |vx|,|vy| < 1e-3, |vtheta| > 0.1, same sign, rows <= 0.1 s apart. Yaw from the quaternion
about world up (+ = left), gyro_body z integral as fallback. Press judged for freeze only if >= 2 s long:
freeze = |yaw change| < 10 deg over the first min(3, dur) s. Tilt after release: max over all rows with gb in
(release, release + 1.5 s], tilt = angle of gb from -z."""
import json
import math
import sys
import time
from collections import Counter

import numpy as np

try:
    import orjson
    loads = orjson.loads
except ImportError:
    loads = json.loads

TICK_DEG = 0.0879
J = {"ankle": (0, 5), "knee": (1, 6), "hip_pitch": (2, 7), "hip_roll": (3, 8), "hip_yaw": (4, 9)}
FIELDS = ("q", "gb", "goal_tick", "pos_tick", "cur_ma", "turn", "gyro_body", "quat", "policy", "cmd")


def as_list(v):
    if v is None:
        return None
    if isinstance(v, dict):
        try:
            return [float(v[str(i)]) for i in range(1, 15)]
        except KeyError:
            return None
    return [float(x) for x in v]


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def read(path):
    rows, seen = [], Counter()
    with open(path, "rb") as f:
        for line in f:
            try:
                r = loads(line)
            except Exception:
                continue
            if "t" not in r:
                continue
            for k in FIELDS:
                if r.get(k) is not None:
                    seen[k] += 1
            rows.append({"t": r["t"], "mode": r.get("mode"), "policy": r.get("policy"), "cmd": r.get("cmd") or {},
                         "q": r.get("q"), "gb": r.get("gb"), "goal": as_list(r.get("goal_tick")),
                         "pos": as_list(r.get("pos_tick")), "cur": r.get("cur_ma"), "turn": r.get("turn"),
                         "gz": (r.get("gyro_body") or [None, None, None])[2] if r.get("gyro_body") else None,
                         "quat": r.get("quat"), "imu_valid": r.get("imu_valid")})
    rows.sort(key=lambda r: r["t"])
    return rows, seen


def yaw_series(rows):
    out, acc, prev, tprev = [], 0.0, None, None
    use_quat = sum(1 for r in rows if r["quat"] and r["quat"] != [1.0, 0.0, 0.0, 0.0]) > 0.5 * len(rows)
    for r in rows:
        if use_quat:
            q = r["quat"]
            if q and prev is not None:
                dq = qmul(q, (prev[0], -prev[1], -prev[2], -prev[3]))
                if dq[0] < 0:
                    dq = tuple(-x for x in dq)
                acc += math.degrees(2 * math.atan2(dq[3], dq[0]))
            if q:
                prev = q
        else:
            if tprev is not None and r["gz"] is not None:
                acc += math.degrees(r["gz"] * min(r["t"] - tprev, 0.1))
            tprev = r["t"]
        out.append(acc)
    return np.array(out), ("quat" if use_quat else "gyro_z")


def roll_pitch(gb):
    return math.degrees(math.atan2(gb[1], -gb[2])), math.degrees(math.atan2(gb[0], -gb[2]))


def tilt(gb):
    n = math.sqrt(sum(x * x for x in gb)) or 1.0
    return math.degrees(math.acos(max(-1.0, min(1.0, -gb[2] / n))))


def c(r, k):
    try:
        return float(r["cmd"].get(k, 0.0) or 0.0)
    except (TypeError, ValueError):
        return 0.0


def runs(idx_ok, rows, maxgap=0.1):
    out, cur = [], []
    for i in idx_ok:
        if cur and (i != cur[-1] + 1 or rows[i]["t"] - rows[cur[-1]]["t"] > maxgap):
            out.append(cur)
            cur = []
        cur.append(i)
    if cur:
        out.append(cur)
    return out


def stands(rows):
    zero = [i for i, r in enumerate(rows) if r["mode"] == "walk" and r["q"] and r["gb"]
            and abs(c(r, "vx")) < 1e-3 and abs(c(r, "vy")) < 1e-3 and abs(c(r, "vtheta")) < 1e-3]
    res = []
    for seg in runs(zero, rows):
        still = [seg[0]]
        for a, b in zip(seg[:-1], seg[1:]):
            d = max(abs(x - y) for x, y in zip(rows[a]["q"][:10], rows[b]["q"][:10]))
            if d < 0.002:
                still.append(b)
            else:
                if len(still) >= 150:
                    res.append(still)
                still = [b]
        if len(still) >= 150:
            res.append(still)
    per = []
    for s in res:
        W = [rows[i] for i in s]
        rp = np.array([roll_pitch(r["gb"]) for r in W])
        q = np.degrees(np.array([r["q"][:10] for r in W]))
        d = {"roll": float(np.median(rp[:, 0])), "pitch": float(np.median(rp[:, 1])), "dur": W[-1]["t"] - W[0]["t"],
             "q": np.median(q, 0).tolist()}
        gp = [(np.array(r["goal"][:10]) - np.array(r["pos"][:10])) * TICK_DEG for r in W if r["goal"] and r["pos"]]
        d["gmp"] = np.median(np.array(gp), 0).tolist() if gp else None
        cu = [r["cur"][:10] for r in W if r["cur"]]
        d["cur"] = np.median(np.array(cu, float), 0).tolist() if cu else None
        per.append(d)
    if not per:
        return {"n": 0}
    out = {"n": len(per), "dur_total": round(sum(p["dur"] for p in per), 1),
           "roll": round(float(np.median([p["roll"] for p in per])), 2),
           "pitch": round(float(np.median([p["pitch"] for p in per])), 2)}
    for key in ("q", "gmp", "cur"):
        vals = [p[key] for p in per if p[key] is not None]
        if not vals:
            out[key] = None
            continue
        m = np.median(np.array(vals), 0)
        out[key] = {nm: [round(float(m[li]), 2), round(float(m[ri]), 2)] for nm, (ri, li) in J.items()}  # [L, R]
    return out


def turns(rows, yaw):
    t = np.array([r["t"] for r in rows])
    ok = [i for i, r in enumerate(rows) if r["mode"] == "walk" and abs(c(r, "vx")) < 1e-3 and abs(c(r, "vy")) < 1e-3
          and abs(c(r, "vtheta")) > 0.1]
    presses = []
    for seg in runs(ok, rows):
        # split on sign change
        cur = [seg[0]]
        for a, b in zip(seg[:-1], seg[1:]):
            if math.copysign(1, c(rows[a], "vtheta")) != math.copysign(1, c(rows[b], "vtheta")):
                presses.append(cur)
                cur = []
            cur.append(b)
        presses.append(cur)
    gbt = [(r["t"], tilt(r["gb"])) for r in rows if r["gb"]]
    gt = np.array([x[0] for x in gbt])
    gv = np.array([x[1] for x in gbt])
    t_first = rows[0]["t"]
    out = {"left": [], "right": []}
    for p in presses:
        a, b = p[0], p[-1]
        dur = t[b] - t[a] + 0.02
        side = "left" if c(rows[a], "vtheta") > 0 else "right"
        sgn = 1 if side == "left" else -1
        y3i = a + int(np.searchsorted(t[a:b + 1], t[a] + 3.0, side="right")) - 1
        y3 = float(sgn * (yaw[y3i] - yaw[a]))
        rate = float(sgn * (yaw[b] - yaw[a]) / max(dur, 0.02))
        m = (gt > t[b]) & (gt <= t[b] + 1.5)
        tmax = float(gv[m].max()) if m.any() else None
        turnv = [rows[i]["turn"] for i in p if isinstance(rows[i]["turn"], (int, float))]
        out[side].append({"t": round(t[a] - t_first, 1), "dur": round(dur, 2), "vth": c(rows[a], "vtheta"),
                          "yaw3": round(y3, 1), "rate": round(rate, 1), "tilt_after": None if tmax is None else round(tmax, 1),
                          "turn_med": round(float(np.median(turnv)), 3) if turnv else None})
    summ = {}
    for side, L in out.items():
        judged = [p for p in L if p["dur"] >= 2.0]
        frozen = [p for p in judged if p["yaw3"] < 10]
        moving = [p for p in judged if p["yaw3"] >= 10]
        tilts = [p["tilt_after"] for p in moving if p["tilt_after"] is not None]
        summ[side] = {"n": len(L), "n_ge2s": len(judged), "freeze": len(frozen),
                      "rate_med_all": round(float(np.median([p["rate"] for p in judged])), 1) if judged else None,
                      "rate_med_moving": round(float(np.median([p["rate"] for p in moving])), 1) if moving else None,
                      "tilt_after_max": round(max(tilts), 1) if tilts else None,
                      "tilt_after_med": round(float(np.median(tilts)), 1) if tilts else None,
                      "falls_gt30": sum(1 for x in tilts if x > 30)}
    return summ, out


def main():
    allout = []
    for arg in sys.argv[1:]:
        label, path = arg.split("=", 1)
        t0 = time.time()
        rows, seen = read(path)
        yaw, ysrc = yaw_series(rows)
        pols = Counter(r["policy"] for r in rows if r["mode"] == "walk")
        res = {"label": label, "path": path, "rows": len(rows),
               "date": time.strftime("%Y-%m-%d %H:%M", time.localtime(rows[0]["t"])) if rows else None,
               "end": time.strftime("%H:%M", time.localtime(rows[-1]["t"])) if rows else None,
               "walk_policy_slots": dict(pols), "yaw_source": ysrc,
               "missing_fields": [k for k in FIELDS if seen[k] == 0],
               "stand": stands(rows)}
        res["turn_summary"], res["presses"] = turns(rows, yaw)
        res["secs"] = round(time.time() - t0, 1)
        print(json.dumps(res), flush=True)
        allout.append(res)
    with open("asym_out.jsonl", "a") as f:
        for r in allout:
            f.write(json.dumps(r) + "\n")


if __name__ == "__main__":
    main()
