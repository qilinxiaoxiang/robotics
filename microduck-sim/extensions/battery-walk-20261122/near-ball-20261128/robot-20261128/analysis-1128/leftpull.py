"""Left pull at jaw close: does the seepick61 policy command it, or does the body do it against the command?

For every seeing-pick bite in the 2026-11-28 robot logs (pickrun/<stamp>/brain_slice.jsonl and the two deploy slices
of q1-20261127/out/q0r-robot-20261128), t_c is the first 50 Hz row with sp_phase >= 0.34: walk_brain SP_JAW close_start
(walk_brain.py:139), the jaw-close command, scripted on the phase and not chosen by the policy. The close runs to
phase 0.40 (t_c + 0.24 s); the rise starts at phase 0.44 (t_c + 0.40 s). At offsets OFFS from t_c it reads:
  - trunk yaw in the world: quaternion twist about world z from t_c - 0.5 (raw sensor quat, the mount cancels) and the
    gyro about the world vertical integrated (+ = left turn)
  - roll and pitch: duck_posture.classify(gb) (+ roll = left side down, + pitch = nose down)
  - trunk yaw over the feet and beak tip y in the feet frame (DuckKin on the joint readings); and the same with the
    lateral joints (both hip yaws and hip rolls, head yaw and roll) set to their servo goals and everything else as read
    ("lateral as commanded"), which says what the policy's lateral command alone would give in the pose the body has
  - per joint: change in reading, in servo goal (goal_tick, fitted to rad per joint: residual 2e-5 to 4e-5 rad) and in
    policy action, from t_c - 0.5 to t_c + 0.24 (close) and to t_c + 0.5
Then it regresses the twist on the y given to the pick and on the ball's camera y (pickrun/results.jsonl).
usage: python leftpull.py   (writes leftpull.json next to this file)"""
import glob
import gzip
import json
import math
import os
import sys
import warnings

import numpy as np

MAC = "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac"
sys.path.insert(0, MAC)
import duck_kin as dk  # noqa: E402
import duck_posture as dp  # noqa: E402

warnings.simplefilter("ignore", np.exceptions.RankWarning if hasattr(np, "exceptions") else Warning)
HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.dirname(HERE)
Q0R = ("/Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122/q1-20261127/out/"
       "q0r-robot-20261128")
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
OBS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
       "head_yaw", "head_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
JOINTS = ["left_hip_yaw", "right_hip_yaw", "left_hip_roll", "right_hip_roll", "left_ankle", "right_ankle",
          "left_hip_pitch", "right_hip_pitch", "left_knee", "right_knee", "neck_pitch", "head_pitch", "head_yaw",
          "head_roll"]
LATERAL = ["left_hip_yaw", "right_hip_yaw", "left_hip_roll", "right_hip_roll", "head_yaw", "head_roll"]
CLOSE_START = 0.34
OFFS = (-0.5, -0.25, 0.0, 0.12, 0.24, 0.5)
K = dk.DuckKin()


def read_rows(fn):
    op = gzip.open if fn.endswith(".gz") else open
    rows = []
    with op(fn, "rt") as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if r.get("q") and r.get("t") and r.get("gb"):
                rows.append(r)
    return rows


def episodes(rows):
    """(first seepick row, close row, end) for every seepick run whose phase reaches CLOSE_START."""
    out, i = [], 0
    while i < len(rows):
        if rows[i].get("mode") != "seepick":
            i += 1
            continue
        j = i
        while j < len(rows) and rows[j].get("mode") == "seepick":
            j += 1
        ic = next((k for k in range(i, j) if (rows[k].get("sp_phase") or 0) >= CLOSE_START), None)
        if ic is not None:
            out.append((i, ic, j))
        i = j
    return out


def quat_m(qq):
    w, x, y, z = qq
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quat_twist_deg(qa, qb):
    Rr = quat_m(qb) @ quat_m(qa).T
    return math.degrees(math.atan2(Rr[1, 0] - Rr[0, 1], Rr[0, 0] + Rr[1, 1]))


def feet_frame(q, gb):
    Rs, ps = K.place(q, gb)
    cs, hd = [], []
    for g in K.feet:
        v = (g["v"] @ g["R"].T + g["p"]) @ Rs[g["body"]].T + ps[g["body"]]
        cs.append(v.mean(0)[:2])
        xy = v[:, :2] - v[:, :2].mean(0)
        a = np.linalg.eigh(xy.T @ xy)[1][:, -1]
        a = -a if a[0] < 0 else a
        hd.append(math.atan2(a[1], a[0]))
    return (cs[0] + cs[1]) / 2, float(np.mean(hd))


def tip_in_feet(q, gb):
    """(beak tip x, y in m, in a frame on the feet: mid-sole, x along the mean sole axis; trunk yaw over the feet in
    deg, + = trunk turned left of the feet)."""
    p = K.mouth_tip(q, gb)
    c, h = feet_frame(q, gb)
    d = p[:2] - c
    return (float(math.cos(h) * d[0] + math.sin(h) * d[1]), float(-math.sin(h) * d[0] + math.cos(h) * d[1]),
            -math.degrees(h))


def tick_fit(rows):
    P = np.array([r["pos_tick"] for r in rows if r.get("pos_tick")], float)
    Q = np.array([r["q"] for r in rows if r.get("pos_tick")], float)
    return [np.polyfit(P[:, j], Q[:, j], 1) for j in range(14)]


def goal_q(r, fit):
    gt = r["goal_tick"]
    return {n: float(np.polyval(fit[k], gt[str(k + 1)])) for k, n in enumerate(NAMES)}


def at(rows, t):
    return min(range(len(rows)), key=lambda k: abs(rows[k]["t"] - t))


def results_index():
    idx = {}
    with open(os.path.join(RUN, "pickrun", "results.jsonl")) as f:
        for line in f:
            r = json.loads(line)
            idx[r["stamp"]] = r
    return idx


def analyse(fn, label, res):
    rows = read_rows(fn)
    fit = tick_fit(rows)
    out = []
    for (i0, ic, i1) in episodes(rows):
        tc = rows[ic]["t"]
        idx = [at(rows, tc + o) for o in OFFS]
        if any(abs(rows[k]["t"] - (tc + o)) > 0.06 for k, o in zip(idx, OFFS)):
            continue
        ia = idx[0]
        # gyro yaw about the world vertical, cumulative from t_c - 0.5
        gyaw, cum = {ia: 0.0}, 0.0
        for k in range(ia + 1, idx[-1] + 1):
            up = -np.asarray(rows[k]["gb"], float)
            up /= np.linalg.norm(up)
            cum += float(np.dot(rows[k]["gyro_body"], up)) * (rows[k]["t"] - rows[k - 1]["t"])
            gyaw[k] = cum
        pts = {}
        for k, o in zip(idx, OFFS):
            r = rows[k]
            q, g = dict(zip(NAMES, r["q"])), goal_q(r, fit)
            ql = dict(q, **{n: g[n] for n in LATERAL})
            _, pn = dp.classify(r["gb"], r["q"])
            tx, ty, th = tip_in_feet(q, r["gb"])
            lx, ly, lh = tip_in_feet(ql, r["gb"])
            pts[o] = dict(t=round(r["t"] - tc, 3), phase=r.get("sp_phase"), mode=r.get("mode"), jaw_deg=r.get("jaw_deg"),
                          yaw_quat=round(quat_twist_deg(rows[ia]["quat"], r["quat"]), 2), yaw_gyro=round(math.degrees(gyaw[k]), 2),
                          roll=pn["roll_deg"], pitch=pn["pitch_deg"],
                          tip_x=round(tx, 4), tip_y=round(ty, 4), tof=round(th, 2),
                          tip_y_latcmd=round(ly, 4), tof_latcmd=round(lh, 2),
                          read={n: round(q[n], 4) for n in JOINTS}, goal={n: round(g[n], 4) for n in JOINTS},
                          action={n: round(r["action"][OBS.index(n)], 4) for n in JOINTS} if isinstance(r.get("action"), list) else None)
        # dense series t_c - 0.5 .. t_c + 0.5: twist over the feet as read and as the lateral goals ask, onset, peak, lag
        ser = []
        for k in range(idx[0], idx[-1] + 1):
            r = rows[k]
            q, g = dict(zip(NAMES, r["q"])), goal_q(r, fit)
            _, ty, th = tip_in_feet(q, r["gb"])
            _, ly, lh = tip_in_feet(dict(q, **{n: g[n] for n in LATERAL}), r["gb"])
            ser.append((r["t"] - tc, th, lh, ty, ly, q["left_hip_yaw"] + q["right_hip_yaw"],
                        g["left_hip_yaw"] + g["right_hip_yaw"], r.get("jaw_deg"),
                        quat_twist_deg(rows[ia]["quat"], r["quat"])))
        S = np.array([s[:7] + (s[8],) for s in ser], float)
        tt, th, lh, ty, ly, hr, hg, wy = S.T
        th0, lh0, hr0, hg0 = th[0], lh[0], hr[0], hg[0]

        def onset(v, v0, thr):
            k = next((i for i in range(len(v)) if v[i] - v0 > thr), None)
            return None if k is None else round(float(tt[k]), 2)
        lags = [(lag, float(np.corrcoef(hg[:len(hg) - lag], hr[lag:])[0, 1])) for lag in range(0, 16)]
        best = max(lags, key=lambda x: x[1])
        jaw = [s[7] for s in ser]
        kj = next((i for i in range(1, len(jaw)) if jaw[i] is not None and jaw[i - 1] is not None and tt[i] > -0.1
                   and jaw[i] < max(x for x in jaw[:i] if x is not None) - 1.0), None)
        series = dict(
            onset_hipyaw_sum_goal_s=onset(hg, hg0, 0.1), onset_hipyaw_sum_read_s=onset(hr, hr0, 0.1),
            onset_world_yaw_5deg_s=onset(wy, 0.0, 5.0), jaw_starts_closing_s=None if kj is None else round(float(tt[kj]), 2),
            peak_hipyaw_sum_goal=round(float(hg.max() - hg0), 3), t_peak_goal=round(float(tt[hg.argmax()]), 2),
            peak_hipyaw_sum_read=round(float(hr.max() - hr0), 3), t_peak_read=round(float(tt[hr.argmax()]), 2),
            peak_tof_latcmd_deg=round(float(lh.max() - lh0), 1), peak_tof_read_deg=round(float(th.max() - th0), 1),
            peak_tip_y_latcmd_cm=round(float((ly.max() - ly[0]) * 100), 1), peak_tip_y_read_cm=round(float((ty.max() - ty[0]) * 100), 1),
            read_follows_goal_lag_s=round(best[0] * 0.02, 2), read_follows_goal_r=round(best[1], 2),
            gain_read_over_goal=round(float(np.polyfit(hg[:len(hg) - best[0]], hr[best[0]:], 1)[0]), 2))
        obj = (rows[ic].get("cmd") or {}).get("object") or {}
        stamp = os.path.basename(os.path.dirname(fn)) if label == "pickrun" else os.path.basename(fn)
        rr = res.get(stamp, {}) if label == "pickrun" else {}
        k15 = at(rows, tc + 0.24 + 1.5)
        held = rr["held"] if rr.get("held") is not None else (rows[k15].get("jaw_deg") or -9) > 4.0
        out.append(dict(src=label, file=os.path.relpath(fn, "/Users/xiangzheng/code/robotics/microduck-sim"),
                        stamp=stamp, t_close=round(tc, 2), held=bool(held), result=rr.get("result"),
                        x_sent=round(float(obj.get("x", 0.087)), 4), y_sent=round(float(obj.get("y", 0.0)), 4),
                        ball_x_cam=rr.get("x"), ball_y_cam=rr.get("y"), series=series,
                        pts={str(o): p for o, p in pts.items()}))
    return out


def stat(v):
    v = np.array([x for x in v if x is not None], float)
    if not len(v):
        return None
    return dict(n=int(len(v)), mean=round(float(v.mean()), 4), sd=round(float(v.std(ddof=1)), 4) if len(v) > 1 else None,
                min=round(float(v.min()), 4), max=round(float(v.max()), 4))


def d(e, key, o1, o0="-0.5"):
    return e["pts"][o1][key] - e["pts"][o0][key]


def dj(e, kind, n, o1, o0="-0.5"):
    a, b = e["pts"][o0][kind], e["pts"][o1][kind]
    return None if a is None or b is None else b[n] - a[n]


def summarise(ok):
    s = {}
    for o in ("0.0", "0.24", "0.5"):
        so = {}
        for key in ("yaw_quat", "yaw_gyro", "roll", "pitch", "tip_y", "tof", "tip_y_latcmd", "tof_latcmd"):
            so["d_" + key] = stat([d(e, key, o) for e in ok])
        so["joints"] = {n: {k: stat([dj(e, k, n, o) for e in ok]) for k in ("read", "goal", "action")} for n in JOINTS}
        s["from_-0.5_to_" + o] = so
    # read minus commanded lateral effect at the close: the part of the twist the body adds or takes away
    s["tof_read_minus_latcmd_at_0.24"] = stat([e["pts"]["0.24"]["tof"] - e["pts"]["0.24"]["tof_latcmd"] for e in ok])
    s["tip_y_read_minus_latcmd_at_0.24"] = stat([e["pts"]["0.24"]["tip_y"] - e["pts"]["0.24"]["tip_y_latcmd"] for e in ok])
    s["tip_y_at_0.24"] = stat([e["pts"]["0.24"]["tip_y"] for e in ok])
    s["tip_y_minus_y_sent_at_0.24"] = stat([e["pts"]["0.24"]["tip_y"] - e["y_sent"] for e in ok])
    dep = {}
    for xk in ("y_sent", "ball_y_cam"):
        pts = [(e[xk], d(e, "yaw_quat", "0.24"), d(e, "tof", "0.24"), e["pts"]["0.24"]["tip_y"]) for e in ok if e[xk] is not None]
        if len(pts) >= 3 and len({round(p[0], 3) for p in pts}) >= 2:
            X = np.array([p[0] for p in pts]) * 100
            out = dict(n=len(pts), x_range_cm=[round(float(X.min()), 1), round(float(X.max()), 1)])
            for nm, col in (("yaw_quat", 1), ("tof", 2), ("tip_y_cm", 3)):
                Y = np.array([p[col] for p in pts]) * (100 if nm == "tip_y_cm" else 1)
                sl, ic = np.polyfit(X, Y, 1)
                out[nm] = dict(slope_per_cm=round(float(sl), 2), at_0=round(float(ic), 2), r=round(float(np.corrcoef(X, Y)[0, 1]), 2))
            dep[xk] = out
    s["y_dependence"] = dep
    s["series"] = {k: stat([e["series"][k] for e in ok]) for k in ok[0]["series"]}
    return s


def main():
    res = results_index()
    eps = []
    for fn in sorted(glob.glob(os.path.join(RUN, "pickrun", "1128-*", "brain_slice.jsonl"))):
        eps += analyse(fn, "pickrun", res)
    for fn in sorted(glob.glob(os.path.join(Q0R, "brain_slice_*deploy1128-*.jsonl.gz"))):
        eps += analyse(fn, "deploy", res)
    ok = [e for e in eps if e["pts"]["0.24"]["mode"] == "seepick"]
    straight = [e for e in ok if abs(e["y_sent"]) < 1e-4]
    out = dict(close_phase=CLOSE_START, offsets_s=OFFS, n_bites=len(eps), n_used=len(ok), n_y0=len(straight),
               all=summarise(ok), y_sent_0=summarise(straight), bites=eps)
    with open(os.path.join(HERE, "leftpull.json"), "w") as f:
        json.dump(out, f, indent=1)
    print(f"bites {len(eps)}, used {len(ok)}, of them y_sent 0: {len(straight)}")
    for e in ok:
        p = e["pts"]
        print(f"{e['stamp'][-24:]:24s} {e['t_close']:.1f} held {e['held']!s:5} ysent {e['y_sent']:+.3f} bally {e['ball_y_cam']} | "
              "yawq " + " ".join(f"{p[o]['yaw_quat']:+5.1f}" for o in p) + " | tof " + " ".join(f"{p[o]['tof']:+5.1f}" for o in p)
              + " | latcmd " + " ".join(f"{p[o]['tof_latcmd']:+5.1f}" for o in p)
              + f" | tipy {p['-0.5']['tip_y']*100:+.1f}->{p['0.24']['tip_y']*100:+.1f} lat {p['0.24']['tip_y_latcmd']*100:+.1f}"
              + f" | roll {p['-0.5']['roll']:+.1f}->{p['0.24']['roll']:+.1f}")
    for tag in ("all", "y_sent_0"):
        S = out[tag]
        for w in ("from_-0.5_to_0.0", "from_-0.5_to_0.24", "from_-0.5_to_0.5"):
            so = S[w]
            print(f"\n[{tag}] {w}: " + "  ".join(f"{k} {v['mean']:+.3f}+-{v['sd']:.3f}" for k, v in so.items() if k != "joints"))
            for n in JOINTS:
                j = so["joints"][n]
                print(f"   {n:16s} read {j['read']['mean']:+.3f}+-{j['read']['sd']:.3f}  goal {j['goal']['mean']:+.3f}+-{j['goal']['sd']:.3f}"
                      f"  action {j['action']['mean']:+.3f}+-{j['action']['sd']:.3f}")
        print(f"[{tag}] " + json.dumps({k: S[k] for k in S if not k.startswith("from_")}))


if __name__ == "__main__":
    main()
