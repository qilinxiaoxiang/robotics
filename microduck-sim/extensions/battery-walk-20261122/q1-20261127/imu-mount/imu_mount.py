"""IMU mount pitch X from quiet stands, stage 2 (2026-11-27). Forward kinematics only (mj_forward), no stepping.

X = raw sensor trunk pitch (logged raw quaternion, trim 0) - feet-flat trunk pitch of the model at the logged joints.
+ = nose down. The brain's trim does not enter X (raw quaternion), so no log is dropped for an unknown trim; the trim the
brain actually applied is read per stand as raw pitch minus the logged gb pitch and reported per group.

Input stands.jsonl (extract_stands.py). Filters: >= 3 s after the first second dropped (stage 1), pitch peak-to-peak
< 0.3 deg, median |gyro| < 0.02 rad/s, standing legs (|knee| < 0.4 rad, |hip pitch| < 0.9 rad). Bodies by time
(America/New_York): b650 2026-11-02 00:00 .. 11-21 13:50 (11-18..21 reported apart), charger 11-21 13:50 .. 11-22
18:44, w918 after 11-22 18:44 (CURRENT-STATE power / stand_posture_asbuilt).

  microduck_rl/.venv/bin/python imu_mount.py
"""
import collections
import datetime as dt
import json
import os
import sys
from zoneinfo import ZoneInfo

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fk_lib as fl  # noqa: E402

TZ = ZoneInfo("America/New_York")
T_CHG = dt.datetime(2026, 11, 21, 13, 50, tzinfo=TZ).timestamp()
T_918 = dt.datetime(2026, 11, 22, 18, 44, tzinfo=TZ).timestamp()
T_650 = dt.datetime(2026, 11, 2, 0, 0, tzinfo=TZ).timestamp()
T_1118 = dt.datetime(2026, 11, 18, 0, 0, tzinfo=TZ).timestamp()


def body(t):
    if t < T_650:
        return None
    if t < T_1118:
        return "b650"
    if t < T_CHG:
        return "b650_1118-1121"
    if t < T_918:
        return "charger"
    return "w918"


def q4(a):
    a = np.asarray(a, float)
    return [round(float(x), 2) for x in np.percentile(a, [25, 50, 75])]


def main():
    S = [json.loads(line) for line in open(os.path.join(HERE, "stands.jsonl"))]
    m, d, names = fl.load()
    kept, why = [], collections.Counter()
    for s in S:
        b = body(s["t0"])
        q = s["q"]
        if b is None:
            why["before 11-02"] += 1; continue
        if s["raw_pitch_p2p"] >= 0.3:
            why["pitch p2p >= 0.3"] += 1; continue
        if s["gyro_med"] >= 0.02:
            why["gyro"] += 1; continue
        if max(abs(q["left_knee"]), abs(q["right_knee"])) >= 0.4 or max(abs(q["left_hip_pitch"]), abs(q["right_hip_pitch"])) >= 0.9:
            why["not a standing pose"] += 1; continue
        f = fl.flat(m, d, names, q)
        s.update(body=b, day=dt.datetime.fromtimestamp(s["t0"], TZ).strftime("%m-%d"),
                 clock=dt.datetime.fromtimestamp(s["t0"], TZ).strftime("%H:%M:%S"), flat=f,
                 X=s["raw_pitch"] - f["mean"], X_left=s["raw_pitch"] - f["left"], X_right=s["raw_pitch"] - f["right"])
        kept.append(s)
    L = [f"stands in stands.jsonl {len(S)}, kept {len(kept)}, dropped {dict(why)}",
         "X = raw pitch - feet-flat model pitch (mean sole). Quartiles [25, 50, 75] over stands; dur = seconds used.", ""]
    J = dict(n_stands=len(S), n_kept=len(kept), dropped=dict(why), groups={}, days={}, stands=[])
    groups = collections.defaultdict(list)
    for s in kept:
        groups[(s["body"], "all")].append(s)
        groups[(s["body"], s["mode"])].append(s)
    for key in sorted(groups):
        G = groups[key]
        X = [s["X"] for s in G]
        tr = [s["applied_trim"] for s in G if s["applied_trim"] is not None]
        lr = [s["flat"]["left"] - s["flat"]["right"] for s in G]
        ank = [abs(s["cur_ma"]["left_ankle"] or 0) + abs(s["cur_ma"]["right_ankle"] or 0) for s in G]
        fm = [s["flat"]["mean"] for s in G]
        slope = float(np.polyfit(fm, X, 1)[0]) if len(G) > 3 and np.ptp(fm) > 0.5 else None
        g = dict(n=len(G), seconds=round(sum(s["dur"] for s in G)), days=sorted({s["day"] for s in G}),
                 X=q4(X), X_left=q4([s["X_left"] for s in G]), X_right=q4([s["X_right"] for s in G]),
                 raw_pitch=q4([s["raw_pitch"] for s in G]), flat_pitch=q4(fm), applied_trim=q4(tr) if tr else None,
                 applied_trim_values=sorted({round(t, 1) for t in tr}), left_minus_right_sole_flat=q4(lr),
                 ankle_abs_ma_sum=q4(ank), slope_X_vs_flat=None if slope is None else round(slope, 2))
        J["groups"][f"{key[0]}/{key[1]}"] = g
        L.append(f"{key[0]:>15s} {key[1]:5s}: n {g['n']:4d} ({g['seconds']:5d} s, days {','.join(g['days'])})  X {g['X']}"
                 f"  [left sole flat {g['X_left']}, right {g['X_right']}]  raw {g['raw_pitch']} flat {g['flat_pitch']}"
                 f"  trim applied {g['applied_trim']}  L-R sole {g['left_minus_right_sole_flat']}"
                 f"  |ankle| mA {g['ankle_abs_ma_sum']}  dX/dflat {g['slope_X_vs_flat']}")
    L.append("\nper day (all modes):")
    days = collections.defaultdict(list)
    for s in kept:
        days[(s["day"], s["body"])].append(s)
    for key in sorted(days):
        G = days[key]
        tr = sorted({round(s["applied_trim"], 1) for s in G if s["applied_trim"] is not None})
        J["days"][f"{key[0]}/{key[1]}"] = dict(n=len(G), X=q4([s["X"] for s in G]), trims=tr,
                                               modes=dict(collections.Counter(s["mode"] for s in G)))
        L.append(f"  {key[0]} {key[1]:>15s}: n {len(G):4d} X {q4([s['X'] for s in G])} trims applied {tr} "
                 f"modes {dict(collections.Counter(s['mode'] for s in G))}")
    # toes / heels: does X follow ankle current inside a body and mode?
    L.append("\nX against ankle current (signed, right minus left mirrored sum: + = both ankles pushing the same way):")
    for key in sorted(groups):
        if key[1] == "all":
            continue
        G = groups[key]
        if len(G) < 10:
            continue
        a = np.array([(s["cur_ma"]["right_ankle"] or 0) - (s["cur_ma"]["left_ankle"] or 0) for s in G], float)
        X = np.array([s["X"] for s in G])
        r = float(np.corrcoef(a, X)[0, 1]) if np.std(a) > 0 else float("nan")
        k = float(np.polyfit(a, X, 1)[0]) if np.std(a) > 0 else float("nan")
        J["groups"][f"{key[0]}/{key[1]}"]["corr_X_ankle"] = round(r, 2)
        L.append(f"  {key[0]:>15s} {key[1]:5s}: corr {r:+.2f}, slope {k * 100:+.2f} deg per 100 mA, ankle sum quartiles {q4(a)}")
    for s in kept:
        J["stands"].append({k: s[k] for k in ("log", "day", "clock", "body", "mode", "policy", "kp", "dur", "raw_pitch",
                                              "seen_pitch", "applied_trim", "X", "X_left", "X_right", "flat", "cmd_zero_frac")}
                           | dict(cur_ankle=[s["cur_ma"]["left_ankle"], s["cur_ma"]["right_ankle"]],
                                  cur_knee=[s["cur_ma"]["left_knee"], s["cur_ma"]["right_knee"]]))
    txt = "\n".join(L)
    print(txt)
    open(os.path.join(HERE, "imu_mount_kin.txt"), "w").write(txt + "\n")
    json.dump(J, open(os.path.join(HERE, "imu_mount_kin.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
