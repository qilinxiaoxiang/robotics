"""Per-attempt metrics, the same code for robot brain-log rows and sim tick-log rows (brain_sim_check --tick-log).

Rows: t, q / dq (servo ID order: 0-4 right ankle, knee, hip_pitch, hip_roll, hip_yaw; 5-9 left; 10-13 head), gb
(gravity in the trunk frame), action (policy order). "Pressed" ticks are those with a nonzero walk command: the robot
row's cmd, the sim's replayed command (cmd_of). Metrics over the pressed ticks:
  presses        contiguous pressed runs: duration, command, yaw turned (deg) and its rate
  yaw_per_press  deg per press;  drift_dps: yaw rate over the straight presses (deg/s, + = left)
  turn_dps       yaw rate over the turn presses, deg/s;  turn_ratio = turn_dps / commanded deg/s
  leg_rms        rms leg joint speed (10 legs), rad/s;  hy_rms: rms hip-yaw speed (IDs 4, 9)
  turn_eff       |turn yaw rate| (rad/s) / hy_rms: yaw the trunk gains per unit of hip-yaw motion (robot slip proxy)
  jumps_s        ticks whose action changes > 0.5 rad on any joint, per pressed second
  pitch/roll     deg, mean and sd;  step_hz: knee difference zero crossings / 2 / s (presses >= 1 s)
  cur_*          robot only: mean |current| mA, ankles (IDs 0, 5) and knees (1, 6)
  tau_*          sim only: rms actuator torque N m, ankles and knees;  slip_mm_s / slip_yaw_dps: foot body
                 horizontal speed and yaw rate while that foot carries > 1 N (true sim foot slip)
Robot yaw: world-frame rotation about up from consecutive BNO quaternions (game rotation vector, z up). Sim yaw: trunk
heading from the tick diag (gap_sim.py adds it).
"""
import math

import numpy as np

KNEE_R, KNEE_L = 1, 6
HY = (4, 9)
ANK, KNE = (0, 5), (1, 6)


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def robot_yaw(rows):
    """Cumulative yaw (deg) about world up from the BNO quaternion, one value per row."""
    out, acc, prev = [], 0.0, None
    for r in rows:
        q = r.get("quat")
        if q and prev is not None:
            dq = _qmul(q, (prev[0], -prev[1], -prev[2], -prev[3]))
            if dq[0] < 0:
                dq = tuple(-x for x in dq)
            acc += math.degrees(2 * math.atan2(dq[3], dq[0]))
        if q:
            prev = q
        out.append(acc)
    return out


def sim_yaw(rows):
    out, acc, prev = [], 0.0, None
    for r in rows:
        y = (r.get("diag") or {}).get("yaw")
        if y is not None and prev is not None:
            acc += (y - prev + 180) % 360 - 180
        if y is not None:
            prev = y
        out.append(acc)
    return out


def _cmd(r):
    c = r.get("cmd") or {}
    return (float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0))


def attempt_metrics(rows, yaw, t_base=0.0, cmd_of=None):
    cmd_of = cmd_of or _cmd
    C = [cmd_of(r) for r in rows]
    P = [any(c) for c in C]
    idx = [i for i, p in enumerate(P) if p]
    if len(idx) < 5:
        return dict(pressed_s=0.0)
    t = np.array([r["t"] for r in rows], float)
    presses, i = [], 0
    while i < len(rows):
        if not P[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(rows) and P[j + 1] and C[j + 1] == C[i] and t[j + 1] - t[j] < 0.1:
            j += 1
        dur = float(t[j] - t[i]) + 0.02
        presses.append(dict(t=round(float(t[i] - t_base), 2), dur=round(dur, 2), vx=C[i][0], vt=C[i][2],
                            yaw=round(yaw[j] - yaw[i], 1), i0=i, i1=j))
        i = j + 1
    S = [rows[k] for k in idx]
    dur = sum(p["dur"] for p in presses)
    gb = np.array([r["gb"] for r in S], float)
    pitch = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2]))
    roll = np.degrees(np.arctan2(gb[:, 1], -gb[:, 2]))
    dq = np.array([r["dq"][:10] for r in S], float)
    d = dict(pressed_s=round(dur, 2), n_press=len(presses),
             presses=[{k: v for k, v in p.items() if k not in ("i0", "i1")} for p in presses],
             yaw_per_press=[p["yaw"] for p in presses],
             leg_rms=round(float(np.sqrt(np.mean(dq ** 2))), 3),
             hy_rms=round(float(np.sqrt(np.mean(dq[:, list(HY)] ** 2))), 3),
             pitch_mean=round(float(pitch.mean()), 2), pitch_sd=round(float(pitch.std()), 2),
             roll_mean=round(float(roll.mean()), 2), roll_sd=round(float(roll.std()), 2))
    jumps = 0
    for p in presses:
        A = [rows[k].get("action") for k in range(p["i0"], p["i1"] + 1)]
        A = np.array([a for a in A if a is not None], float)
        if len(A) > 1:
            jumps += int((np.abs(np.diff(A, axis=0)).max(axis=1) > 0.5).sum())
    d["jumps_s"] = round(jumps / dur, 2) if dur > 0 else None
    st = [p for p in presses if p["vt"] == 0 and p["vx"] > 0]
    tu = [p for p in presses if p["vt"] != 0]
    if st:
        d["drift_dps"] = round(sum(p["yaw"] for p in st) / sum(p["dur"] for p in st), 1)
    if tu:
        tdur = sum(p["dur"] for p in tu)
        d["turn_dps"] = round(sum(p["yaw"] for p in tu) / tdur, 1)
        cmd_dps = math.degrees(sum(p["vt"] * p["dur"] for p in tu) / tdur)
        d["turn_cmd_dps"] = round(cmd_dps, 1)
        d["turn_ratio"] = round(d["turn_dps"] / cmd_dps, 2) if cmd_dps else None
        if d["hy_rms"] > 1e-6:
            d["turn_eff"] = round(abs(math.radians(d["turn_dps"])) / d["hy_rms"], 3)
    hz = []
    for p in presses:
        if p["dur"] >= 1.0:
            x = np.array([rows[k]["q"][KNEE_L] - rows[k]["q"][KNEE_R] for k in range(p["i0"], p["i1"] + 1)], float)
            x = x - x.mean()
            zc = int((np.sign(x[1:]) != np.sign(x[:-1])).sum())
            hz.append(zc / 2 / p["dur"])
    d["step_hz"] = round(float(np.median(hz)), 2) if hz else None
    cur = [r.get("cur_ma") for r in S if r.get("cur_ma")]
    if cur:
        cu = np.abs(np.array(cur, float))
        d["cur_ankle"] = round(float(cu[:, list(ANK)].mean()), 0)
        d["cur_knee"] = round(float(cu[:, list(KNE)].mean()), 0)
    di = [r.get("diag") for r in S if r.get("diag")]
    if di and "tau_servo" in di[0]:
        ta = np.array([x["tau_servo"] for x in di], float)
        d["tau_ankle"] = round(float(np.sqrt(np.mean(ta[:, list(ANK)] ** 2))), 3)
        d["tau_knee"] = round(float(np.sqrt(np.mean(ta[:, list(KNE)] ** 2))), 3)
        sp, sy = [], []
        for a, b in zip(S[:-1], S[1:]):
            da, db = a.get("diag"), b.get("diag")
            if not (da and db):
                continue
            for side in ("left", "right"):
                fa, fb = da.get(side) or {}, db.get(side) or {}
                if (fa.get("fn") or 0) > 1.0 and (fb.get("fn") or 0) > 1.0:
                    v = fb.get("v") or [0, 0, 0]
                    sp.append(math.hypot(v[0], v[1]))
                    sy.append(abs(((fb["yaw"] - fa["yaw"] + 180) % 360 - 180) / max(b["t"] - a["t"], 1e-3)))
        d["slip_mm_s"] = round(float(np.mean(sp)), 1) if sp else None
        d["slip_yaw_dps"] = round(float(np.mean(sy)), 1) if sy else None
    return d
