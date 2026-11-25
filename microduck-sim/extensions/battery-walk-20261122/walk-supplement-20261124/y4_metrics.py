"""Stage Y4 (battery-walk-20261122/TRAIN-CONTRACT.json): one measure for a robot walk-mode stretch and its sim replay.

Definitions are michael-compare-20261124/evening.py's and compare.py's (imported from the copy beside this file):
- fall: first row with tilt > 30 deg (compare.tilt) in the stretch, direction from gravity at that row
  (pitch = atan2(gb_x, -gb_z), + nose down; roll = atan2(gb_y, -gb_z));
- presses: compare.presses (walk mode, nonzero command, same command joined over <= 0.1 s); kinds as evening.kind;
- swings per s per foot and leg odometry: compare.gait (FK of the logged joint angles, foot lift > 4 mm);
- action jumps per s: compare.jumps (a tick where one joint's action changes > 0.5 rad);
- a release: the end of a nonzero press; a zero stretch after a release runs from there to the next press or the end.
The command column is the raw control-file command (before walk_wired's CMD_ALPHA smoothing): on the robot the logged
`cmd`, in the sim the replayed command in force at that tick. Sim rows also give the true trunk speed (tick-diag trunk
position, heading from the mean of the two foot yaws).
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import compare as C  # noqa: E402

XML = os.environ.get("Y4_FK_XML") or os.path.join(
    HERE, "..", "microduck_rl-walkstep", "src", "mjlab_microduck", "robot", "microduck", "robot_groundcontact.xml")
C.XML = os.path.abspath(XML)
_FK = None


def fk():
    global _FK
    if _FK is None:
        _FK = C.FK()
    return _FK


def kind(c):
    vx, vy, vt = c
    if vx == 0 and vy == 0 and vt == 0:
        return "zero"
    if vy == 0 and vt == 0:
        return "fwd" if vx > 0 else "back"
    if vx == 0 and vy == 0:
        return "turnL" if vt > 0 else "turnR"
    return "combined"


def cmd_vec(c):
    c = c or {}
    try:
        return [float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0)]
    except (TypeError, ValueError):
        return [np.nan] * 3


def frame(rows, t0, cmd_at=None):
    """rows: dicts with t, mode, q, gb, gyro_body, action (and cmd on the robot; diag in the sim).
    t0: stretch start (row time). cmd_at(ts) gives the raw command at stretch time ts when rows carry none."""
    T, M, CV, GB, Q, GY, A, X, HD = ([] for _ in range(9))
    for r in rows:
        q, gb = r.get("q"), r.get("gb")
        if not q or not gb or len(q) != 14 or any(v is None for v in q) or r.get("imu_valid") is False:
            continue
        ts = r["t"] - t0
        T.append(ts)
        M.append(str(r.get("mode")))
        CV.append(cmd_vec(r.get("cmd") if cmd_at is None else cmd_at(ts)))
        GB.append(gb)
        Q.append(q)
        GY.append(r.get("gyro_body") or [np.nan] * 3)
        a = r.get("action")
        A.append(a[:14] + [np.nan] * (14 - len(a[:14])) if a else [np.nan] * 14)
        dg = r.get("diag")
        if dg:
            X.append(dg["trunk"][:2])
            yl, yr = math.radians(dg["left"]["yaw"]), math.radians(dg["right"]["yaw"])
            HD.append(math.atan2(math.sin(yl) + math.sin(yr), math.cos(yl) + math.cos(yr)))
        else:
            X.append([np.nan, np.nan])
            HD.append(np.nan)
    o = np.argsort(T)
    d = dict(t=np.array(T, float)[o], mode=np.array(M)[o], cmd=np.round(np.array(CV, float)[o], 3),
             gb=np.array(GB, float)[o], q=np.array(Q, float)[o], gyro=np.array(GY, float)[o],
             act=np.array(A, float)[o], xy=np.array(X, float)[o], head=np.array(HD, float)[o])
    d["cmode"] = d["mode"]
    return d


def true_speed(d, ta, tb):
    """Mean trunk speed along its heading over [ta, tb] (m/s), sim only (nan on the robot)."""
    k = np.where((d["t"] >= ta) & (d["t"] <= tb))[0]
    if len(k) < 3 or not np.isfinite(d["xy"][k]).all():
        return None
    v = np.diff(d["xy"][k], axis=0) / np.diff(d["t"][k])[:, None]
    h = d["head"][k][:-1]
    along = v[:, 0] * np.cos(h) + v[:, 1] * np.sin(h)
    return round(float(np.mean(along)), 4)


def r3(x, n=3):
    return None if x is None or not np.isfinite(x) else round(float(x), n)


def measure(d, span):
    """Everything stage Y4 compares, for one stretch of `span` s (stretch time 0 = entering walk mode)."""
    t, cmd, mode = d["t"], d["cmd"], d["mode"]
    tl = C.tilt(d["gb"])
    p, r = C.pr(d["gb"])
    P = [(c, a, b) for c, a, b in C.presses(d)]
    nz = np.any(cmd != 0, axis=1)
    out = dict(span_s=round(span, 2), rows=int(len(t)), end_s=r3(t[-1], 2) if len(t) else None)
    # falls (one per stretch: the stretch ends there on the robot, the sim run stops at its own fall)
    falls = []
    over = np.where(tl > 30)[0]
    if len(over):
        i = int(over[0])
        held = bool(nz[i])
        prev = np.where(nz[:i])[0]
        last_rel = float(t[i] - t[prev[-1]]) if len(prev) and not held else None
        last_press = next(((c, t[a], t[b]) for c, a, b in reversed(P) if t[a] <= t[i]), None)
        falls.append(dict(t_s=r3(t[i], 2), pitch=r3(p[i], 1), roll=r3(r[i], 1),
                          direction="nose down" if p[i] > abs(r[i]) else "nose up" if -p[i] > abs(r[i]) else
                          ("toward +y" if r[i] > 0 else "toward -y"),
                          cmd=[float(x) for x in cmd[i]], held=held, mode=str(mode[i]),
                          s_since_release=r3(last_rel, 2), after_release=bool(not held and len(prev)),
                          last_press=None if last_press is None else dict(
                              cmd=list(last_press[0]), kind=kind(last_press[0]), start_s=r3(last_press[1], 2),
                              dur_s=r3(last_press[2] - last_press[1] + 0.02, 2)),
                          jumps_last_1s=r3(C.jumps(d["act"][(t >= t[i] - 1) & (t < t[i])],
                                                   t[(t >= t[i] - 1) & (t < t[i])]), 1)))
    out["falls"] = falls
    t_end = falls[0]["t_s"] if falls else (t[-1] if len(t) else 0.0)
    # presses
    presses = []
    for c, a, b in P:
        ta, tb = float(t[a]), float(t[b])
        row = dict(kind=kind(c), cmd=list(c), start_s=r3(ta, 2), dur_s=r3(tb - ta + 0.02, 2),
                   cut_by_fall=bool(falls and tb >= t_end - 0.05))
        if kind(c) == "back" and tb - ta > 0.3:
            g = C.gait(d, fk(), ta, tb)
            k = np.where((t >= ta) & (t <= tb))[0]
            row.update(swings_per_s_foot=r3(g["sw_per_s_foot"], 2), odo_v=r3(g["odo_v"], 4),
                       true_v=true_speed(d, ta, tb), jumps_s=r3(C.jumps(d["act"][k], t[k]), 2),
                       pitch_mean=r3(float(np.mean(p[k])), 1))
        presses.append(row)
    out["presses"] = presses
    # zero-command stretches after a release
    zeros = []
    for j, (c, a, b) in enumerate(P):
        z0 = float(t[b]) + 0.02
        z1 = float(t[P[j + 1][1]]) if j + 1 < len(P) else float(t[-1])
        z1 = min(z1, t_end)
        k = np.where((t >= z0) & (t < z1) & (mode == "walk") & ~nz)[0]
        if z1 - z0 < 0.5 or len(k) < 20:
            continue
        g = C.gait(d, fk(), z0, z1)
        k1 = k[t[k] >= z1 - 1.0]
        zeros.append(dict(after=kind(c), after_cmd=list(c), after_dur_s=r3(t[b] - t[a] + 0.02, 2),
                          start_s=r3(z0, 2), dur_s=r3(z1 - z0, 2),
                          ends_in_fall=bool(falls and abs(z1 - t_end) < 0.05),
                          jumps_s=r3(C.jumps(d["act"][k], t[k]), 2), swings_per_s_foot=r3(g["sw_per_s_foot"], 2),
                          pitch_mean=r3(float(np.mean(p[k])), 1), pitch_last_1s=r3(float(np.mean(p[k1])), 1)
                          if len(k1) else None))
    out["zero_after_release"] = zeros
    return out


def back_summary(m, vx):
    """Duration-weighted swings and speeds over the back presses of command vx that a fall did not cut."""
    L = [x for x in m["presses"] if x["kind"] == "back" and abs(x["cmd"][0] - vx) < 1e-6 and not x["cut_by_fall"]
         and x.get("swings_per_s_foot") is not None]
    if not L:
        return None
    w = np.array([x["dur_s"] for x in L])

    def wm(key):
        v = [x.get(key) for x in L]
        if any(y is None for y in v):
            return None
        return round(float(np.dot(w, v) / w.sum()), 4)
    return dict(n=len(L), dur_s=round(float(w.sum()), 2), swings_per_s_foot=wm("swings_per_s_foot"),
                odo_v=wm("odo_v"), true_v=wm("true_v"))


def dump(path, obj):
    with open(path, "w") as f:
        json.dump(obj, f, indent=1)
        f.write("\n")
