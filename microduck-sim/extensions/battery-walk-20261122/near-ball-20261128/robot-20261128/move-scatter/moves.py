"""Table of every small move + IMU metrics + landmark truth + three odometry methods. Read-only analysis.
Run from guide/firmware/mac with the microduck_rl venv. Writes moves.json and prints the table."""
import sys, json, math, glob, re
import numpy as np
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
sys.path.insert(0, "/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/back-odom")
import odom  # earlier agent's leg odometry (lower-sole stance, gyro heading)
from duck_kin import quat_mat

S = "/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/"
M = S + "move-scatter/"
z = np.load(M + "merged.npz")
T = z["t"]; Q = z["q"]; GB = z["gb"]; GY = z["gyro"]; QU = z["quat"]; ACC = z["acc"]; CMD = z["cmd"]; CUR = z["cur"]
BAT = z["bat"]; HEAD = z["head"]; SRC = z["src"]
YAW = np.copy(z["yaw"])
ok = np.isfinite(YAW)
YAW[ok] = np.unwrap(YAW[ok])
segs = json.load(open(M + "segs.json"))

# ---- trace events (phase lines) and stood ball measurements
REPO = "/Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122/q1-20261127/out/back-step-20261128/"
tfiles = [S + "seepick_back_t1.jsonl", S + "seepick_back_t2.jsonl"] + sorted(glob.glob(REPO + "*.jsonl")) + \
    sorted(glob.glob(S + "bite-skew/seepick_*.jsonl")) + sorted(glob.glob(S + "e2ec-diag/traces/*.jsonl"))
EV, MEAS = [], []
seen = set()
for f in tfiles:
    for l in open(f):
        d = json.loads(l)
        if "t" not in d:
            continue
        key = (round(d["t"], 3), d.get("phase"))
        if key in seen:
            continue
        seen.add(key)
        if "meas" in d:
            m = d["meas"]
            MEAS.append(dict(t=m["t"], x=m["x"], y=m["y"], w=m.get("w"), cut=m.get("cut"), phase=d["phase"], src="trace"))
        else:
            EV.append(dict(t=d["t"], phase=d.get("phase"), why=d.get("why") or ""))
EV.sort(key=lambda e: e["t"])

# ---- frame-scan ball detections (round orange blob of ball width)
FR = []
for f in glob.glob(M + "ball_*.jsonl"):
    prev = None
    for l in open(f):
        r = json.loads(l)
        p, prev = prev, r
        # sharp frame, head still since the previous frame (<0.15 s before), trunk not rotating
        if r["sharp"] < 25:
            continue
        if p is not None and r["t"] - p["t"] <= 0.3 and max(abs(r["hp"] - p["hp"]), abs(r["np"] - p["np"]), abs(r["hy"] - p["hy"])) > 0.01:
            continue
        if r["gyro"] is None or max(abs(v) for v in r["gyro"]) > 0.1:
            continue
        for b in r["blobs"]:
            x, y, w, h = b["box"]
            if b["floor"] is None or b["edge"] or b["wmm"] is None:
                continue
            if b.get("sharp", 0) >= 12 and b["fill"] >= 0.6 and 0.6 <= w / h <= 1.6 and 8 <= b["wmm"] <= 22 and b["area"] >= 150 and math.hypot(*b["floor"]) < 0.6:
                FR.append(dict(t=r["t"], x=b["floor"][0], y=b["floor"][1], w=w, hp=r["hp"], np=r["np"], src="frame"))
                break
FR.sort(key=lambda r: r["t"])


def idx(t):
    return int(np.clip(np.searchsorted(T, t), 0, len(T) - 1))


def yaw_at(t, win=0.2):
    a, b = idx(t - win / 2), idx(t + win / 2)
    return float(np.mean(YAW[a:b + 1]))


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def ball_near(t_lo, t_hi, pick):
    """median of stood ball sightings in [t_lo, t_hi]; pick 'last' or 'first' 1.0 s cluster."""
    c = [m for m in FR + MEAS if t_lo <= m["t"] <= t_hi and (m["src"] == "frame" or (not m["cut"] and (m["w"] or 0) >= 30))]
    if not c:
        return None
    c.sort(key=lambda m: m["t"])
    ref = c[-1]["t"] if pick == "last" else c[0]["t"]
    cl = [m for m in c if abs(m["t"] - ref) <= 1.0]
    return dict(x=float(np.median([m["x"] for m in cl])), y=float(np.median([m["y"] for m in cl])), n=len(cl),
                t=float(np.median([m["t"] for m in cl])), srcs="".join(sorted(set(m["src"][0] for m in cl))))


def rows_dict(a, b):
    return [dict(t=float(T[i]), q=list(Q[i]), gb=list(GB[i]), gyro=list(GY[i]), quat=list(QU[i]), cmd={}) for i in range(a, b + 1)]


def acc_integrate(a, b, pre_a, pre_b):
    """World horizontal displacement from double integration; bias = mean world acc over the stood window before;
    zero-velocity correction: velocity drift removed linearly so v(end)=0."""
    def world(i):
        return quat_mat(list(QU[i])) @ ACC[i]
    W = np.array([world(i) for i in range(a, b + 1)])
    B = np.array([world(i) for i in range(pre_a, pre_b + 1)]).mean(0)
    A = W - B
    tt = T[a:b + 1] - T[a]
    v = np.zeros((len(tt), 3)); p = np.zeros((len(tt), 3))
    for k in range(1, len(tt)):
        dt = tt[k] - tt[k - 1]
        v[k] = v[k - 1] + 0.5 * (A[k] + A[k - 1]) * dt
    raw_end = v[-1].copy()
    v = v - np.outer(tt / tt[-1], v[-1])  # ZUPT at the end of the settle window
    for k in range(1, len(tt)):
        p[k] = p[k - 1] + 0.5 * (v[k] + v[k - 1]) * (tt[k] - tt[k - 1])
    # express in the start heading frame of the body (yaw at a): world -> start-body
    y0 = float(YAW[a]); Rw = quat_mat(list(QU[a]))
    # world yaw of the raw sensor frame differs from body yaw by a fixed offset; use the body x axis in world
    from walk_brain import body_quat
    Rb = quat_mat(list(body_quat(list(QU[a]))))
    fx = Rb[:, 0]; hx = math.atan2(fx[1], fx[0])
    d = rz(-hx) @ p[-1, :2]
    return d, float(np.linalg.norm(raw_end[:2]))


def feet_z(i):
    f = odom.feet_world(list(Q[i]), list(GB[i]))
    return f[0][1], f[1][1]


def first_lift(a, b):
    zl0, zr0 = feet_z(a)
    for i in range(a, b + 1):
        zl, zr = feet_z(i)
        if zl - zl0 > 0.004:
            return "L", float(T[i] - T[a])
        if zr - zr0 > 0.004:
            return "R", float(T[i] - T[a])
    return "-", None


moves = []
for k, s in enumerate(segs):
    a0, a1 = s["i"], s["j"]
    t0, t1 = float(T[a0]), float(T[a1]) + 0.02
    dur = t1 - t0
    vx = s["vx"][1] if s["vx"][1] > 0 else s["vx"][0]
    vth_vals = CMD[a0:a1 + 1, 2]
    nxt = segs[k + 1]["t0"] if k + 1 < len(segs) else 1e12
    prev_end = (float(T[segs[k - 1]["j"]]) if k > 0 else 0)
    ev = [e for e in EV if t0 - 6 <= e["t"] <= t0 + 0.2]
    label = (ev[-1]["phase"] + ": " + ev[-1]["why"]) if ev else ""
    if vx < -0.1:
        prim = "back"
    elif abs(vx) < 1e-3 and np.abs(vth_vals).max() > 0.1:
        prim = "turn_face" if "turning" in label else ("turn_look" if "body turn" in label else "turn_other")
    elif vx > 0.1 and dur < 2.0:
        prim = "fwd_burst" if "burst" in label else "fwd_creep"
    else:
        prim = "approach_walk"
    settle = min(t1 + 1.5, nxt - 0.05)
    y_start = yaw_at(t0 - 0.15, 0.3)
    y_cmdend = float(YAW[idx(t1)])
    y_settle = yaw_at(settle - 0.1, 0.2)
    dyaw = math.degrees(y_settle - y_start)
    over = math.degrees(y_settle - y_cmdend)
    ia, ib = idx(t0), idx(settle)
    tilt = np.degrees(np.arccos(np.clip(-GB[ia:ib + 1, 2] / np.linalg.norm(GB[ia:ib + 1], axis=1), -1, 1)))
    gyr = np.linalg.norm(GY[ia:ib + 1], axis=1)
    mid = (T[ia:ib + 1] > t0 + 0.3) & (T[ia:ib + 1] < t1)
    yr = np.gradient(YAW[ia:ib + 1], T[ia:ib + 1])
    rate = (math.degrees(float(YAW[idx(t1)]) - yaw_at(t0 + 0.3, 0.1)) / (dur - 0.3)) if dur > 0.8 else float("nan")
    # landmark
    b0 = ball_near(max(prev_end + 0.8, t0 - 3.0), t0, "last")
    b1 = ball_near(settle - 0.3 if settle < t1 + 1.4 else t1 + 0.8, min(nxt, t1 + 8.0), "first")
    lm = None
    if b0 and b1:
        dpsi_imu = math.radians(yaw_at(b1["t"], 0.2) - yaw_at(b0["t"], 0.2)) if True else 0
        dpsi_imu = (yaw_at(b1["t"], 0.2) - yaw_at(b0["t"], 0.2))
        p0 = np.array([b0["x"], b0["y"]]); p1 = np.array([b1["x"], b1["y"]])
        d = p0 - rz(dpsi_imu) @ p1  # trunk translation in the start frame, using the IMU rotation
        piv = math.degrees(math.atan2(p0[1], p0[0]) - math.atan2(p1[1], p1[0]))  # rotation if pure pivot
        lm = dict(b0=b0, b1=b1, dx=float(d[0]), dy=float(d[1]), dpsi_imu=math.degrees(dpsi_imu), pivot_rot=piv,
                  r0=float(np.hypot(*p0)), r1=float(np.hypot(*p1)))
    # leg odometry over [t0-0.3, settle]
    oa, ob = idx(t0 - 0.3), idx(settle)
    tr = odom.run(rows_dict(oa, ob), t0)
    odo = (tr[-1]["x"], tr[-1]["y"])
    switches = sum(1 for i in range(1, len(tr)) if tr[i]["stance"] != tr[i - 1]["stance"])
    # odometry at command end -> coast after
    te = min(tr, key=lambda p: abs(p["t"] - t1))
    coast_odo = math.hypot(tr[-1]["x"] - te["x"], tr[-1]["y"] - te["y"])
    # acc integration
    pa, pb = idx(t0 - 1.0), idx(t0 - 0.1)
    accd, vdrift = acc_integrate(idx(t0 - 0.1), idx(settle), pa, pb)
    fl = first_lift(idx(t0), idx(min(t1, t0 + 0.6)))
    hd = HEAD[a0]
    try:
        hdj = json.loads(str(hd))
    except Exception:
        hdj = None
    mv = dict(k=k, src=str(SRC[a0]), t0=t0, dur=dur, prim=prim, label=label[:70], vx=vx, vth=float(vth_vals[np.argmax(np.abs(vth_vals))]),
              dyaw=dyaw, over=over, rate=rate, tilt=float(tilt.max()), tilt0=float(tilt[0]), gyro=float(gyr.max()),
              gb0=[round(float(v), 3) for v in GB[ia]], hipyaw0=[round(float(Q[ia][4]), 3), round(float(Q[ia][9]), 3)],
              head=hdj, idle=s["idle_before"], bat=float(BAT[ia]), first_lift=fl, lm=lm, odo=odo, switches=switches,
              coast_odo=coast_odo, acc=[float(accd[0]), float(accd[1])], acc_vdrift=vdrift, settle=settle - t1)
    moves.append(mv)
json.dump(moves, open(M + "moves.json", "w"), indent=1, default=float)
print(f"frame ball sightings {len(FR)}, trace meas {len(MEAS)}")
for m in moves:
    l = m["lm"]
    lms = "-" if not l else (f"ball ({l['b0']['x']*100:.1f},{l['b0']['y']*100:.1f})n{l['b0']['n']}{l['b0']['srcs']}->({l['b1']['x']*100:.1f},{l['b1']['y']*100:.1f})n{l['b1']['n']}{l['b1']['srcs']}"
                             f" d=({l['dx']*100:+.1f},{l['dy']*100:+.1f}) imu{l['dpsi_imu']:+.1f} piv{l['pivot_rot']:+.1f}")
    print(f"{m['k']:2d} {m['t0']:.2f} {m['prim']:11s} dur {m['dur']:.2f} vx {m['vx']:+.2f} vth {m['vth']:+.2f} dyaw {m['dyaw']:+6.1f} over {m['over']:+5.1f}"
          f" rate {m['rate']:+6.1f} tilt {m['tilt']:4.1f} gyr {m['gyro']:.2f} odo ({m['odo'][0]*100:+.1f},{m['odo'][1]*100:+.1f}) acc ({m['acc'][0]*100:+.1f},{m['acc'][1]*100:+.1f})"
          f" lift {m['first_lift'][0]} idle {m['idle']:.0f} | {lms} | {m['label'][:50]}")
