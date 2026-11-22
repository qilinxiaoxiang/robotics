"""fc_scan.py LOG OUTDIR: one pass over one raw brain log (11-04..11-21 only).
Writes OUTDIR/segs/<name>.jsonl (one row per walk-mode segment >= 3 s of class turn / zero / straight25),
OUTDIR/slices/<tag>.jsonl (rows t0-1.5 .. t1+0.3 for odo2.py) and OUTDIR/trim/<name>.json (pitch trim inferred from
raw quat vs logged gb, per minute). Stdlib only. Segment rule as scan.py: same command key, row gaps < 0.2 s."""
import json, math, os, sys, time

LOG, OUT = sys.argv[1], sys.argv[2]
name = os.path.basename(LOG)[15:-6]
MIN_T, PRE, POST = 3.0, 1.5, 0.3
MOUNT_FIX = (0.7071068, 0.7071068, 0.0, 0.0)
IMU_MOUNT_QUAT = (0.7071068, 0.0, 0.7071068, 0.0)
AK = (0, 1, 5, 6)  # right_ankle, right_knee, left_ankle, left_knee (NAMES order = servo id 1..14)
T_LO = time.mktime((2026, 11, 4, 0, 0, 0, 0, 0, -1))
T_HI = time.mktime((2026, 11, 22, 0, 0, 0, 0, 0, -1))


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def apply_inverse(q, v):  # same as walk_brain.apply_inverse
    xyz, w = q[1:], q[0]
    t = tuple(2.0 * c for c in cross(xyz, v))
    c2 = cross(xyz, t)
    return tuple(v[i] - w * t[i] + c2[i] for i in range(3))


def pitch(g):  # metrics.py convention: atan2(gb_x, -gb_z), forward positive
    return math.degrees(math.atan2(g[0], -g[2]))


def f(x):
    try:
        return float(x or 0)
    except Exception:
        return None


def key(r):
    if r.get("mode") != "walk" or not r.get("torque"):
        return None
    c = r.get("cmd") or {}
    vx, vy, vth = f(c.get("vx")), f(c.get("vy")), f(c.get("vtheta"))
    if None in (vx, vy, vth):
        return None
    if vx == 0 and vy == 0 and vth != 0:
        cl = "turn"
    elif vx == 0 and vy == 0 and vth == 0:
        cl = "zero"
    elif abs(vx - 0.25) < 1e-6 and vy == 0 and vth == 0:
        cl = "straight25"
    else:
        return None
    return (cl, vth, json.dumps({k: c[k] for k in sorted(c) if k not in ("mode", "vx", "vy", "vtheta")}, sort_keys=True))


rows = []  # (t, line, key, gbpitch, rawpitch, akcur, legs_ma)
first = True
with open(LOG, errors="ignore") as fh:
    for l in fh:
        if not l.startswith('{"q"'):
            continue
        try:
            r = json.loads(l)
        except Exception:
            continue
        t = r.get("t")
        if not t:
            continue
        if first:
            first = False
            if not (T_LO <= t < T_HI):
                print(name, "out of date range", time.strftime("%m-%d", time.localtime(t)))
                sys.exit(0)
        gb, qu = r.get("gb"), r.get("quat")
        gp = rp = None
        if gb and r.get("imu_valid", True) and gb != [0.0, -1.0, 0.0]:
            gp = pitch(gb)
            if qu and len(qu) == 4 and qu != [1.0, 0.0, 0.0, 0.0]:
                g0 = apply_inverse(qmul(qmul(tuple(qu), MOUNT_FIX), IMU_MOUNT_QUAT), (0.0, 0.0, -1.0))
                rp = pitch(g0)
        cu = r.get("cur_ma")
        ak = sum(abs(cu[i]) for i in AK) if cu and len(cu) >= 7 and all(cu[i] is not None for i in AK) else None
        rows.append((t, l, key(r), gp, rp, ak, r.get("legs_ma")))

# trim per minute: rawpitch - gbpitch
os.makedirs(os.path.join(OUT, "trim"), exist_ok=True)
bym = {}
for t, _, _, gp, rp, _, _ in rows:
    if gp is not None and rp is not None:
        bym.setdefault(int(t // 60) * 60, []).append(rp - gp)
tr = []
for m in sorted(bym):
    v = sorted(bym[m])
    tr.append(dict(t=m, when=time.strftime("%m-%d %H:%M", time.localtime(m)), n=len(v), med=round(v[len(v) // 2], 2)))
json.dump(dict(log=name, per_min=tr), open(os.path.join(OUT, "trim", name + ".json"), "w"))

segs, cur = [], None
for i, (t, l, k, *_rest) in enumerate(rows):
    if k is not None and cur and k == cur[0] and t - rows[i - 1][0] < 0.2:
        cur[2] = i
    else:
        if cur:
            segs.append(cur)
        cur = [k, i, i] if k is not None else None
if cur:
    segs.append(cur)

os.makedirs(os.path.join(OUT, "segs"), exist_ok=True)
os.makedirs(os.path.join(OUT, "slices"), exist_ok=True)
idx = open(os.path.join(OUT, "segs", name + ".jsonl"), "w")
n = 0
import bisect
TT = [x[0] for x in rows]
for k, i, j in segs:
    t0, t1 = rows[i][0], rows[j][0]
    if t1 - t0 < MIN_T:
        continue
    tag = f"{name}_{k[0]}_{n:03d}"
    n += 1
    a, b = bisect.bisect_left(TT, t0 - PRE), bisect.bisect_right(TT, t1 + POST)
    with open(os.path.join(OUT, "slices", tag + ".jsonl"), "w") as g:
        for x in rows[a:b]:
            g.write(x[1] if x[1].endswith("\n") else x[1] + "\n")
    # standing at zero command (walk, torque) in the 2 s before t0
    pre = [x for x in rows[bisect.bisect_left(TT, t0 - 2.0):i] if x[2] is not None and x[2][0] == "zero"]

    def med(v):
        v = sorted(z for z in v if z is not None)
        return v[len(v) // 2] if v else None
    trim_seg = med([x[4] - x[3] for x in rows[i:j + 1] if x[3] is not None and x[4] is not None])
    idx.write(json.dumps(dict(tag=tag, log=name, cl=k[0], vth=k[1], extra=k[2], t0=t0, t1=t1, T=round(t1 - t0, 2),
                              day=time.strftime("%m-%d", time.localtime(t0)), when=time.strftime("%H:%M:%S", time.localtime(t0)),
                              n_pre=len(pre), gbpitch_pre=med([x[3] for x in pre]), rawpitch_pre=med([x[4] for x in pre]),
                              akcur_pre=med([x[5] for x in pre]), legsma_pre=med([x[6] for x in pre]),
                              gbpitch_in=med([x[3] for x in rows[i:j + 1]]), trim_seg=trim_seg)) + "\n")
print(name, "rows", len(rows), "segs", n, flush=True)
