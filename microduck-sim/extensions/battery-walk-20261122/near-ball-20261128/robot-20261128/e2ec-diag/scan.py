"""Per-frame audit: brain state at capture, colour blobs (all), learned boxes, rule verdicts, floor footprint.
usage: scan.py RUN T0 T1 [--learned] [--step N]  -> jsonl on stdout"""
import sys, json, math, bisect, os, glob
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
import cv2, numpy as np
import approach as ap, seepick as sp, learned_target
from duck_kin import DuckKin
D = os.path.dirname(os.path.abspath(__file__))
run, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
use_learned = "--learned" in sys.argv
dtc = float(sys.argv[sys.argv.index("--dt") + 1]) if "--dt" in sys.argv else 0.0
step = int(sys.argv[sys.argv.index("--step") + 1]) if "--step" in sys.argv else 1
rows = []
for x in open(D + "/brain.jsonl"):
    try:
        r = json.loads(x)
    except ValueError:
        continue
    if "q" in r and t0 - 2 <= r["t"] <= t1 + 2:
        rows.append(r)
ts = [r["t"] for r in rows]
kin = DuckKin()
lo, hi = sp.COLORS["orange"]
model = learned_target.load(None, 4) if use_learned else None


def blobs(fr):
    hsv = cv2.cvtColor(fr, cv2.COLOR_BGR2HSV)
    mk = cv2.inRange(hsv, (lo[0], lo[1], lo[2]), (179, hi[1], hi[2])) | cv2.inRange(hsv, (0, lo[1], lo[2]), tuple(hi))
    mk = cv2.morphologyEx(mk, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, stats, c = cv2.connectedComponentsWithStats(mk)
    out = []
    for j in range(1, n):
        a = int(stats[j, cv2.CC_STAT_AREA])
        if a >= 20:
            out.append((tuple(int(stats[j, i]) for i in range(4)), a))
    return sorted(out, key=lambda b: -b[1])


files = sorted(glob.glob(f"{D}/frames/{run}/*.jpg"))
files = [f for f in files if t0 <= float(os.path.basename(f)[:-4]) <= t1][::step]
for f in files:
    t = float(os.path.basename(f)[:-4])
    tt = t + dtc
    i = min(max(bisect.bisect_left(ts, tt), 0), len(rows) - 1)
    if i > 0 and abs(ts[i - 1] - tt) < abs(ts[i] - tt):
        i -= 1
    r = rows[i]
    st = ap.parse_state(r)
    fr = cv2.imread(f)
    h, w = fr.shape[:2]
    q, gb = st["q"], st["gb"]
    bh_acc = ap.below_horizon(kin, st, w, h)
    na_acc = sp.near_accept(kin, st, w, h)

    def g(u, v):
        p = kin.pixel_to_ground(u, v, q, gb, w, h)
        return None if p is None else [round(p[0], 3), round(p[1], 3)]
    rec = dict(f=os.path.basename(f), t=t, rdt=round(r["t"] - t, 3), mode=r.get("mode"), cmd=r.get("cmd"),
               head_cmd=[round(v, 2) for v in r.get("head_cmd") or []],
               np=round(q["neck_pitch"], 2), hp=round(q["head_pitch"], 2), hy=round(q["head_yaw"], 2),
               gb=gb, yaw=round(math.degrees(st["yaw"]), 1), gyro=r.get("gyro_body"),
               foot=dict(bot=g(320, 359), mid=g(320, 180), top=g(320, 0), bl=g(0, 359), br=g(639, 359)))
    bl = []
    for (x, y, bw, bhh), a in blobs(fr)[:4]:
        p = kin.pixel_to_ground(x + bw / 2.0, y + bhh, q, gb, w, h)
        pa = kin.pixel_to_ground(x, y + bhh, q, gb, w, h)
        pb = kin.pixel_to_ground(x + bw, y + bhh, q, gb, w, h)
        wid = None if pa is None or pb is None else round(math.dist(pa, pb) * 1000)
        bl.append(dict(box=[x, y, bw, bhh], area=a, ok_min=a >= ap.MIN_AREA, floor=None if p is None else [round(p[0], 3), round(p[1], 3)],
                       wmm=wid, below_h=bool(bh_acc(x, y, bw, bhh)), near_acc=bool(na_acc(x, y, bw, bhh))))
    rec["colour"] = bl
    if model is not None:
        cs = learned_target.candidates(fr, model, 0.03, learned_target.PROMPTS, threads=4)
        lb = []
        for c in sorted(cs, key=lambda c: -c["score"])[:3]:
            x, y, bw, bhh = c["bbox"]
            p = kin.pixel_to_ground(x + bw / 2.0, y + bhh, q, gb, w, h)
            lb.append(dict(box=list(c["bbox"]), s=round(c["score"], 3), floor=None if p is None else [round(p[0], 3), round(p[1], 3)],
                           below_h=bool(bh_acc(x, y, bw, bhh)), near_acc=bool(na_acc(x, y, bw, bhh))))
        rec["learned"] = lb
    print(json.dumps(rec), flush=True)
