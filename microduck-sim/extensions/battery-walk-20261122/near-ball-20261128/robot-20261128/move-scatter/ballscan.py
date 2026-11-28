"""Per-frame ball position on the floor (foot frame of the trunk) from recorded frames + the brain row at capture.
Ball = the largest round orange blob (seepick orange range, wrapped hue), ground point of its bottom-centre and of its
centre at ball-centre height is not used (same as seepick: bottom-centre at z=0).
usage: ballscan.py BRAIN.jsonl FRAMES_DIR OUT.jsonl"""
import sys, json, os, glob, bisect, math
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
import cv2
import numpy as np
import approach as ap
from duck_kin import DuckKin

brain, fdir, outp = sys.argv[1:4]
files = sorted(glob.glob(fdir + "/*.jpg"))
ft = [float(os.path.basename(f)[:-4]) for f in files]
t0, t1 = min(ft) - 1, max(ft) + 1
rows = []
for x in open(brain):
    try:
        r = json.loads(x)
    except ValueError:
        continue
    if "q" in r and t0 <= r["t"] <= t1:
        rows.append(dict(t=r["t"], q=r["q"], gb=r["gb"], quat=r.get("quat"), mode=r["mode"], imu_valid=r.get("imu_valid", True),
                         missing=r.get("missing"), gyro_body=r.get("gyro_body")))
ts = [r["t"] for r in rows]
kin = DuckKin()
lo, hi = (168, 60, 120), (22, 255, 255)
out = open(outp, "w")
for f, t in zip(files, ft):
    if not rows:
        break
    i = min(max(bisect.bisect_left(ts, t), 0), len(rows) - 1)
    if i > 0 and abs(ts[i - 1] - t) < abs(ts[i] - t):
        i -= 1
    if abs(ts[i] - t) > 0.05:
        continue
    st = ap.parse_state(rows[i])
    im = cv2.imread(f)
    if im is None:
        continue
    h, w = im.shape[:2]
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    mk = cv2.inRange(hsv, (lo[0], lo[1], lo[2]), (179, hi[1], hi[2])) | cv2.inRange(hsv, (0, lo[1], lo[2]), tuple(hi))
    mk = cv2.morphologyEx(mk, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, stats, c = cv2.connectedComponentsWithStats(mk)
    bl = []
    for j in range(1, n):
        x, y, bw, bh, a = (int(v) for v in stats[j])
        if a < 40:
            continue
        p = kin.pixel_to_ground(x + bw / 2.0, y + bh, st["q"], st["gb"], w, h)
        pa = kin.pixel_to_ground(x, y + bh, st["q"], st["gb"], w, h)
        pb = kin.pixel_to_ground(x + bw, y + bh, st["q"], st["gb"], w, h)
        wid = None if pa is None or pb is None else math.dist(pa, pb)
        edge = x <= 1 or y <= 1 or x + bw >= w - 1 or y + bh >= h - 1
        bl.append(dict(box=[x, y, bw, bh], area=a, fill=round(a / (bw * bh), 2), floor=None if p is None else [round(p[0], 4), round(p[1], 4)],
                       wmm=None if wid is None else round(wid * 1000), edge=edge))
    gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    for b in bl:
        x, y, bw, bh = b["box"]
        roi = gray[max(0, y - 6):y + bh + 6, max(0, x - 6):x + bw + 6]
        b["sharp"] = round(float(cv2.Laplacian(roi, cv2.CV_64F).var()), 1) if roi.size else 0.0
    bl.sort(key=lambda b: -b["area"])
    out.write(json.dumps(dict(t=t, rdt=round(ts[i] - t, 3), yaw=round(math.degrees(st["yaw"]), 2), hp=round(st["q"]["head_pitch"], 3),
                              np=round(st["q"]["neck_pitch"], 3), hy=round(st["q"]["head_yaw"], 3), sharp=round(sharp, 1), gyro=rows[i]["gyro_body"], blobs=bl[:3])) + "\n")
out.close()
print(outp, len(files), "frames")
