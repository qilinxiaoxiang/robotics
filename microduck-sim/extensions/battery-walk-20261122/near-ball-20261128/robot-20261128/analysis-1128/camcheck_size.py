"""Camera self-checks on the 2026-11-28 pick trials that need no pictures.

1. known ball size: per camera sighting (pick-files meas rows: u, v, box width w), the range from the camera to a
   12 mm ball implied by its angular width (calibrated fisheye, DuckKin rays), against the range from the camera
   (DuckKin pose at the brain row nearest the capture time) to the recorded floor position (x, y, ball centre 6 mm up).
   Also the 3-D point at the size range along the centre pixel's ray: its height and its floor offset from the record.
2. sighting spread: per trial, the spread of the recorded ball (x, y) across sightings taken from different head poses
   before the bite (the ball does not move then).

usage: python camcheck_size.py   (prints; writes camcheck_size.json beside this file)"""
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
MAC = "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac"
sys.path.insert(0, MAC)
import duck_kin as dk  # noqa: E402

NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
PICK_FILES = "/Users/xiangzheng/duck-logs/a7z-20261128/pick-files"
R_BALL = 0.006
K = dk.DuckKin()


def jl(fn):
    out = []
    for line in open(fn):
        try:
            out.append(json.loads(line))
        except Exception:
            pass
    return out


def brain_rows(stamp):
    for fn in (os.path.join(ROOT, "pickrun", stamp, "brain_slice.jsonl"),
               os.path.join(HERE, "slices", f"1128-{stamp}.jsonl")):
        if os.path.exists(fn):
            rows = [r for r in jl(fn) if "q" in r and "t" in r and "gb" in r]
            if rows:
                return rows
    return []


def nearest(rows, t):
    ts = np.array([r["t"] for r in rows])
    i = int(np.argmin(abs(ts - t)))
    return rows[i], float(ts[i] - t)


out = []
for fn in sorted(glob.glob(os.path.join(PICK_FILES, "*.jsonl"))):
    base = os.path.basename(fn)[:-6]
    stamp = base.replace("pick_map_1128_", "").replace("pickrun_", "")
    rows = jl(fn)
    meas = [r for r in rows if "meas" in r]
    if not meas:
        continue
    br = brain_rows(stamp)
    if not br:
        print(stamp, "no brain slice")
        continue
    t_pick = next((r["t"] for r in rows if str(r.get("why", "")).startswith("pick map:")), None)
    res = []
    for r in meas:
        m = r["meas"]
        b, dt = nearest(br, m["t"])
        if abs(dt) > 0.05:
            continue
        q = dict(zip(NAMES, b["q"]))
        gb = np.array(b["gb"], float)
        pos, Rc = K.camera_pose(q, gb)
        Ki = K._K(640, 360)
        u, v, w = m["u"], m["v"], m["w"]
        d1, d2, dc = Ki.ray(u - w / 2, v), Ki.ray(u + w / 2, v), Ki.ray(u, v)
        if d1 is None or d2 is None or dc is None:
            continue
        alpha = math.acos(float(np.clip(np.dot(d1, d2), -1, 1)))
        rng_size = R_BALL / math.sin(alpha / 2)
        ball = np.array([m["x"], m["y"], R_BALL])
        rng_floor = float(np.linalg.norm(ball - pos))
        p_size = pos + rng_size * (Rc @ dc)
        # pixel width a 12 mm ball would have at the floor range
        w_exp = w * (2 * math.asin(R_BALL / rng_floor)) / alpha
        res.append(dict(t=m["t"], before_bite=(t_pick is None or m["t"] <= t_pick), x=m["x"], y=m["y"],
                        size_mm=m["size"] * 1000, u=u, v=v, w=w, w_exp=round(w_exp, 1),
                        cam=[round(float(c), 4) for c in pos], rng_floor=round(rng_floor, 4),
                        rng_size=round(rng_size, 4), ratio=round(rng_floor / rng_size, 3),
                        p_size=[round(float(c), 4) for c in p_size],
                        head=[round(q["neck_pitch"], 3), round(q["head_pitch"], 3), round(q["head_yaw"], 3)]))
    if not res:
        continue
    pre = [s for s in res if s["before_bite"]] or res
    xs, ys = np.array([s["x"] for s in pre]), np.array([s["y"] for s in pre])
    heads = np.array([s["head"] for s in pre])
    rec = dict(stamp=stamp, n=len(pre), x_med=float(np.median(xs)), y_med=float(np.median(ys)),
               x_span_cm=float(np.ptp(xs) * 100), y_span_cm=float(np.ptp(ys) * 100),
               head_span=[float(v) for v in np.ptp(heads, 0)],
               ratio_med=float(np.median([s["ratio"] for s in pre])),
               size_med_mm=float(np.median([s["size_mm"] for s in pre])),
               w_med=float(np.median([s["w"] for s in pre])), w_exp_med=float(np.median([s["w_exp"] for s in pre])),
               rng_floor_med=float(np.median([s["rng_floor"] for s in pre])),
               psize_z_med_mm=float(np.median([s["p_size"][2] for s in pre]) * 1000),
               psize_dx_cm=float(np.median([s["p_size"][0] - s["x"] for s in pre]) * 100),
               psize_dy_cm=float(np.median([s["p_size"][1] - s["y"] for s in pre]) * 100),
               sightings=res)
    out.append(rec)
    print(f"{stamp:>12} n{rec['n']:2d} x {rec['x_med']*100:5.1f} y {rec['y_med']*100:5.1f} cm | spread x {rec['x_span_cm']:.1f}"
          f" y {rec['y_span_cm']:.1f} cm (head span n/p/y {rec['head_span'][0]:.2f}/{rec['head_span'][1]:.2f}/"
          f"{rec['head_span'][2]:.2f}) | w {rec['w_med']:.0f}px exp {rec['w_exp_med']:.1f} | range floor "
          f"{rec['rng_floor_med']*100:.1f} cm ratio {rec['ratio_med']:.2f} | size-pt z {rec['psize_z_med_mm']:.0f} mm "
          f"dx {rec['psize_dx_cm']:+.1f} dy {rec['psize_dy_cm']:+.1f} cm | size {rec['size_med_mm']:.1f} mm")
json.dump(out, open(os.path.join(HERE, "camcheck_size.json"), "w"), indent=1)
