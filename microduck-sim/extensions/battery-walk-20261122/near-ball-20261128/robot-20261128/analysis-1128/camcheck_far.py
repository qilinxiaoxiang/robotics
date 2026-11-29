"""Far-range check of approach.Approach.project's two position rules (POS_EDGE, POS_CENTRE).

1. recorded boxes: the learned-detector boxes of the 2026-11-28 16:06-16:09 standing runs (e2ec-diag/a1, a2) with the
   full joints from the brain log merged.npz at the frame time; both rules per box, by range from the trunk origin.
2. rendered boxes: a 12 mm ball placed at 0.3-1.0 m (y 0 and +-0.15 m) in the walking looks of those runs, its
   silhouette projected through DuckKin (calibrated fisheye), the box widened by 0, 4 and 7 px (the inflation measured
   near the feet, camcheck_size.json); both rules per box.
Both with obj_radius 0.006 (the ball), seepick's size/2 (0.0073 typical) and the walking Approach's default 0.02.

usage: python camcheck_far.py   (prints; writes camcheck_far.json beside this file)"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
import approach as ap  # noqa: E402
import duck_kin as dk  # noqa: E402

K = dk.DuckKin()
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
M = np.load("/Users/xiangzheng/duck-logs/a7z-20261128/merged.npz", allow_pickle=True)
RADII = {"ball 0.006": 0.006, "seepick 0.0073": 0.0073, "walk 0.02": 0.02}


class Ctl:
    """Just what Approach.project reads."""
    def __init__(self, r, rule):
        self.kin, self.obj_radius, self.position_rule = K, r, rule

    project = ap.Approach.project


def state_at(t):
    i = int(np.argmin(abs(M["t"] - t)))
    return dict(q=dict(zip(NAMES, (float(v) for v in M["q"][i]))), gb=tuple(float(v) for v in M["gb"][i])), \
        float(M["t"][i] - t)


def both(det, st, r):
    a = Ctl(r, ap.POS_EDGE).project(det, st, 640, 360)
    b = Ctl(r, ap.POS_CENTRE).project(det, st, 640, 360)
    if a is None or b is None:
        return None
    return a, b


def recorded():
    out = []
    for fn in ("a1.jsonl", "a2.jsonl"):
        for line in open(os.path.join(ROOT, "e2ec-diag", fn)):
            r = json.loads(line)
            for bx in r.get("learned", []):
                st, dt = state_at(r["t"])
                if abs(dt) > 0.03:
                    continue
                x0, y0, bw, bh = bx["box"]
                det = dict(bbox=(x0, y0, bw, bh), cx=x0 + bw / 2, base_cx=x0 + bw / 2)
                row = dict(t=r["t"], box=bx["box"])
                for name, rad in RADII.items():
                    p = both(det, st, rad)
                    if p is None:
                        continue
                    (ex, ey, cut), (cx, cy, _) = p
                    row[name] = dict(edge=[ex, ey], centre=[cx, cy], d_mm=1000 * math.hypot(cx - ex, cy - ey), cut=cut)
                    row["range"] = math.hypot(ex, ey)
                if "range" in row:
                    out.append(row)
    return out


def render_box(xb, yb, q, gb, inflate):
    pos, R = K.camera_pose(q, gb)
    c = np.array([xb, yb, 0.006])
    pts = []
    for th in np.linspace(0, math.pi, 13):
        for ph in np.linspace(0, 2 * math.pi, 25):
            p = c + 0.006 * np.array([math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th)])
            uv = K.K.project(R.T @ (p - pos))
            if uv is None:
                return None
            pts.append(uv)
    pts = np.array(pts)
    u0, v0 = pts.min(0) - inflate / 2
    u1, v1 = pts.max(0) + inflate / 2
    if u0 < 0 or u1 > 640 or v0 < 0 or v1 > 359:
        return None
    return dict(bbox=(u0, v0, u1 - u0, v1 - v0), cx=(u0 + u1) / 2, base_cx=(u0 + u1) / 2)


def rendered(rec):
    # walking looks of those runs: the frames whose box lay furthest out
    far = sorted(rec, key=lambda r: -r["range"])[:40:8]
    out = []
    for r in far:
        st, _ = state_at(r["t"])
        for xb in np.arange(0.3, 1.01, 0.1):
            for yb in (0.0, 0.15, -0.15):
                for inf in (0, 4, 7):
                    det = render_box(xb, yb, st["q"], st["gb"], inf)
                    if det is None:
                        continue
                    row = dict(head=[round(st["q"][k], 2) for k in ("neck_pitch", "head_pitch", "head_yaw")],
                               x=round(float(xb), 2), y=yb, inflate=inf, bh=round(det["bbox"][3], 1))
                    for name, rad in RADII.items():
                        p = both(det, st, rad)
                        if p:
                            (ex, ey, _), (cx, cy, _) = p
                            row[name] = dict(edge_err_mm=round(1000 * math.hypot(ex - xb, ey - yb), 1),
                                             centre_err_mm=round(1000 * math.hypot(cx - xb, cy - yb), 1),
                                             d_mm=round(1000 * math.hypot(cx - ex, cy - ey), 1))
                    out.append(row)
    return out


def main():
    rec = recorded()
    print(f"recorded learned boxes with brain state: {len(rec)}")
    for lo, hi in ((0.0, 0.1), (0.1, 0.2), (0.2, 0.3), (0.3, 0.5)):
        sel = [r for r in rec if lo <= r["range"] < hi]
        if not sel:
            continue
        s = "  ".join(f"{n} median {np.median([r[n]['d_mm'] for r in sel if n in r]):.1f} max "
                      f"{np.max([r[n]['d_mm'] for r in sel if n in r]):.1f} mm" for n in RADII)
        print(f"  range {lo:.1f}-{hi:.1f} m n{len(sel)}: centre minus edge | {s}")
    ren = rendered(rec)
    print(f"rendered 12 mm ball boxes: {len(ren)} (heads {sorted(set(tuple(r['head']) for r in ren))})")
    for inf in (0, 4, 7):
        for n in RADII:
            sel = [r[n] for r in ren if r["inflate"] == inf and n in r]
            if sel:
                print(f"  inflate {inf} px, r {n}: |centre - edge| max {max(s['d_mm'] for s in sel):.1f} mm, "
                      f"median {np.median([s['d_mm'] for s in sel]):.1f}; error vs truth edge max "
                      f"{max(s['edge_err_mm'] for s in sel):.1f} centre max {max(s['centre_err_mm'] for s in sel):.1f}")
    json.dump(dict(recorded=rec, rendered=ren), open(os.path.join(HERE, "camcheck_far.json"), "w"), indent=0)


if __name__ == "__main__":
    main()
