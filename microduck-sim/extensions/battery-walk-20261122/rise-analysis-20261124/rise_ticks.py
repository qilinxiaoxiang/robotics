"""Sit rise on the robot, tick level: servo goal (written ticks -> model rad), measured angle, error, current.

    ~/.venvs/microduck-dyn/bin/python rise_ticks.py LOG.jsonl T_START T_END [STEP_S]   (s from first row)

The tick -> model rad map of each servo is fitted from the log itself (pos_tick against q, linear, all rows), and
applied to goal_tick, so the goal is exactly what was written to the servo. The policy goal default + action is also
rebuilt (default = median of goal - action over policy ticks) to check for clamps. q is servo-ID order 1..14;
action is OBSERVATION_DOF_ORDER.
"""
import json
import math
import sys

import numpy as np

Q = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
     "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
POL = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
       "head_yaw", "head_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
RANGE = {n: (-1.5708, 1.5708) for n in Q}
RANGE["neck_pitch"] = (-1.5708, 1.0472)
SHOW = ["right_ankle", "left_ankle", "right_knee", "left_knee", "right_hip_pitch", "left_hip_pitch", "neck_pitch"]
AB = {"right_ankle": "aR", "left_ankle": "aL", "right_knee": "kR", "left_knee": "kL", "right_hip_pitch": "hR",
      "left_hip_pitch": "hL", "neck_pitch": "nk"}


def load(path):
    rows, t0 = [], None
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            t0 = r["t"] if t0 is None else t0
            r["ts"] = r["t"] - t0
            rows.append(r)
    return rows


def main():
    path, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    step = float(sys.argv[4]) if len(sys.argv) > 4 else 0.1
    rows = load(path)
    P = np.array([r["pos_tick"] for r in rows if r.get("pos_tick")], float)
    QQ = np.array([r["q"] for r in rows if r.get("pos_tick")], float)
    fit = [np.polyfit(P[:, j], QQ[:, j], 1) for j in range(14)]
    res = [float(np.abs(np.polyval(fit[j], P[:, j]) - QQ[:, j]).max()) for j in range(14)]
    if "--fit" in sys.argv:
        print("tick->rad fit (slope, offset, max residual rad):")
        for j, n in enumerate(Q):
            print(f"  {n:16s} {fit[j][0]:+.6f} {fit[j][1]:+.4f} {res[j]:.4f}")
    gidx = {n: j for j, n in enumerate(Q)}
    # default from policy ticks in sit mode
    diffs = {n: [] for n in POL}
    for r in rows:
        if r.get("mode") == "sit" and r.get("action") and r.get("goal_tick"):
            g = r["goal_tick"]
            for k, n in enumerate(POL):
                j = gidx[n]
                gr = float(np.polyval(fit[j], g[str(j + 1)]))
                diffs[n].append(gr - r["action"][k])
    default = {n: float(np.median(v)) if v else 0.0 for n, v in diffs.items()}
    if "--fit" in sys.argv:
        print("implied default (median goal - action), spread p5..p95:")
        for n in POL:
            v = np.array(diffs[n])
            print(f"  {n:16s} {default[n]:+.3f}  {np.percentile(v, 5):+.3f}..{np.percentile(v, 95):+.3f}")
    hdr = "     t  pitch prate  " + "  ".join(f"{AB[n]}:goal  meas   err" for n in SHOW) + "   legmA  curR_knee curL_knee flag"
    print(hdr)
    nxt = a
    for r in rows:
        t = r["ts"]
        if t < a or t > b or t < nxt:
            continue
        nxt = t + step
        x, y, z = r["gb"]
        pitch = math.degrees(math.atan2(x, -z))
        prate = (r.get("gyro_body") or [0, 0, 0])[1]
        g = r.get("goal_tick") or {}
        act = r.get("action") or [0.0] * 14
        cells = []
        for n in SHOW:
            j = gidx[n]
            gr = float(np.polyval(fit[j], g[str(j + 1)])) if g else float("nan")
            pg = default[n] + act[POL.index(n)]
            lo, hi = RANGE[n]
            mark = "*" if (pg < lo - 1e-3 or pg > hi + 1e-3) else " "
            cells.append(f"{gr:+5.2f}{mark}{r['q'][j]:+5.2f} {r['q'][j] - gr:+5.2f}")
        cur = r.get("cur_ma") or [0] * 14
        print(f"{t:7.2f} {pitch:+5.1f} {prate:+5.2f}  " + "  ".join(cells) +
              f"  {r.get('legs_ma') or 0:6.0f} {cur[1]:6d} {cur[6]:6d}   {r.get('sit_phase')}/{r.get('sit_flag')}")


main()
