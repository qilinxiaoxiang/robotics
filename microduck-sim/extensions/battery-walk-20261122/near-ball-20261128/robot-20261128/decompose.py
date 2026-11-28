"""Which joints put the beak tip left at phase 0.39: tip y (t0 object frame, feet fixed) with all joints as measured,
then with head yaw+roll, or both hip yaws, put back to their values at phase 0.30. usage: python3.12 decompose.py eps.pkl"""
import math, pickle, sys
import numpy as np
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
import duck_kin as dk
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
K = dk.DuckKin()


def feet(q, gb):
    Rs, ps = K.place(q, gb)
    cs, hd = [], []
    for g in K.feet:
        v = (g["v"] @ g["R"].T + g["p"]) @ Rs[g["body"]].T + ps[g["body"]]
        cs.append(v.mean(0)[:2]); xy = v[:, :2] - v[:, :2].mean(0)
        a = np.linalg.eigh(xy.T @ xy)[1][:, -1]; a = -a if a[0] < 0 else a
        hd.append(math.atan2(a[1], a[0]))
    return (cs[0] + cs[1]) / 2, float(np.mean(hd))


def tipy(q, gb, c0, h0):
    p = K.mouth_tip(q, gb); c, h = feet(q, gb); d = p[:2] - c
    f = np.array([math.cos(h) * d[0] + math.sin(h) * d[1], -math.sin(h) * d[0] + math.cos(h) * d[1]])
    o = c0 + np.array([math.cos(h0) * f[0] - math.sin(h0) * f[1], math.sin(h0) * f[0] + math.cos(h0) * f[1]])
    return o


for e in pickle.load(open(sys.argv[1], "rb")):
    R = [r for r in e["rows"] if r["q"] and r["gb"] and r["mode"] == "seepick"]
    at = lambda ph: next(r for r in R if r["sp_phase"] is not None and r["sp_phase"] >= ph)
    r0 = R[0]; ra = at(0.30); rb = at(0.39)
    c0, h0 = feet(dict(zip(NAMES, r0["q"])), r0["gb"])
    qa, qb = dict(zip(NAMES, ra["q"])), dict(zip(NAMES, rb["q"]))
    full = tipy(qb, rb["gb"], c0, h0)
    nohead = tipy(dict(qb, head_yaw=qa["head_yaw"], head_roll=qa["head_roll"]), rb["gb"], c0, h0)
    nohip = tipy(dict(qb, left_hip_yaw=qa["left_hip_yaw"], right_hip_yaw=qa["right_hip_yaw"]), rb["gb"], c0, h0)
    before = tipy(qa, ra["gb"], c0, h0)
    print(f"{r0['t']:.1f} tip y @0.30 {before[1]*100:+.1f} cm -> @0.39 {full[1]*100:+.1f} | head yaw/roll held at 0.30 values: {nohead[1]*100:+.1f}"
          f" | hip yaws held: {nohip[1]*100:+.1f}  (head_yaw {math.degrees(qa['head_yaw']):+.1f}->{math.degrees(qb['head_yaw']):+.1f} deg,"
          f" hip yaw L {math.degrees(qa['left_hip_yaw']):+.1f}->{math.degrees(qb['left_hip_yaw']):+.1f} R {math.degrees(qa['right_hip_yaw']):+.1f}->{math.degrees(qb['right_hip_yaw']):+.1f})")
