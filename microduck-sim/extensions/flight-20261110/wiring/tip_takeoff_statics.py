"""Paper statics for the tip-point take-off (TIP-POINT-TAKEOFF.md): trunk pitch, COM and the fan-lift band per leg change.

For each pose along three straightening paths (ankles, hips, knees; pi/stand_pose.py conventions) from a start pose,
with the feet flat on the floor (sole frames of standsim.py, built at the old STAND), it prints:
  pitch   trunk_base pitch in the sole frame, deg, + = nose down (forward lean); the model's fans are vertical at 0
          (thrust_sites.json: the four axes are trunk z canted +-6 deg toward each other, so equal thrust is along z)
  cx, cz  whole-robot COM, mm ahead of the heel / above the sole
  cop(L)  centre of pressure, mm ahead of the heel, with total fan thrust L x weight shared equally by the four fans
          (forces at the thrust_sites lip centres along their axes, as flight.py applies them); the real foot tips back
          when it passes 6.25 mm and forward at 28.5 mm (check.json limits, tip sweeps 2026-11-23)
  band    the lift shares L in 0..0.95 whose CoP stays inside 6.25..28.5 mm
  tau(L)  e-fold time of the backward tip once the CoP sits on the heel: sqrt(cz / (g (1 - L))) (point-mass pendulum)
  slide   friction coefficient needed to hold the net horizontal fan force, |Fx| / N
Kinematics only, no simulation step. Run on the Mac mini next to standsim.py (scratch-fixedstand):
  ~/.venvs/flight-sim/bin/python tip_takeoff_statics.py MANIFEST.json THRUST_SITES.json [START_Q_JSON] > out.json
START_Q_JSON: a log row's "q" list (walk_brain NAMES order) to start from the robot's sagged pose; default the A7Z STAND.
"""
import json
import math
import sys

import numpy as np

import standsim as S

NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw",
         "left_ankle", "left_knee", "left_hip_pitch", "left_hip_roll", "left_hip_yaw",
         "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
BACK_MM, FRONT_MM = 6.25, 28.5
LIFTS = [round(0.05 * i, 2) for i in range(20)]
# pi/stand_pose.py STAND_POSE_20261122, the pose the A7Z brain holds now (its stand_pose.py predates the flightpack
# entry and ~/duck-stand-body is absent): NEUTRAL with ANKLE_BACK -0.045 and neck 0.25. Written out because the Mac mini
# mirror's stand_pose.py is older.
A7Z_STAND = {"right_hip_yaw": 0.0, "right_hip_roll": 0.0873, "right_hip_pitch": 0.4579, "right_knee": 0.0049,
             "right_ankle": -0.4080, "left_hip_yaw": 0.0, "left_hip_roll": -0.0873, "left_hip_pitch": -0.4579,
             "left_knee": -0.0049, "left_ankle": 0.4080, "neck_pitch": 0.25, "head_pitch": 0.3491,
             "head_yaw": 0.0, "head_roll": 0.0}


def path_pose(base, joint, d):
    """d > 0 straightens the trunk (tilts it back) on every path."""
    p = dict(base)
    if joint == "ankle":    # ANKLE_BACK a > 0 tilts the whole body back: right = base - a, left = base + a
        p["right_ankle"] -= d; p["left_ankle"] += d
    elif joint == "hip":    # hip h < 0 leans the trunk back over the hips: right = base + h, left = base - h
        p["right_hip_pitch"] -= d; p["left_hip_pitch"] += d
    elif joint == "knee":   # knee k as statics.py: right = base + k, left = base - k (sign tested below by pitch)
        p["right_knee"] += d; p["left_knee"] -= d
    return p


def state(p, fans):
    S.kpose(p)
    kd, m = S.G["kd"], S.G["m"]
    out = []
    for f in S.G["frames"]:
        b, Rsb, ob = f
        Rsw = Rsb @ kd.xmat[b].reshape(3, 3).T           # world -> sole rotation for this foot
        Rt = Rsw @ kd.xmat[S.G["tb"]].reshape(3, 3)        # trunk axes in the sole frame
        com = S.to_sole(kd.subtree_com[1], f) - np.array([S.G["heel"], 0, 0])
        F = []
        for fan in fans:
            pw = kd.xpos[S.G["tb"]] + kd.xmat[S.G["tb"]].reshape(3, 3) @ np.array(fan["position_m"])
            ps = S.to_sole(pw, f) - np.array([S.G["heel"], 0, 0])
            F.append((ps, Rt @ np.array(fan["thrust_axis"])))
        ex = Rt[:, 0]
        out.append((math.degrees(math.atan2(-ex[2], ex[0])), com, F))
    pitch = float(np.mean([o[0] for o in out]))
    com = np.mean([o[1] for o in out], axis=0)
    F = [(np.mean([o[2][i][0] for o in out], axis=0), np.mean([o[2][i][1] for o in out], axis=0)) for i in range(len(fans))]
    return pitch, com, F


def cop(com, F, L, W=1.0):
    T = L * W / len(F)
    N = W - sum(T * a[2] for _, a in F)
    tau = W * com[0] + sum(T * (p[2] * a[0] - p[0] * a[2]) for p, a in F)
    fx = sum(T * a[0] for _, a in F)
    return (tau / N if N > 1e-6 else float("nan")), (abs(fx) / N if N > 1e-6 else float("inf"))


def row(p, fans):
    pitch, com, F = state(p, fans)
    cops = {L: cop(com, F, L) for L in LIFTS}
    band = [L for L in LIFTS if BACK_MM / 1e3 <= cops[L][0] <= FRONT_MM / 1e3]
    return {"pitch_deg": round(pitch, 2), "cx_mm": round(com[0] * 1e3, 2), "cz_mm": round(com[2] * 1e3, 1),
            "cop_mm": {str(L): round(cops[L][0] * 1e3, 1) for L in (0.0, 0.3, 0.5, 0.7, 0.9)},
            "band": [band[0], band[-1]] if band else None,
            "slide_mu": {str(L): round(cops[L][1], 3) for L in (0.5, 0.7, 0.9)},
            "tau_s": {str(L): round(math.sqrt(com[2] / (9.81 * (1 - L))), 3) for L in (0.0, 0.5, 0.7, 0.9)}}


def main():
    man, sites = sys.argv[1], sys.argv[2]
    fans = json.load(open(sites))["fans"]
    S.G.clear(); S.setup_world(man, 7.2)
    starts = {"a7z_stand_goal": dict(A7Z_STAND)}
    if len(sys.argv) > 3:
        q = json.loads(sys.argv[3])
        starts["logged_q"] = {n: float(v) for n, v in zip(NAMES, q)}
    res = {"mass_g": round(S.G["mass"] * 1e3, 1), "limits_mm": [BACK_MM, FRONT_MM], "starts": {}}
    for sname, base in starts.items():
        r0 = row(base, fans)
        paths = {}
        for joint in ("ankle", "hip", "knee"):
            steps = []
            for i in range(-20, 31):  # d < 0 leans the trunk forward first (the pre-lean of TIP-POINT-TAKEOFF.md)
                d = round(0.01 * i, 3)
                steps.append(dict(d_rad=d, **row(path_pose(base, joint, d), fans)))
            i0 = next(i for i, s in enumerate(steps) if s["d_rad"] == 0.0)
            p1 = steps[i0 + 1]["pitch_deg"] - steps[i0]["pitch_deg"]
            vert = next((s["d_rad"] for s in steps if s["pitch_deg"] <= 0.0), None)
            tip0 = next((s["d_rad"] for s in steps if s["cx_mm"] < BACK_MM), None)
            paths[joint] = {"pitch_per_0.01rad_deg": round(p1, 3),
                            "cx_per_0.01rad_mm": round(steps[i0 + 1]["cx_mm"] - steps[i0]["cx_mm"], 3),
                            "d_fans_vertical_rad": vert, "d_back_tip_no_lift_rad": tip0, "steps": steps}
        res["starts"][sname] = {"pose": {k: round(v, 4) for k, v in base.items()}, "start": r0, "paths": paths}
    json.dump(res, sys.stdout, indent=1)


if __name__ == "__main__":
    main()
