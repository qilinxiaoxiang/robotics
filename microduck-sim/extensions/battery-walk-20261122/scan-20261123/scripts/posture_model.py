"""Current model at the scan's logged joint angles: sole pitch/roll at the IMU trunk pose, and the trunk pitch that
puts the mean sole pitch at zero (feet flat), roll kept. Read-only kinematics, no stepping.
    python posture_model.py <scene_current.xml> <dir>"""
import json
import math
import sys

import mujoco
import numpy as np

xml, S = sys.argv[1:3]
IDS = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
       "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
P = json.load(open(f"{S}/poses.json"))["scan"]
qd = dict(zip(IDS, P["q"]))
qd["head_roll"] += math.radians(-3.5)
qd["head_yaw"] += math.radians(-5.0)
fs = [m.site("left_foot").id, m.site("right_foot").id]


def quat(p, r):
    qy = np.array([math.cos(p / 2), 0, math.sin(p / 2), 0]); qx = np.array([math.cos(r / 2), math.sin(r / 2), 0, 0])
    q = np.zeros(4); mujoco.mju_mulQuat(q, qy, qx)
    return q


def setp(p, r):
    d.qpos[:] = 0; d.qpos[3:7] = quat(p, r)
    for n, v in qd.items():
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
    mujoco.mj_kinematics(m, d)
    out = []
    for b in ("ankle_left", "ankle_right"):
        g = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(b).id and m.geom_group[g] == 3][0]
        mid = m.geom_dataid[g]
        V = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        w, v = np.linalg.eigh(np.cov((V - V.mean(0)).T))
        n = d.geom_xmat[g].reshape(3, 3) @ v[:, 0]
        n = n if n[2] > 0 else -n
        # sole plane normal: n_x > 0 = toe lower than heel; n_y > 0 = left edge lower
        out.append((math.degrees(math.atan2(n[0], n[2])), math.degrees(math.atan2(n[1], n[2]))))
    return out  # (toe-down deg, left-edge-down deg) per foot (left, right)


gb = np.array(P["gb"]) / np.linalg.norm(P["gb"])
p_imu, r_imu = math.asin(gb[0]), math.atan2(-gb[1], -gb[2])
fp = setp(p_imu, r_imu)
lo, hi = math.radians(-30), math.radians(30)
f = lambda p: float(np.mean([a for a, _ in setp(p, r_imu)]))
for _ in range(60):
    mid = (lo + hi) / 2
    if f(lo) * f(mid) <= 0:
        hi = mid
    else:
        lo = mid
pflat = (lo + hi) / 2
res = dict(imu_trunk_pitch_deg=math.degrees(p_imu), imu_trunk_roll_deg=math.degrees(r_imu),
           sole_at_imu_pose_left_pitch_roll=fp[0], sole_at_imu_pose_right_pitch_roll=fp[1],
           feet_flat_trunk_pitch_deg=math.degrees(pflat), sole_at_flat=setp(pflat, r_imu),
           note="sole site x axis: + pitch = toe down; site y roll sign as MuJoCo site frame")
print(json.dumps(res, indent=1))
json.dump(res, open(f"{S}/posture_model.json", "w"), indent=1)
