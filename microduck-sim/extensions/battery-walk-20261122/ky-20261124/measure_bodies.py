"""Kinematics only: total mass, whole-robot COM (trunk_base frame, HOME = STAND keyframe = NEUTRAL_POSE, the stand61 /
groundpick61 default pose) and the COM against the heel and toe lines of the foot contact in that pose, for three bodies.
Foot-frame method of com-scale-plan-20261123/stand_geometry.py (sole plane fitted to the lowest 3 mm of the
*foot_collision geoms, x forward, heel = rearmost contact point of both feet, toe = foremost).
Writes body_20261104w_measure.json beside this file.
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path("/Users/xiangzheng/code/robotics/microduck-sim")
sys.path.insert(0, str(SIM / "microduck_rl/cmu/model"))
import apply_masses as am  # noqa: E402

BODIES = ["battery-20261104", "battery-20261104-w-20261124", "battery-v2m5-w918-20261123"]


def geom_points(m, d, g):
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[g]
        a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        return d.geom_xpos[g] + m.mesh_vert[a:a + n] @ d.geom_xmat[g].reshape(3, 3).T
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
        c = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * m.geom_size[g]
        return d.geom_xpos[g] + c @ d.geom_xmat[g].reshape(3, 3).T
    s = m.geom_size[g]
    R = d.geom_xmat[g].reshape(3, 3)
    half = s[1] if m.geom_type[g] in (mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_CYLINDER) else 0
    pts = []
    for t in np.linspace(-half, half, 5):
        for ang in np.linspace(0, 2 * np.pi, 72, endpoint=False):
            for dv in (np.array([np.cos(ang), np.sin(ang), 0]), np.array([np.cos(ang), 0, np.sin(ang)]),
                       np.array([0, np.cos(ang), np.sin(ang)])):
                pts.append(d.geom_xpos[g] + R @ (np.array([0, 0, t]) + s[0] * dv))
    return np.array(pts)


def measure(variant):
    spec, rep = am.build_scene(variant)
    m = am._compile(spec)
    d = mujoco.MjData(m)
    am.home_qpos(m, d)
    mujoco.mj_forward(m, d)
    total_g, com_trunk = am.mass_and_com(m)
    feet = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]
    assert feet, "no foot_collision geoms"
    allp = np.vstack([geom_points(m, d, g) for g in feet])
    zmin = allp[:, 2].min()
    low = allp[allp[:, 2] < zmin + 0.003]
    coef, *_ = np.linalg.lstsq(np.c_[low[:, 0], low[:, 1], np.ones(len(low))], low[:, 2], rcond=None)
    nrm = np.array([-coef[0], -coef[1], 1.0]); nrm /= np.linalg.norm(nrm)
    xf = np.array([1.0, 0, 0]) - nrm[0] * nrm; xf /= np.linalg.norm(xf)
    R = np.vstack([xf, np.cross(nrm, xf), nrm])
    tf = lambda p: (np.asarray(p) - low.mean(0)) @ R.T  # noqa: E731
    c = tf(low)
    heel, toe = c[:, 0].min(), c[:, 0].max()
    com = tf(d.subtree_com[1])
    tb = m.body("trunk_base").id
    return dict(variant=variant, total_g=round(float(total_g), 2), com_trunk_mm=[round(float(x), 2) for x in com_trunk],
                foot_len_mm=round((toe - heel) * 1e3, 1), com_from_heel_mm=round((com[0] - heel) * 1e3, 1),
                com_to_toe_mm=round((toe - com[0]) * 1e3, 1), com_height_mm=round(com[2] * 1e3, 1),
                com_lateral_mm=round(com[1] * 1e3, 1), trunk_g=round(float(m.body_mass[tb]) * 1e3, 2),
                bodies_g={b: round(r["after_g"], 2) for b, r in rep["bodies"].items()})


rows = [measure(v) for v in BODIES]
Path(__file__).with_name("body_20261104w_measure.json").write_text(json.dumps(rows, indent=1) + "\n")
for r in rows:
    print(json.dumps({k: v for k, v in r.items() if k != "bodies_g"}))
