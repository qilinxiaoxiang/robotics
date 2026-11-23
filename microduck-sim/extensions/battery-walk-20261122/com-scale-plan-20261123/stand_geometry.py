"""Kinematics only: fore-aft geometry of the current model in the brain's Fixed-stand pose.

Prints, in a sole-aligned frame (x forward along the foot, origin at the rearmost sole point of both feet):
foot length, heel edge, toe edge, ankle axes, whole-robot COM; then the scale prediction for a pencil layout.
"""
import hashlib
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path(__file__).resolve().parents[3]  # .../microduck-sim
MODEL_DIR = SIM / "microduck_rl/cmu/model"
sys.path.insert(0, str(MODEL_DIR))
sys.path.insert(0, str(SIM / "guide/firmware/pi"))
import apply_masses as am  # noqa: E402
from stand_pose import STAND_POSE  # noqa: E402

cur = json.loads((MODEL_DIR / "current.json").read_text())
h = hashlib.sha256((MODEL_DIR.parents[1] / cur["mass_manifest"]).read_bytes()).hexdigest()
print("variant", cur["variant"], "manifest sha ok", h == cur["mass_manifest_sha256"])
spec, _ = am.build_scene(cur["variant"])
m = spec.compile()
d = mujoco.MjData(m)
mujoco.mj_resetData(m, d)
d.qpos[3] = 1.0
for name, v in STAND_POSE.items():
    d.qpos[m.jnt_qposadr[m.joint(name).id]] = v
mujoco.mj_forward(m, d)
print("total mass g", round(m.body_mass.sum() * 1000, 2))

# Foot collision geoms: geoms on the two foot bodies (lowest bodies) that collide.
def body_chain_leaf(prefix):
    return [b for b in range(m.nbody) if m.body(b).name.startswith(prefix)]

foot_geoms = []
for g in range(m.ngeom):
    nm = m.geom(g).name or ""
    if nm.endswith("foot_collision"):
        foot_geoms.append(g)
print("foot geoms", [m.geom(g).name for g in foot_geoms])


def geom_points(g):
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[g]
        a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[a:a + n]
        return d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
        s = m.geom_size[g]
        c = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * s
        return d.geom_xpos[g] + c @ d.geom_xmat[g].reshape(3, 3).T
    s = m.geom_size[g]
    r = s[0]
    pts = []
    R = d.geom_xmat[g].reshape(3, 3)
    half = s[1] if m.geom_type[g] in (mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_CYLINDER) else 0
    for t in np.linspace(-half, half, 5):
        for ang in np.linspace(0, 2 * np.pi, 72, endpoint=False):
            for dirv in (np.array([np.cos(ang), np.sin(ang), 0]), np.array([np.cos(ang), 0, np.sin(ang)]), np.array([0, np.cos(ang), np.sin(ang)])):
                pts.append(d.geom_xpos[g] + R @ (np.array([0, 0, t]) + r * dirv))
    return np.array(pts)


pts = {g: geom_points(g) for g in foot_geoms}
allp = np.vstack(list(pts.values()))
# Sole plane: fit the lowest 3 mm of foot points; feet flat means this plane is the floor.
zmin = allp[:, 2].min()
low = allp[allp[:, 2] < zmin + 0.003]
A = np.c_[low[:, 0], low[:, 1], np.ones(len(low))]
coef, *_ = np.linalg.lstsq(A, low[:, 2], rcond=None)
nrm = np.array([-coef[0], -coef[1], 1.0]); nrm /= np.linalg.norm(nrm)
print("sole plane tilt vs base level deg: pitch %.2f roll %.2f" % (np.degrees(np.arctan(coef[0])), np.degrees(np.arctan(coef[1]))))
# Frame: z = sole normal, x = forward (world x projected onto plane). Check which way the robot faces.
xw = np.array([1.0, 0, 0]); xf = xw - xw.dot(nrm) * nrm; xf /= np.linalg.norm(xf)
yf = np.cross(nrm, xf)
R = np.vstack([xf, yf, nrm])  # world -> foot frame rows
com = d.subtree_com[0] if m.body(0).name == "world" else d.subtree_com[1]
com = d.subtree_com[1]


def tf(p):
    return (np.asarray(p) - low.mean(0)) @ R.T


contact = tf(low)
heel = contact[:, 0].min(); toe = contact[:, 0].max()
print("which way is forward: head body x (foot frame) mm",
      round(tf(d.xpos[m.body("yaw_roll_motion").id])[0] * 1000, 1) if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "yaw_roll_motion") >= 0 else "n/a")
for g in foot_geoms:
    c = tf(pts[g][pts[g][:, 2] < zmin + 0.003]) if (pts[g][:, 2] < zmin + 0.003).any() else None
    if c is not None:
        print("  %-16s contact x %.1f..%.1f mm  y %.1f..%.1f" % (m.geom(g).name, c[:, 0].min() * 1e3, c[:, 0].max() * 1e3, c[:, 1].min() * 1e3, c[:, 1].max() * 1e3))
c_com = tf(com)
print("heel edge 0 (rearmost contact), toe edge %.1f mm, foot contact length %.1f mm" % ((toe - heel) * 1e3, (toe - heel) * 1e3))
print("COM from heel edge %.1f mm, from toe edge %.1f mm, height above sole %.1f mm, lateral %.1f" % (
    (c_com[0] - heel) * 1e3, (toe - c_com[0]) * 1e3, c_com[2] * 1e3, c_com[1] * 1e3))
for j in ("right_ankle", "left_ankle"):
    a = tf(d.xanchor[m.joint(j).id])
    print("%s axis from heel %.1f mm, height %.1f mm" % (j, (a[0] - heel) * 1e3, a[2] * 1e3))
# Per-foot heel edge (are both heels on one line?)
for side in ("right", "left"):
    sp = [g for g in foot_geoms if side in (m.body(m.geom_bodyid[g]).name + m.geom(g).name)]
    if sp:
        c = tf(np.vstack([pts[g] for g in sp]))
        c = c[c[:, 2] < 0.003]
        print("%s foot contact from common heel %.1f..%.1f mm" % (side, (c[:, 0].min() - heel) * 1e3, (c[:, 0].max() - heel) * 1e3))
# Sensitivity of COM x to pose: neck +-0.1, ankle +-0.02 (servo sag)
base = c_com[0]
for jn, dv in (("neck_pitch", 0.1), ("head_pitch", 0.1), ):
    q0 = d.qpos.copy()
    d.qpos[m.jnt_qposadr[m.joint(jn).id]] += dv
    mujoco.mj_forward(m, d)
    print("COM x shift for %s +%.2f rad: %.2f mm (base frame)" % (jn, dv, (tf(d.subtree_com[1])[0] - base) * 1e3))
    d.qpos[:] = q0
    mujoco.mj_forward(m, d)

# Heel shape: rearmost sole point at several heights above the floor.
allc = tf(allp)
for hz in (0.0002, 0.0005, 0.001, 0.002, 0.003, 0.005):
    sel = allc[allc[:, 2] < allc[:, 2].min() + hz]
    print("points within %.1f mm of floor: x %.1f..%.1f mm (rel. heel edge above)" % (hz * 1e3, (sel[:, 0].min() - heel) * 1e3, (sel[:, 0].max() - heel) * 1e3))

# Heel reference against a vertical stop of height s, with the whole robot pitched forward by p deg about the
# sole (rocker lean): c = COM x minus the rearmost foot point lying below height s above the lowest point.
print("c (COM ahead of stop face), mm, by forward pitch of the whole robot and stop height:")
for p in (0.0, 2.0, 3.6, 4.0, 6.0):
    a = np.radians(p)
    Ry = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])  # forward pitch: +x top goes forward
    P = allc @ Ry.T
    C = c_com @ Ry.T
    z0 = P[:, 2].min()
    row = []
    for s in (2.0, 3.0, 5.0, 7.0, 10.0):
        sel = P[P[:, 2] < z0 + s / 1e3]
        row.append("s%.0f %.1f" % (s, (C[0] - sel[:, 0].min()) * 1e3))
    lowx = P[P[:, 2] < z0 + 0.0002][:, 0]
    print("  pitch %+.1f: %s | lowest sole point x - COM x = %.1f mm | COM height %.1f" % (p, "  ".join(row), (lowx.mean() - C[0]) * 1e3, (C[2] - z0) * 1e3))
