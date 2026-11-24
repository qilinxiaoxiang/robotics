"""Static feasibility of the bend along the phase, kinematics only (MuJoCo forward kinematics, no simulation step, no
mjlab), for three bodies. Writes bend_statics.txt beside this file.

Reference pose: neither ground-pick recipe has a joint reference for the descent. Pollen's rewards are task-space
(mouth proximity, return pose to HOME; microduck_ground_pick_env_cfg.py 188-256) and bend4 adds a trunk-pitch band
and knee terms (cmu_skill_env_cfg.py 82-99). The stand-in used here is the pose groundpick61 holds on Pollen's body:
the median of joints_at_max_pitch over the held episodes of ky-20261124/controls/bend_pollen_robot.json. It is
blended linearly from HOME, with blend = phase / 0.33 (the bend4 hold phase). That path is an interpolation, not a
recorded trajectory.
Placement: feet flat (the body is turned so the left foot has its HOME orientation; skill_torque.py's place_flat).
Heel and toe edges: the foot-frame method of measure_bodies.py (sole points within 3 mm of the lowest point of the
*foot_collision geoms; heel = rearmost, toe = foremost along world x).
Torques: skill_torque.py's quasi-static method (each leg carries half of everything outside the legs plus its own
segments above the joint; all weight on the feet), worse leg per joint. These are only valid while the COM is over
the feet.
"""
import json
import statistics
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path("/Users/xiangzheng/code/robotics/microduck-sim")
sys.path.insert(0, str(SIM / "microduck_rl/cmu/model"))
import apply_masses as am  # noqa: E402

HERE = Path(__file__).resolve().parent
CTRL = HERE.parent / "ky-20261124/controls/bend_pollen_robot.json"
BODIES = [("current (918 g)", "battery-v2m5-w918-20261123"), ("2026-11-01 battery", "battery-20261104"),
          ("Pollen", "official")]
G = 9.81
LIMIT = 0.538


def geom_points(m, d, g):
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[g]
        a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        return d.geom_xpos[g] + m.mesh_vert[a:a + n] @ d.geom_xmat[g].reshape(3, 3).T
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
        c = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * m.geom_size[g]
        return d.geom_xpos[g] + c @ d.geom_xmat[g].reshape(3, 3).T
    s, R = m.geom_size[g], d.geom_xmat[g].reshape(3, 3)
    half = s[1] if m.geom_type[g] in (mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_CYLINDER) else 0
    pts = []
    for t in np.linspace(-half, half, 5):
        for ang in np.linspace(0, 2 * np.pi, 36, endpoint=False):
            for dv in (np.array([np.cos(ang), np.sin(ang), 0]), np.array([np.cos(ang), 0, np.sin(ang)])):
                pts.append(d.geom_xpos[g] + R @ (np.array([0, 0, t]) + s[0] * dv))
    return np.array(pts)


def held_pose():
    c = json.loads(CTRL.read_text())
    names = c["joint_names"]
    held = [e for e in c["episodes_detail"] if e.get("held_4s") and e.get("joints_at_max_pitch")]
    return {names[i]: statistics.median(e["joints_at_max_pitch"][i] for e in held) for i in range(len(names))}, len(held)


def run(label, variant, target):
    spec, _ = am.build_scene(variant)
    m = am._compile(spec)
    d = mujoco.MjData(m)
    am.home_qpos(m, d)
    jn = [m.joint(i).name.split("/")[-1] for i in range(m.njnt)]
    hinge = [i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
    qa = m.jnt_qposadr
    home = {jn[i]: float(d.qpos[qa[i]]) for i in hinge}
    root = next(i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE)

    def find(side, part):
        return next(i for i in hinge if side in jn[i] and part in jn[i] and not jn[i].startswith("passive_"))

    def subtree(b):
        out = {b}
        for c in range(m.nbody):
            p = c
            while p > 0:
                if p == b:
                    out.add(c)
                    break
                p = m.body_parentid[p]
        return out

    legs = {s: [find(s, p) for p in ("hip_pitch", "knee", "ankle")] for s in ("left", "right")}
    leg_body = {s: subtree(m.jnt_bodyid[find(s, "hip_yaw")]) for s in ("left", "right")}
    upper = set(range(1, m.nbody)) - leg_body["left"] - leg_body["right"]
    foot = m.jnt_bodyid[find("left", "ankle")]
    feet_g = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]

    def place(pose, quat=(1, 0, 0, 0)):
        d.qpos[:] = m.qpos0
        d.qpos[qa[root]:qa[root] + 3] = (0, 0, 0.3)
        d.qpos[qa[root] + 3:qa[root] + 7] = quat
        for i in hinge:
            if jn[i] in pose:
                d.qpos[qa[i]] = pose[jn[i]]
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)

    place(home)
    flat = d.xquat[foot].copy()

    def place_flat(pose):
        place(pose)
        qf = d.xquat[foot].copy()
        t = np.zeros(4)
        mujoco.mju_mulQuat(t, flat, np.array([qf[0], -qf[1], -qf[2], -qf[3]]))
        place(pose, t)
        return t

    rows = []
    for k in range(12):
        ph = round(min(0.33, 0.03 * k), 2)
        b = ph / 0.33
        pose = {n: home[n] + b * (target.get(n, home[n]) - home[n]) for n in home}
        q = place_flat(pose)
        pts = np.vstack([geom_points(m, d, g) for g in feet_g])
        low = pts[pts[:, 2] < pts[:, 2].min() + 0.003]
        heel, toe = low[:, 0].min(), low[:, 0].max()
        com = (m.body_mass[1:, None] * d.xipos[1:]).sum(0) / m.body_mass[1:].sum()
        tq = {}
        for s in ("left", "right"):
            for j in legs[s]:
                own = leg_body[s] - subtree(m.jnt_bodyid[j])
                tau = 0.0
                for bb, w in [(bb, 0.5) for bb in upper] + [(bb, 1.0) for bb in own]:
                    r = d.xipos[bb] - d.xanchor[j]
                    tau += float(np.dot(d.xaxis[j], np.cross(r, np.array([0, 0, -m.body_mass[bb] * G * w]))))
                tq[jn[j]] = abs(tau)
        pj = {p: max(v for kk, v in tq.items() if p in kk) for p in ("hip_pitch", "knee", "ankle")}
        trunk_pitch = np.degrees(2 * np.arctan2(q[2], q[0]))
        rows.append((ph, (com[0] - heel) * 1e3, (toe - com[0]) * 1e3, trunk_pitch, pj))
    mass = float(m.body_mass.sum()) * 1000
    out = [f"{label}: {variant}, {mass:.0f} g, foot length {(rows[0][1] + rows[0][2]):.1f} mm"]
    out.append("  phase  COM-heel mm  toe-COM mm  over feet  trunk pitch deg  hip_pitch / knee / ankle N m (limit "
               f"{LIMIT})")
    for ph, fh, ft, tp, pj in rows:
        inside = "yes" if fh >= 0 and ft >= 0 else ("NO, behind heel" if fh < 0 else "NO, past toe")
        out.append(f"  {ph:.2f}   {fh:+7.1f}      {ft:+7.1f}     {inside:15s} {tp:+6.1f}        "
                   f"{pj['hip_pitch']:.3f} / {pj['knee']:.3f} / {pj['ankle']:.3f}")
    return out


def main():
    target, n_held = held_pose()
    lines = [__doc__.strip(), "", f"held pose from {n_held} held episodes of {CTRL.name}: " +
             ", ".join(f"{k} {v:+.3f}" for k, v in target.items() if "hip_pitch" in k or "knee" in k or "ankle" in k
                       or k == "neck_pitch" or k == "head_pitch"), ""]
    for label, v in BODIES:
        lines += run(label, v, target) + [""]
    (HERE / "bend_statics.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[-45:]))


if __name__ == "__main__":
    main()
