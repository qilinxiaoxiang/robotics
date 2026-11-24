"""Which physical point of the head is lowest in a logged pose, against the sim's "mouth" point (mouth_tip site).
Forward kinematics only (no simulation step), same placement as pose_replay.py.

    ~/.venvs/microduck-dyn/bin/python head_point_check.py LOG.jsonl T [T ...]      T in s from the log's first row

The K1 rehearsal's "mouth lowest" (brain_sim_check.py, gp["mouth_min_z"]) is the world height of site mouth_tip on
the head body jaw_soft. The head body's local frame is x up, y left, z back (brain_sim_check.py SP_MOUTH_PIVOT and
_uf); the script checks this against the world axes in the HOME pose before using it. Positions below are given in
that frame as forward / left / up in mm, relative to the mouth_tip site.
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path("/Users/xiangzheng/code/robotics/microduck-sim")
sys.path.insert(0, str(SIM / "microduck_rl/cmu/model"))
sys.path.insert(0, str(SIM / "extensions/battery-walk-20261122/k1-launch-20261124"))
import apply_masses as am  # noqa: E402
from bend_statics import geom_points  # noqa: E402

Q = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
     "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]


def rows_at(path, times):
    out, t0, want = {}, None, sorted(times)
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if t0 is None:
                t0 = r["t"]
            while want and r["t"] - t0 >= want[0]:
                out[want.pop(0)] = r
            if not want:
                break
    return out


def gravity_quat(gb):
    gb = np.asarray(gb, float) / np.linalg.norm(gb)
    axis = np.cross(gb, np.array([0, 0, -1.0]))
    s, c = np.linalg.norm(axis), float(np.dot(gb, np.array([0, 0, -1.0])))
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, axis / s if s > 1e-9 else np.array([0, 1.0, 0]), np.arctan2(s, c))
    return quat, gb


def main():
    variant = json.loads((SIM / "microduck_rl/cmu/model/current.json").read_text())["variant"]
    spec, _ = am.build_scene(variant)
    m = am._compile(spec)
    d = mujoco.MjData(m)
    jn = [m.joint(i).name.split("/")[-1] for i in range(m.njnt)]
    qa = m.jnt_qposadr
    root = next(i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE)
    jid = {n: jn.index(n) for n in Q}
    mouth = m.site("mouth_tip").id
    head_b = m.site_bodyid[mouth]
    # head frame -> (forward, left, up): local x up, y left, z back
    to_flu = np.array([[0, 0, -1.0], [0, 1.0, 0], [1.0, 0, 0]])

    def below(b, top):
        while b > 0:
            if b == top:
                return True
            b = m.body_parentid[b]
        return False

    head_top = m.jnt_bodyid[jid["neck_pitch"]]
    head_g = [g for g in range(m.ngeom) if below(m.geom_bodyid[g], head_top)]
    feet_g = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]

    def meshname(g):
        return m.mesh(m.geom_dataid[g]).name if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else "-"

    # frame check in HOME (upright, level trunk): head local axes in world
    am.home_qpos(m, d)
    mujoco.mj_kinematics(m, d)
    Rh = d.xmat[head_b].reshape(3, 3)
    print(f"model {variant}; mouth_tip site on body {m.body(head_b).name} at local "
          f"{np.round(m.site_pos[mouth] * 1000, 1).tolist()} mm (x up, y left, z back)")
    print(f"HOME frame check: head local x -> world {np.round(Rh[:, 0], 2).tolist()}, z -> world "
          f"{np.round(Rh[:, 2], 2).tolist()} (expect x near +z world, z near -x world)")

    path, times = sys.argv[1], [float(x) for x in sys.argv[2:]]
    rows = rows_at(path, times)
    for t in times:
        r = rows[t]
        quat, gb = gravity_quat(r["gb"])
        d.qpos[:] = m.qpos0
        d.qpos[qa[root]:qa[root] + 3] = (0, 0, 0.3)
        d.qpos[qa[root] + 3:qa[root] + 7] = quat
        for n, v in zip(Q, r["q"]):
            d.qpos[qa[jid[n]]] = v
        mujoco.mj_kinematics(m, d)
        floor = min(geom_points(m, d, g)[:, 2].min() for g in feet_g)
        best = None
        per_mesh = {}
        for g in head_g:
            p = geom_points(m, d, g)
            k = int(np.argmin(p[:, 2]))
            z = p[k, 2] - floor
            mn = meshname(g)
            per_mesh[mn] = min(per_mesh.get(mn, 9), z)
            if best is None or z < best[0]:
                best = (z, g, p[k])
        z, g, pw = best
        Rh = d.xmat[head_b].reshape(3, 3)
        ph = Rh.T @ (pw - d.xpos[head_b])
        rel = to_flu @ (ph - m.site_pos[mouth])
        mz = d.site_xpos[mouth, 2] - floor
        pitch = np.degrees(np.arctan2(gb[0], -gb[2]))
        print(f"\nt={t:.2f} s mode {r.get('mode')} trunk pitch {pitch:+.1f} deg | mouth_tip {mz * 1000:+.1f} mm | lowest "
              f"{z * 1000:+.1f} mm geom {m.geom(g).name or 'geom' + str(g)} mesh {meshname(g)} body "
              f"{m.body(m.geom_bodyid[g]).name} | lowest vs mouth_tip: fwd {rel[0] * 1000:+.0f} left "
              f"{rel[1] * 1000:+.0f} up {rel[2] * 1000:+.0f} mm | mouth minus lowest {(mz - z) * 1000:+.1f} mm")
        print("   lowest per mesh (mm): " + ", ".join(f"{k} {v * 1000:+.0f}" for k, v in
                                                       sorted(per_mesh.items(), key=lambda kv: kv[1])[:6]))


main()
