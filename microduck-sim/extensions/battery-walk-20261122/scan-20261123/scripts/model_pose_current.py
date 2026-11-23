"""Pose the CURRENT sim model (scene_current.xml, battery-v2m5-w918) at the logged scan pose and write per-body surface
points in the foot frame, in the scan-20261101 format (model_<pose>.npz: pts, lab, names, gcolor; model_sites.json),
plus the backpack/head references used by this study.

    python model_pose_current.py <scene_current.xml> <dir> <manifest.json> [backpack_cut_x_m]

Trunk orientation from the pose's trimmed gravity gb (same convention as com_statics.py quat_from_gb), joints from
poses.json (IDS order) plus the hidden head zero shifts (head_roll -3.5, head_yaw -5 deg; hip shifts are off since
16:54), lowest sole-collision vertex on z = 0, trunk xy at 0 (the scan-20261101 foot frame).
Trunk visual points behind backpack_cut_x (trunk frame, default -0.047 m) get the extra label 'backpack'."""
import json
import math
import sys

import mujoco
import numpy as np
import trimesh

xml, S, man = sys.argv[1:4]
CUT = float(sys.argv[4]) if len(sys.argv) > 4 else -0.047
IDS = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
       "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
HEAD_SHIFT = {"head_roll": -3.5, "head_yaw": -5.0}
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
names = [m.body(i).name for i in range(m.nbody)]


def quat_from_gb(gb):
    gb = np.asarray(gb, float) / np.linalg.norm(gb)
    p = math.asin(gb[0]); r = math.atan2(-gb[1], -gb[2])
    qy = np.array([math.cos(p / 2), 0, math.sin(p / 2), 0]); qx = np.array([math.cos(r / 2), math.sin(r / 2), 0, 0])
    q = np.zeros(4); mujoco.mju_mulQuat(q, qy, qx)
    return q


def sole_geoms():
    return [g for g in range(m.ngeom) if m.geom_group[g] == 3 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
            and m.body(m.geom_bodyid[g]).name in ("ankle_left", "ankle_right")]


def geom_world_verts(g):
    mid = m.geom_dataid[g]
    va, na = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    return (d.geom_xmat[g].reshape(3, 3) @ m.mesh_vert[va:va + na].T).T + d.geom_xpos[g]


def place(qd, gb):
    d.qpos[:] = 0
    d.qpos[3:7] = quat_from_gb(gb)
    for n, v in qd.items():
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
    d.qpos[2] = 0.2
    mujoco.mj_kinematics(m, d)
    zmin = min(geom_world_verts(g)[:, 2].min() for g in sole_geoms())
    d.qpos[2] -= zmin
    mujoco.mj_forward(m, d)


POSES = json.load(open(f"{S}/poses.json"))
M = json.load(open(man))
sites, info = {}, {}
for pose, P in POSES.items():
    qd = dict(zip(IDS, P["q"]))
    for n, dg in HEAD_SHIFT.items():
        qd[n] += math.radians(dg)
    place(qd, P["gb"])
    tb = m.body("trunk_base").id
    Rt, pt = d.xmat[tb].reshape(3, 3).copy(), d.xpos[tb].copy()
    pts, lab, gc, sub = [], [], [], []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 2:
            continue
        mid = m.geom_dataid[g]
        fa, nf = m.mesh_faceadr[mid], m.mesh_facenum[mid]
        W = geom_world_verts(g)
        tm = trimesh.Trimesh(W, m.mesh_face[fa:fa + nf].copy(), process=False)
        n = max(200, int(tm.area * 1e6 / 2.0))
        p, _ = trimesh.sample.sample_surface(tm, n, seed=0)
        pts.append(p)
        b = m.geom_bodyid[g]
        lab += [b] * len(p)
        gc += [m.geom(g).name.split("__")[-1]] * len(p)
        loc = (p - pt) @ Rt  # trunk frame
        sub += ["backpack" if (names[b] == "trunk_base" and x < CUT) else "" for x in loc[:, 0]]
    pts, lab, gc, sub = np.vstack(pts), np.array(lab), np.array(gc), np.array(sub)
    np.savez(f"{S}/model_{pose}.npz", pts=pts, lab=lab, names=np.array(names), gcolor=gc, sub=sub)
    # trunk-frame x histogram of trunk visual points per colour (to check the backpack cut)
    loc = (pts[lab == tb] - pt) @ Rt
    print("trunk visual x range mm", np.round(1000 * loc[:, 0].min(), 1), np.round(1000 * loc[:, 0].max(), 1))
    for c in np.unique(gc[lab == tb]):
        x = loc[gc[lab == tb] == c, 0] * 1000
        print(f"  {c:10s} n {len(x):6d} x p1/p50/p99 {np.percentile(x, [1, 50, 99]).round(1)}  behind cut {(x < CUT * 1000).mean():.2f}")
    cam, mouth = d.site_xpos[m.site("head_camera").id].tolist(), d.site_xpos[m.site("mouth_tip").id].tolist()
    sites[pose] = {"cam_kin_nobow": cam, "cam_kin": cam, "mouth_kin": mouth}
    # manifest centres in world: backpack parts (id contains bv2), head bodies
    bp = [p for p in M["parts"] if p["body"] == "trunk_base" and "bv2" in p["id"]]
    mb = sum(p["mass_kg"] for p in bp)
    cb_t = sum(p["mass_kg"] * np.array(p["position_m"]) for p in bp) / mb
    head_bodies = ["neck_pitch", "yaw_roll_motion", "jaw_soft"]
    mh = sum(m.body_mass[m.body(b).id] for b in head_bodies)
    ch = sum(m.body_mass[m.body(b).id] * d.xipos[m.body(b).id] for b in head_bodies) / mh
    mj = m.body_mass[m.body("jaw_soft").id]
    ankles = [d.xanchor[m.joint(j).id].copy() for j in ("left_ankle", "right_ankle")]
    info[pose] = dict(trunk_R=Rt.tolist(), trunk_p=pt.tolist(), backpack_mass_kg=mb, backpack_parts=[p["id"] for p in bp],
                      backpack_com_trunk=cb_t.tolist(), backpack_com_world=(Rt @ cb_t + pt).tolist(),
                      head_bodies=head_bodies, head_mass_kg=float(mh), head_com_world=ch.tolist(), jaw_soft_mass_kg=float(mj),
                      jaw_soft_com_world=d.xipos[m.body("jaw_soft").id].tolist(),
                      total_mass_kg=float(m.body_mass.sum()), com_world=(d.subtree_com[tb]).tolist(),
                      ankle_axis_mid_world=np.mean(ankles, 0).tolist(), ankle_left_world=ankles[0].tolist(),
                      ankle_right_world=ankles[1].tolist(), cut_x_m=CUT,
                      trunk_pitch_deg=float(math.degrees(math.atan2(-Rt[2, 0], Rt[0, 0]))))
    print(pose, json.dumps({k: (np.round(v, 4).tolist() if isinstance(v, list) and k not in ("backpack_parts", "head_bodies") else v)
                            for k, v in info[pose].items() if k not in ("trunk_R", "backpack_parts")}))
    xo = loc[gc[lab == tb] == "orange", 0] * 1000
    h, e = np.histogram(xo, bins=np.arange(-86, 36, 2))
    print("orange trunk x histogram (2 mm bins from -86):", h.tolist())
    print("backpack parts", len(bp), "mass g", round(mb * 1000, 1))
json.dump(sites, open(f"{S}/model_sites.json", "w"), indent=1)
json.dump(info, open(f"{S}/model_info.json", "w"), indent=1)
