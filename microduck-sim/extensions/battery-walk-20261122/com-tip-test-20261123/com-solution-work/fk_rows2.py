"""Model kinematics for logged tip-sweep rows (read-only use of the mirror's model). For every row: all 14 logged joint
angles into the 918 g model, soles flat in the frame of each foot (predict_tip.py's sole frame built per foot),
whole-body COM in that sole frame (x from the heel of both soles, z above the sole), trunk pitch in that frame, and the
trunk axes in the sole frame (to apply a COM offset fixed to the trunk).
fk_rows2: same, plus the COM (sole frame) and mass of the subtrees moved by neck_pitch and by head_pitch."""
import hashlib, json, math, sys
from pathlib import Path
import numpy as np
import mujoco
SIM = Path.home() / "code/flight-train-mirror/robotics/microduck-sim"
MODEL_DIR = SIM / "microduck_rl/cmu/model"
sys.path.insert(0, str(MODEL_DIR)); sys.path.insert(0, str(SIM / "guide/firmware/pi"))
import apply_masses as am
from stand_pose import STAND_POSE
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
cur = json.loads((MODEL_DIR / "current.json").read_text())
sha = hashlib.sha256((MODEL_DIR.parents[1] / cur["mass_manifest"]).read_bytes()).hexdigest()
assert sha == cur["mass_manifest_sha256"]
spec, _ = am.build_scene(cur["variant"]); m = spec.compile(); d = mujoco.MjData(m)
M = float(m.body_mass.sum())
foot_geoms = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]
TB = m.body("trunk_base").id
NB = m.jnt_bodyid[m.joint("neck_pitch").id]; HB = m.jnt_bodyid[m.joint("head_pitch").id]

def pose(qd):
    mujoco.mj_resetData(m, d); d.qpos[3] = 1.0
    for n, v in qd.items():
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
    mujoco.mj_forward(m, d)

def mesh_world(g):
    mid = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    return d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T

pose(STAND_POSE)
allp = np.vstack([mesh_world(g) for g in foot_geoms])
zmin = allp[:, 2].min(); low = allp[allp[:, 2] < zmin + 0.003]
coef, *_ = np.linalg.lstsq(np.c_[low[:, 0], low[:, 1], np.ones(len(low))], low[:, 2], rcond=None)
nrm = np.array([-coef[0], -coef[1], 1.0]); nrm /= np.linalg.norm(nrm)
xf = np.array([1.0, 0, 0]) - nrm[0] * nrm; xf /= np.linalg.norm(xf)
R_sole_w = np.vstack([xf, np.cross(nrm, xf), nrm]); o_w = low.mean(0)
frames = {}
for g in foot_geoms:
    b = m.geom_bodyid[g]
    Rb0 = d.xmat[b].reshape(3, 3).copy(); pb0 = d.xpos[b].copy()
    frames[m.geom(g).name] = (b, R_sole_w @ Rb0, Rb0.T @ (o_w - pb0))
def to_sole(p, fr):
    b, Rsb, ob = fr; Rb = d.xmat[b].reshape(3, 3); pb = d.xpos[b]
    return Rsb @ (Rb.T @ (np.asarray(p) - pb) - ob)
def rot_sole(v, fr):
    b, Rsb, ob = fr; Rb = d.xmat[b].reshape(3, 3)
    return Rsb @ (Rb.T @ np.asarray(v))
fr0 = frames[m.geom(foot_geoms[0]).name]
sole = np.vstack([to_sole(p, fr0) for p in allp]); heel = sole[:, 0].min()
edges = {}
for h in (0.2, 1.0, 3.0):
    sel = sole[sole[:, 2] < sole[:, 2].min() + h / 1e3]; edges[h] = (float(sel[:, 0].min() - heel), float(sel[:, 0].max() - heel))

def state(qd):
    pose(qd); out = {}
    for name, fr in frames.items():
        c = to_sole(d.subtree_com[1], fr); c[0] -= heel
        Rt = d.xmat[TB].reshape(3, 3)
        ex = rot_sole(Rt[:, 0], fr); ez = rot_sole(Rt[:, 2], fr)
        pitch = math.degrees(math.atan2(-ex[2], ex[0]))
        # other foot's lowest sole point height in this frame (non-flatness check)
        cn = to_sole(d.subtree_com[NB], fr); cn[0] -= heel
        ch = to_sole(d.subtree_com[HB], fr); ch[0] -= heel
        out[name] = {"cx": c[0] * 1e3, "cz": c[2] * 1e3, "pitch": pitch, "ex": [ex[0], ex[2]], "ez": [ez[0], ez[2]],
                     "neck_cx": cn[0] * 1e3, "neck_cz": cn[2] * 1e3, "head_cx": ch[0] * 1e3, "head_cz": ch[2] * 1e3}
    return out

res = {"variant": cur["variant"], "mass_g": M * 1e3, "neck_mass_g": float(m.body_subtreemass[NB]) * 1e3, "head_mass_g": float(m.body_subtreemass[HB]) * 1e3, "edges_mm": {str(h): [v[0] * 1e3, v[1] * 1e3] for h, v in edges.items()},
       "foot_frames": list(frames), "stand": state(STAND_POSE), "rows": {}}
win = json.load(open(sys.argv[1]))
for k, rows in win.items():
    out = []
    for r in rows:
        qd = dict(STAND_POSE); qd.update({n: r["q"][i] for i, n in enumerate(NAMES)})
        out.append({"t": r["t"], "imu": math.degrees(math.atan2(r["gb"][0], -r["gb"][2])), "s": state(qd)})
    res["rows"][k] = out
# sensitivity: whole-COM x per mm of trunk-fixed offset is ex/ez; also leg-only check: stand with each joint +1 deg
json.dump(res, open(sys.argv[2], "w"))
print("stand", res["stand"], "edges", res["edges_mm"], "neck g", res["neck_mass_g"], "head g", res["head_mass_g"])
