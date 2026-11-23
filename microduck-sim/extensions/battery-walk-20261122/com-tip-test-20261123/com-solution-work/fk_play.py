"""Model kinematics for the play analysis (read-only use of the mirror's model; same posing and sole frames as fk_rows2.py).
For every logged row (windows3.json): all 14 logged joint angles into the 918 g model, soles flat in each foot's frame
(predict_tip.py's sole frame built per foot, x from the heel, z up). Per foot frame, using that side's leg:
  c      whole-body COM (x, z) mm
  enc    trunk pitch with flat feet (deg, + = nose down / forward)
  foot   COM (x, z) and mass of the subtree below the ankle joint (the foot)
  j      for ankle, knee, hip_pitch: joint anchor (x, z) mm, and COM (x, z) + mass of everything on the trunk side
         of that joint (whole body minus the subtree below it, both legs' other parts included)
Usage: fk_play.py windows3.json out.json"""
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
JID = {n: m.joint(n).id for n in NAMES}
def side(fname): return "left" if fname.startswith("left") else "right"

def xz(p):
    return [round(float(p[0] - heel) * 1e3, 4), round(float(p[2]) * 1e3, 4)]

def state(qd):
    pose(qd); out = {}
    cw = d.subtree_com[1].copy()
    for name, fr in frames.items():
        sd = side(name)
        Rt = d.xmat[TB].reshape(3, 3); ex = rot_sole(Rt[:, 0], fr)
        o = {"c": xz(to_sole(cw, fr)), "enc": round(math.degrees(math.atan2(-ex[2], ex[0])), 4)}
        for jn in ("ankle", "knee", "hip_pitch"):
            j = JID[f"{sd}_{jn}"]; b = m.jnt_bodyid[j]
            ms = float(m.body_subtreemass[b]); cs = d.subtree_com[b]
            above = (M * cw - ms * cs) / (M - ms)
            o[jn] = {"a": xz(to_sole(d.xanchor[j], fr)), "up": xz(to_sole(above, fr)), "m_up": round((M - ms) * 1e3, 2)}
            if jn == "ankle":
                o["foot"] = {"c": xz(to_sole(cs, fr)), "m": round(ms * 1e3, 2)}
        out[sd] = o
    return out

win = json.load(open(sys.argv[1]))
res = {"variant": cur["variant"], "mass_g": M * 1e3, "heel_m": float(heel), "stand": state(STAND_POSE), "rows": {}}
for k, rows in win.items():
    res["rows"][k] = []
    for r in rows:
        qd = dict(STAND_POSE); qd.update({n: r["q"][i] for i, n in enumerate(NAMES)})
        res["rows"][k].append({"t": r["t"], "imu": math.degrees(math.atan2(r["gb"][0], -r["gb"][2])), "s": state(qd)})
json.dump(res, open(sys.argv[2], "w"))
print("mass", res["mass_g"], "stand", json.dumps(res["stand"]))
