"""Which head part is lowest in a logged pose, per head body, and how it moves with head_pitch (model only)."""
import json, sys
from pathlib import Path
import mujoco, numpy as np
SIM = Path("/Users/xiangzheng/code/robotics/microduck-sim")
sys.path.insert(0, str(SIM / "microduck_rl/cmu/model")); sys.path.insert(0, str(SIM / "extensions/battery-walk-20261122/k1-launch-20261124"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import apply_masses as am
from bend_statics import geom_points
import importlib.util
Q = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee", "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
path, T = sys.argv[1], float(sys.argv[2])
t0 = None
for line in open(path):
    try: r = json.loads(line)
    except ValueError: continue
    if t0 is None: t0 = r["t"]
    if r["t"] - t0 >= T: break
variant = json.loads((SIM / "microduck_rl/cmu/model/current.json").read_text())["variant"]
spec, _ = am.build_scene(variant); m = am._compile(spec); d = mujoco.MjData(m)
jn = [m.joint(i).name.split("/")[-1] for i in range(m.njnt)]; qa = m.jnt_qposadr
root = next(i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE)
jid = {n: jn.index(n) for n in Q}
def below(b, top):
    while b > 0:
        if b == top: return True
        b = m.body_parentid[b]
    return False
head_top = m.jnt_bodyid[jid["neck_pitch"]]
head_g = [g for g in range(m.ngeom) if below(m.geom_bodyid[g], head_top)]
feet_g = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]
gb = np.array(r["gb"], float); gb /= np.linalg.norm(gb)
axis = np.cross(gb, [0, 0, -1.0]); s = np.linalg.norm(axis); quat = np.zeros(4)
mujoco.mju_axisAngle2Quat(quat, axis / s, np.arctan2(s, float(np.dot(gb, [0, 0, -1.0]))))
def place(dhead=0.0, dneck=0.0):
    d.qpos[:] = m.qpos0; d.qpos[qa[root]:qa[root]+3] = (0, 0, 0.3); d.qpos[qa[root]+3:qa[root]+7] = quat
    for n, v in zip(Q, r["q"]): d.qpos[qa[jid[n]]] = v
    d.qpos[qa[jid["head_pitch"]]] += dhead; d.qpos[qa[jid["neck_pitch"]]] += dneck
    mujoco.mj_kinematics(m, d)
    return min(geom_points(m, d, g)[:, 2].min() for g in feet_g)
floor = place()
print(f"t={T} pitch {np.degrees(np.arctan2(gb[0], -gb[2])):+.1f} neck {r['q'][11]:+.2f} head_pitch {r['q'][10]:+.2f}; head joint limits:",
      {n: [round(float(x), 2) for x in m.jnt_range[jid[n]]] for n in ("neck_pitch", "head_pitch")})
per = {}
for g in head_g:
    b = m.body(m.geom_bodyid[g]).name.split("/")[-1]; z = geom_points(m, d, g)[:, 2].min() - floor
    grp = "col" if m.geom_contype[g] or m.geom_conaffinity[g] else "vis"
    per.setdefault(b, []).append((z, grp, m.geom(g).name or f"geom{g}"))
for b, v in sorted(per.items(), key=lambda kv: min(kv[1])[0]):
    z, grp, name = min(v); print(f"  body {b:<22} lowest {z*1000:+6.0f} mm ({grp} {name}); {len(v)} geoms, collision geoms: {sum(1 for x in v if x[1]=='col')}")
for dh in (-0.6, -0.3, 0.3, 0.6):
    fl = place(dhead=dh); lows = sorted((geom_points(m, d, g)[:, 2].min() - fl, m.body(m.geom_bodyid[g]).name.split('/')[-1]) for g in head_g)
    print(f"  head_pitch {dh:+.1f} rad from the log: lowest head point {lows[0][0]*1000:+.0f} mm on {lows[0][1]}")
