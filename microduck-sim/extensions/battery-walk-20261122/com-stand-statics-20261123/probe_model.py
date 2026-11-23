"""Print the structure of scene_current.xml: joints with axes, bodies with parents and masses, sites, keyframes."""
import os
import mujoco
import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
m = mujoco.MjModel.from_xml_path(os.path.join(H, "scene_current.xml"))
d = mujoco.MjData(m)
print("nq", m.nq, "nv", m.nv, "nu", m.nu)
for j in range(m.njnt):
    print("jnt", j, m.joint(j).name, "type", m.jnt_type[j], "qadr", m.jnt_qposadr[j], "body", m.body(m.jnt_bodyid[j]).name, "axis", m.jnt_axis[j])
for b in range(m.nbody):
    print("body", b, m.body(b).name, "parent", m.body(m.body_parentid[b]).name, "mass %.4f" % m.body_mass[b])
for s in range(m.nsite):
    print("site", s, m.site(s).name, "body", m.body(m.site_bodyid[s]).name)
for k in range(m.nkey):
    print("key", k, m.key(k).name, np.round(m.key_qpos[k], 4).tolist())
for k in range(m.nkey):
    if m.key(k).name.lower() == "stand":
        d.qpos[:] = m.key_qpos[k]
mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
for b in range(m.nbody):
    print("pos", m.body(b).name, np.round(d.xpos[b], 4), "xmat row0", np.round(d.xmat[b].reshape(3, 3)[:, 0], 3))
for s in range(m.nsite):
    print("sitepos", m.site(s).name, np.round(d.site_xpos[s], 4), np.round(d.site_xmat[s].reshape(3, 3), 3).tolist())
for a in range(m.nu):
    print("act", a, m.actuator(a).name, "trn", m.joint(m.actuator_trnid[a, 0]).name)
