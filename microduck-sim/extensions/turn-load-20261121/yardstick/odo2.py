"""odo.py plus per-row foot yaw relative to trunk and hip-yaw servo signals. Usage: odo2.py LOG MANIFEST OUT"""
import json, math, os, sys
import numpy as np

ARGS = sys.argv[1:]
sys.argv = sys.argv[:1] + ["--model", "asbuilt", "--manifest", "current"]
MAC = os.path.expanduser("~/code/robotics/microduck-sim/guide/firmware/mac")
os.chdir(MAC)
sys.path.insert(0, MAC)
sys.path.insert(0, os.path.join(MAC, "..", "pi"))
_W = os.path.join(MAC, "..", "..", "..", "hardware-design-20260912", "whole-robot-20260912")
sys.path.insert(0, os.path.join(_W, "dynamics", "realgap-20261014"))
sys.path.insert(0, os.path.join(_W, "delay-repair-20260912"))
import evaluate_delay as ev  # noqa: E402
from static_gap import cfg, sole_points  # noqa: E402
from walk_brain import NAMES  # noqa: E402
import mujoco  # noqa: E402

LOG, MANIFEST, OUT = ARGS[0], ARGS[1], ARGS[2]
HYST = 0.003
c0 = cfg(0.09, model="asbuilt", kp=200, voltage=7.4)
c0["mass_manifest"] = os.path.abspath(MANIFEST)
m, d, c, names, bam = ev.load(c0)
ji = np.array([m.actuator(n).trnid[0] for n in NAMES])
qa = m.jnt_qposadr[ji]
fg = [m.geom(g).id for g in ("left_foot_collision", "right_foot_collision")]
LONG = []  # each foot mesh's long axis (largest-variance direction) in geom-local coordinates
for g in fg:
    mid = m.geom_dataid[g]
    v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    LONG.append(np.linalg.svd(v - v.mean(0))[2][0])


def rot_from(gb, yaw):
    g = np.array(gb, float); g /= np.linalg.norm(g)
    t = np.array([0, 0, -1.0])
    ax = np.cross(g, t); s = np.linalg.norm(ax); ct = g @ t
    if s < 1e-9:
        Rt = np.eye(3)
    else:
        ax /= s; K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
        Rt = np.eye(3) + s * K + (1 - ct) * K @ K
    cz, sz = math.cos(yaw), math.sin(yaw)
    return np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ Rt


def heading(R):
    return math.atan2(R[1, 0], R[0, 0])


out = []
yaw, prev_t, stance, prev_p = 0.0, None, None, None
pos = np.zeros(2)
for line in open(LOG):
    try:
        r = json.loads(line)
    except Exception:
        continue
    if not ("q" in r and "gb" in r and "gyro_body" in r and r.get("t")):
        continue
    t = r["t"]
    if prev_t is not None and 0 < t - prev_t < 0.1:
        gb = np.array(r["gb"], float)
        yaw += -float(np.dot(r["gyro_body"], gb / np.linalg.norm(gb))) * (t - prev_t)
    R = rot_from(r["gb"], yaw)
    quat = np.zeros(4); mujoco.mju_mat2Quat(quat, R.ravel())
    d.qpos[:3] = 0; d.qpos[3:7] = quat
    d.qpos[qa] = r["q"]
    mujoco.mj_kinematics(m, d)
    pts = sole_points(m, d)
    zl, zr = pts[0][:, 2].min(), pts[1][:, 2].min()
    feet = [d.geom_xpos[g].copy() for g in fg]
    fyaw = []
    for g, ax in zip(fg, LONG):
        w = d.geom_xmat[g].reshape(3, 3) @ ax
        fyaw.append(math.atan2(w[1], w[0]) - yaw)
    fyaw = [math.atan2(math.sin(2 * a), math.cos(2 * a)) / 2 for a in fyaw]  # axis sign is arbitrary: mod 180
    fyaw = [math.atan2(math.sin(a), math.cos(a)) for a in fyaw]
    # foot position in the yaw-only trunk frame
    cz, sz = math.cos(yaw), math.sin(yaw)
    frel = [[cz * f[0] + sz * f[1], -sz * f[0] + cz * f[1]] for f in feet]
    gap = prev_t is None or not (0 < t - prev_t < 0.1)
    new = stance
    if stance is None or gap:
        new = 0 if zl < zr else 1
    elif stance == 0 and zr < zl - HYST:
        new = 1
    elif stance == 1 and zl < zr - HYST:
        new = 0
    if new == stance and not gap and prev_p is not None:
        pos = pos - (feet[stance][:2] - prev_p)
    stance = new
    prev_p = feet[stance][:2].copy()
    cm = r.get("cmd") or {}
    a = r.get("action")
    out.append(dict(t=t, x=float(pos[0]), y=float(pos[1]), yaw=yaw, st=stance, dz=float(zl - zr),
                    vx=cm.get("vx", 0), vth=cm.get("vtheta", 0), mode=r.get("mode"), turn=r.get("turn"),
                    fyaw=fyaw, frel=frel, q=r["q"], act=a, goal=r.get("goal_tick"), pos=r.get("pos_tick"),
                    cur=r.get("cur_ma")))
    prev_t = t
json.dump(out, open(OUT, "w"))
print("rows", len(out))
