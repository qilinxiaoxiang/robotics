"""Kinematics-only prediction of the slow tip test (2026-11-23) on the current 918 g model.

Start: the brain's open-loop stand pose (pi/stand_pose.py STAND_POSE, sha bba72863, same file as on the A7Z), soles flat.
A sweep adds an offset to one joint pair (mirrored: left +s*d, right -s*d) or to neck_pitch; d > 0 always leans the
moving part forward (s found numerically). With the soles held flat, everything on the moving side rotates rigidly about
the swept axis. The robot tips back / forward when the whole-robot COM passes the rear / front edge of sole contact,
edge = extreme x of sole points within h (0.2, 1, 3 mm) of the lowest sole point at the stand pose.
Also: lean of the trunk (pitch change in the sole frame), holding torque per servo at the tip (quasi-static gravity
moment of the moving side about the axis), moving mass and moment, sensitivities. Writes predict_tip.json.
Run: <venv>/bin/python predict_tip.py  (Mac mini: ~/.venvs/flight-sim/bin/python)
"""
import hashlib
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path(__file__).resolve().parents[3]
MODEL_DIR = SIM / "microduck_rl/cmu/model"
sys.path.insert(0, str(MODEL_DIR))
sys.path.insert(0, str(SIM / "guide/firmware/pi"))
import apply_masses as am  # noqa: E402
from stand_pose import STAND_POSE  # noqa: E402

G = 9.81
LIMIT_NM = 0.538  # CURRENT-STATE leg_torque_limit.sim_limit_nm (XL330 under BAM at 7.6 V, 1.47 A)
EDGES_MM = (0.2, 1.0, 3.0)
SWEEPS = {
    "ankle": ("left_ankle", "right_ankle"),
    "knee": ("left_knee", "right_knee"),
    "hip_pitch": ("left_hip_pitch", "right_hip_pitch"),
    "neck_pitch": ("neck_pitch",),
    "head_pitch": ("head_pitch",),
}
RANGE = {"left_ankle": (-1.5708, 1.5708), "right_ankle": (-1.5708, 1.5708), "left_knee": (-1.5708, 1.5708),
         "right_knee": (-1.5708, 1.5708), "left_hip_pitch": (-1.5708, 1.5708), "right_hip_pitch": (-1.5708, 1.5708),
         "neck_pitch": (-1.5708, 1.0472), "head_pitch": (-1.5708, 1.5708)}  # walk_brain.JOINT_RANGE (A7Z copy l.184)

cur = json.loads((MODEL_DIR / "current.json").read_text())
sha = hashlib.sha256((MODEL_DIR.parents[1] / cur["mass_manifest"]).read_bytes()).hexdigest()
assert sha == cur["mass_manifest_sha256"], "manifest hash mismatch"
spec, _ = am.build_scene(cur["variant"])
m = spec.compile()
d = mujoco.MjData(m)
M = float(m.body_mass.sum())
foot_geoms = [g for g in range(m.ngeom) if (m.geom(g).name or "").endswith("foot_collision")]
FOOT_BODY = m.geom_bodyid[foot_geoms[0]]


def pose(offsets):
    mujoco.mj_resetData(m, d)
    d.qpos[3] = 1.0
    for n, v in STAND_POSE.items():
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = v + offsets.get(n, 0.0)
    mujoco.mj_forward(m, d)


def mesh_world(g):
    mid = m.geom_dataid[g]
    v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    return d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T


# Sole frame at the stand pose, then fixed to FOOT_BODY: rows of R = (forward, left, up) in world at stand.
pose({})
allp = np.vstack([mesh_world(g) for g in foot_geoms])
zmin = allp[:, 2].min()
low = allp[allp[:, 2] < zmin + 0.003]
coef, *_ = np.linalg.lstsq(np.c_[low[:, 0], low[:, 1], np.ones(len(low))], low[:, 2], rcond=None)
nrm = np.array([-coef[0], -coef[1], 1.0]); nrm /= np.linalg.norm(nrm)
xf = np.array([1.0, 0, 0]) - nrm[0] * nrm; xf /= np.linalg.norm(xf)
R_sole_w = np.vstack([xf, np.cross(nrm, xf), nrm])
o_w = low.mean(0)
Rb0 = d.xmat[FOOT_BODY].reshape(3, 3).copy(); pb0 = d.xpos[FOOT_BODY].copy()
R_sole_b = R_sole_w @ Rb0  # sole frame expressed against the foot body frame
o_b = Rb0.T @ (o_w - pb0)


def to_sole(p):
    """World point -> sole frame (x fwd, z up, origin on the sole), via the foot body (sole assumed flat on floor)."""
    Rb = d.xmat[FOOT_BODY].reshape(3, 3); pb = d.xpos[FOOT_BODY]
    return R_sole_b @ (Rb.T @ (np.asarray(p) - pb) - o_b)


sole = np.vstack([to_sole(p) for p in allp])
heel = sole[:, 0].min()
sole[:, 0] -= heel  # x from the rearmost sole point
edges = {}
for h in EDGES_MM:
    sel = sole[sole[:, 2] < sole[:, 2].min() + h / 1e3]
    edges[h] = (float(sel[:, 0].min()), float(sel[:, 0].max()))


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


def trunk_pitch():
    Rt = d.xmat[m.body("trunk_base").id].reshape(3, 3)
    Rs = R_sole_b @ d.xmat[FOOT_BODY].reshape(3, 3).T  # world -> sole
    xt = Rs @ Rt[:, 0]
    return math.degrees(math.atan2(-xt[2], xt[0]))  # forward (nose down) positive


def state(joints, sgn, deg):
    off = {}
    for k, n in enumerate(joints):
        off[n] = (sgn if k == 0 else -sgn) * math.radians(deg) if len(joints) == 2 else sgn * math.radians(deg)
    pose(off)
    com = to_sole(d.subtree_com[1]); com[0] -= heel
    # moving side = bodies not in the child subtree of the swept joint (root is the trunk): the rest of the robot
    fixed = set()
    for n in joints:
        fixed |= subtree(m.jnt_bodyid[m.joint(n).id])
    if joints[0] in ("neck_pitch", "head_pitch"):  # here the child side moves (head), the rest stays
        mov = fixed
    else:
        mov = set(range(1, m.nbody)) - fixed
    mm = sum(m.body_mass[b] for b in mov)
    mc = sum(m.body_mass[b] * d.xipos[b] for b in mov) / mm
    mc = to_sole(mc); mc[0] -= heel
    ax = to_sole(d.xanchor[m.joint(joints[0]).id]); ax[0] -= heel
    torque = mm * G * (mc[0] - ax[0]) / len(joints)
    return {"com": com, "pitch": trunk_pitch(), "m_mov": mm, "c_mov": mc, "axis": ax, "torque": torque, "off": off}


def sign_for(joints):
    p0 = state(joints, 1, 0)["pitch"]
    return 1 if state(joints, 1, 2.0)["pitch"] > p0 else -1


out = {"variant": cur["variant"], "mass_g": round(M * 1000, 1), "edges_mm": {str(h): edges[h] for h in EDGES_MM}}
s0 = state(("left_ankle", "right_ankle"), 1, 0)
out["stand"] = {"com_x_from_heel_mm": round(s0["com"][0] * 1e3, 2), "com_z_mm": round(s0["com"][2] * 1e3, 2),
                "trunk_pitch_deg": round(s0["pitch"], 2)}
print("model", cur["variant"], "mass g", out["mass_g"])
print("stand: COM x %.1f mm from heel, z %.1f mm, trunk pitch %+.2f deg" % (s0["com"][0] * 1e3, s0["com"][2] * 1e3, s0["pitch"]))
for h in EDGES_MM:
    print("edge %.1f mm: rear %.1f front %.1f" % (h, edges[h][0] * 1e3, edges[h][1] * 1e3))

for name, joints in SWEEPS.items():
    sg = sign_for(joints)
    base = state(joints, sg, 0)
    lo, hi = RANGE[joints[0]]
    stand_v = STAND_POSE[joints[0]]
    # degrees available inside the range on joints[0] in each direction
    room = {+1: math.degrees((hi - stand_v) if sg > 0 else (stand_v - lo)),
            -1: math.degrees((stand_v - lo) if sg > 0 else (hi - stand_v))}
    rec = {"sign_left_or_single": sg, "joints": joints, "m_moving_g": round(base["m_mov"] * 1e3, 1),
           "axis_x_mm": round(base["axis"][0] * 1e3, 1), "axis_z_mm": round(base["axis"][2] * 1e3, 1),
           "moving_com_x_mm": round(base["c_mov"][0] * 1e3, 1), "moving_com_z_mm": round(base["c_mov"][2] * 1e3, 1),
           "range_room_deg": {"fwd": round(room[+1], 1), "back": round(room[-1], 1)}, "tips": {}}
    grid = np.arange(0, 60.001, 0.05)
    for direction, sdir in (("back", -1), ("fwd", +1)):
        xs, rows = [], []
        for g_ in grid:
            if g_ > room[sdir]:
                break
            s = state(joints, sg, sdir * g_)
            rows.append((g_, s)); xs.append(s["com"][0])
        for h in EDGES_MM:
            e = edges[h][0] if direction == "back" else edges[h][1]
            hit = None
            for (g_, s) in rows:
                if (direction == "back" and s["com"][0] <= e) or (direction == "fwd" and s["com"][0] >= e):
                    hit = (g_, s)
                    break
            key = f"{direction}_{h}mm"
            if hit is None:
                rec["tips"][key] = {"tip": False, "max_offset_deg": round(rows[-1][0], 2),
                                    "com_x_at_max_mm": round(rows[-1][1]["com"][0] * 1e3, 1)}
                continue
            g_, s = hit
            # sensitivities by finite difference on the tip condition: dX/doffset (mm/deg) at the tip
            s2 = state(joints, sg, sdir * (g_ + 0.5))
            dxdo = (s2["com"][0] - s["com"][0]) * 1e3 / 0.5  # mm per deg of offset (signed with direction)
            dpdo = (s2["pitch"] - s["pitch"]) / 0.5
            # height error: moving COM 10 mm higher along the moving frame's up -> shift of whole COM x at this lean
            lean = math.radians(s["pitch"] - base["pitch"])
            dx_h = s["m_mov"] / M * 10.0 * math.sin(lean)  # mm of whole-COM x per +10 mm moving-COM height
            rec["tips"][key] = {
                "tip": True, "offset_deg": round(sdir * g_, 2), "lean_change_deg": round(s["pitch"] - base["pitch"], 2),
                "trunk_pitch_deg": round(s["pitch"], 2), "torque_per_servo_nm": round(abs(s["torque"]), 3),
                "torque_pct_limit": round(100 * abs(s["torque"]) / LIMIT_NM, 1),
                "deg_per_mm_com_x": round(1 / abs(dxdo), 3) if dxdo else None,
                "deg_per_10mm_height": round(abs(dx_h / dxdo), 3) if dxdo else None,
                "lean_per_offset": round(dpdo, 3)}
    out[name] = rec
    print(f"\n{name} {joints} sign {sg:+d}: moving {rec['m_moving_g']} g, axis x {rec['axis_x_mm']} z {rec['axis_z_mm']} mm,"
          f" moving COM x {rec['moving_com_x_mm']} z {rec['moving_com_z_mm']}, room fwd {rec['range_room_deg']['fwd']} back {rec['range_room_deg']['back']} deg,"
          f" stand torque/servo {abs(base['torque']):.3f} Nm")
    for k, v in rec["tips"].items():
        print("  ", k, v)

Path(__file__).with_name("predict_tip.json").write_text(json.dumps(out, indent=1, default=float))
