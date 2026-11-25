"""Static joint load of a stand pose (forward kinematics only): per leg, hip-pitch / knee / ankle gravity torque in mN m
with both soles flat (gravity along the sole normal), symmetric double support: each leg carries half of the moment of
the bodies above the mirrored joint pair. + = the load bends the joint the way that tips the trunk forward (computed by
finite difference on cx). Also cx (mm ahead of the heel). A pose with small torques sags little on the soft P servos.
Grid over ankle a, hip h, knee k (stand_pose.py conventions: right = NEUTRAL - a / + h / + k, left mirrored).
Run on the Mac mini: python torque.py MANIFEST [MANIFEST2] > out.txt"""
import sys, math, itertools, json
import numpy as np
import mujoco
import standsim as S

PAIRS = {"hip": ("right_hip_pitch", "left_hip_pitch"), "knee": ("right_knee", "left_knee"),
         "ankle": ("right_ankle", "left_ankle")}


def pose(a, h=0.0, k=0.0):
    p = dict(S.OLD)
    p["right_ankle"] = -0.4530 - a; p["left_ankle"] = 0.4530 + a
    p["right_hip_pitch"] = 0.4579 + h; p["left_hip_pitch"] = -0.4579 - h
    p["right_knee"] = 0.0049 + k; p["left_knee"] = -0.0049 - k
    return p


def distal(m, b0):
    out = set()
    for b in range(m.nbody):
        x = b
        while x > 0:
            if x == b0:
                out.add(b); break
            x = m.body_parentid[x]
    return out


def torques(qd):
    m, kd = S.G["m"], S.G["kd"]
    S.kpose(dict(S.OLD, **qd))
    b, Rsb, ob = S.G["frames"][0]
    gdir = -(kd.xmat[b].reshape(3, 3) @ (Rsb.T @ np.array([0, 0, 1.0])))
    res = {}
    for key, (jr, jl) in PAIRS.items():
        dr = distal(m, int(m.jnt_bodyid[m.joint(jr).id])); dl = distal(m, int(m.jnt_bodyid[m.joint(jl).id]))
        up = [i for i in range(1, m.nbody) if i not in dr and i not in dl]
        jid = m.joint(jr).id; ax = kd.xaxis[jid]; pj = kd.xanchor[jid]
        tau = 0.0
        for i in up:
            tau += float(ax @ np.cross(kd.xipos[i] - pj, m.body_mass[i] * 9.81 * gdir))
        res[key] = 0.5 * tau * 1e3  # mN m on the right joint, half the pair's load
    return res


def signed(qd):
    """sign so + = the load moves the COM forward (cx up) when the right joint gives way along the load"""
    t = torques(qd); out = {}
    for key, (jr, jl) in PAIRS.items():
        e = 1e-3 * math.copysign(1.0, t[key])
        q2 = dict(qd); q2[jr] = qd[jr] + e; q2[jl] = qd[jl] - e
        out[key] = round(abs(t[key]) * math.copysign(1.0, S.cx_of(q2) - S.cx_of(qd)), 1)
    return out


if __name__ == "__main__":
    for man in sys.argv[1:]:
        S.G.clear(); S.setup_world(man, 7.2)
        print("##", man.split("/")[-1], "mass g", round(S.G["mass"] * 1e3, 1), flush=True)
        o = pose(-0.045)
        print("  OLD STAND: cx %.2f  load %s" % (S.cx_of(o), signed(o)), flush=True)
        rows = []
        for a, h, k in itertools.product(np.arange(-0.20, 0.051, 0.025), np.arange(-0.15, 0.301, 0.05), np.arange(-0.15, 0.151, 0.05)):
            qd = pose(a, h, k); cx = S.cx_of(qd); t = signed(qd)
            rows.append(dict(a=round(a, 3), h=round(h, 2), k=round(k, 2), cx=round(cx, 2), **t))
        json.dump(rows, open("torque_" + man.split("/")[-1], "w"))
        for tgt in (10.0, 14.0, 18.0):
            near = [r for r in rows if abs(r["cx"] - tgt) < 1.5]
            near.sort(key=lambda r: abs(r["hip"]) + abs(r["knee"]) + 0.5 * abs(r["ankle"]))
            print(f"  cx near {tgt}: lowest hip+knee(+ankle/2) load:", flush=True)
            for r in near[:6]:
                print("    ", r, flush=True)
