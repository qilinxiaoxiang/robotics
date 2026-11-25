"""MuJoCo replay of the brain's fixed stand ({"mode": "stand"}) from the robot's real start poses, old pose vs candidates.

Loader as brain_sim_check / sim_tip.py (evaluate_delay.load, BAM xl330 actuators, cfg(model='asbuilt') + a mass manifest;
a manifest with a foot-contact layer gets it), floor mu 1.0, timestep 2.5 ms, servo supply --volt (CURRENT-STATE power:
7.1-7.5 V on the night of the falls).
The brain is reproduced tick by tick (20 ms): at t 0 the goal is the start pose (q, or for an entry from a policy mode the
lead-scaled start), then a smoothstep ramp (walk_brain: s*s*(3-2s)) to the target over the ramp time of each joint group,
gain per joint. Open loop: no IMU in the loop, so the IMU delay does not enter.
Yardstick (same definition as com-tip-test-20261123 / s2-night stand_margin): cx = whole-robot COM in each foot's sole
frame (built at the old STAND), mm ahead of the heel, mean of the feet, computed from the sim's joint angles with the
feet flat. The real robot tips back below cx 6.25 and forward above 28.5 (tip sweeps 2026-11-23).
Run on the Mac mini: ~/.venvs/flight-sim/bin/python standsim.py CONFIG.json OUT.json
CONFIG: {"manifest": path, "volt": 7.2, "cases": [start keys], "designs": {name: design}, "pushes": [[t, dv m/s], ...]}
design: {"pose": {joint: rad} (missing joints = old STAND), "kp": {"leg": 400, "head": 400}, "ramp": {"leg": 2.0,
"head": 2.0}, "head_delay": 0.0, "preload": {joint: rad} added to the t-0 goal of an entry from torque off}
"""
import json, math, os, sys
from multiprocessing import Pool
import numpy as np
import mujoco

ROOT = os.path.expanduser("~/code/flight-train-mirror/robotics/microduck-sim")
CMU = os.path.join(ROOT, "microduck_rl", "cmu")
for p_ in ("whole/delay-repair-20260912", "whole/dynamics/realgap-20261014", "model", "pi", "mac"):
    sys.path.insert(0, os.path.join(CMU, p_))
import evaluate_delay as ev  # noqa
from static_gap import cfg, feet_flat_rot  # noqa
from stand_pose import STAND_POSE as OLD  # noqa  (the pose on the A7Z now)

HERE = os.path.dirname(os.path.abspath(__file__))
STARTS = {f"{s['log'][-22:-6]}@{s['hms']}": s for s in json.load(open(os.path.join(HERE, "starts.json")))}
STARTS["set@OLD"] = dict(q=dict(OLD), start=dict(OLD), frm="monitor")  # set down by hand in the old goal pose
LEGS = [n for n in OLD if n.startswith(("left_", "right_"))]
TB_NAME = "trunk_base"
G = {}


def load(manifest, volt, kp):
    c0 = cfg(0.09, model="asbuilt", kp=kp, voltage=volt)
    c0["mass_manifest"] = manifest; c0["friction"] = 1.0; c0["timestep"] = 0.0025
    return ev.load(c0)


def setup_world(manifest, volt):
    m, d, ctl, names, bam = load(manifest, volt, 400)
    fs = G.get("fric", 1.0)
    if fs != 1.0:  # brain_sim_check --bam-friction-scale: BAM stiction / load-friction budget
        for pname in ("friction_base", "friction_stribeck", "load_friction_base", "load_friction_stribeck", "load_friction_motor",
                      "load_friction_external", "load_friction_motor_stribeck", "load_friction_external_stribeck"):
            prm = getattr(bam, pname, None)
            if prm is not None:
                prm.value = prm.value * fs
    G.update(m=m, d=d, ctl=ctl, names=names, bam=bam, kd=mujoco.MjData(m))
    ji = np.array([m.actuator(n).trnid[0] for n in names]); G["qa"] = m.jnt_qposadr[ji]
    G["tb"] = m.body(TB_NAME).id
    G["fgeoms"] = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("footc_")] or \
        [m.geom(n).id for n in ("left_foot_collision", "right_foot_collision")]
    G["floor"] = m.geom("floor").id
    # yardstick frames at OLD STAND on a kinematic copy (feet geometry is the same in every manifest)
    kd = G["kd"]; kfoot = [m.geom(n).id for n in ("left_foot_collision", "right_foot_collision")]
    kpose(OLD)
    allp = np.vstack([kmesh(g) for g in kfoot]); zmin = allp[:, 2].min(); low = allp[allp[:, 2] < zmin + 0.003]
    coef, *_ = np.linalg.lstsq(np.c_[low[:, 0], low[:, 1], np.ones(len(low))], low[:, 2], rcond=None)
    nrm = np.array([-coef[0], -coef[1], 1.0]); nrm /= np.linalg.norm(nrm)
    xf = np.array([1.0, 0, 0]) - nrm[0] * nrm; xf /= np.linalg.norm(xf)
    Rsw = np.vstack([xf, np.cross(nrm, xf), nrm]); o_w = low.mean(0)
    fr = []
    for g in kfoot:
        b = m.geom_bodyid[g]; Rb0 = kd.xmat[b].reshape(3, 3).copy(); pb0 = kd.xpos[b].copy()
        fr.append((b, Rsw @ Rb0, Rb0.T @ (o_w - pb0)))
    G["frames"] = fr
    G["heel"] = np.vstack([to_sole(p, fr[0]) for p in allp])[:, 0].min()
    G["mass"] = float(m.body_mass.sum())


def kpose(qd):
    m, kd = G["m"], G["kd"]
    mujoco.mj_resetData(m, kd); kd.qpos[3] = 1.0
    for n, v in qd.items():
        kd.qpos[m.jnt_qposadr[m.joint(n).id]] = v
    mujoco.mj_forward(m, kd)


def kmesh(g):
    m, kd = G["m"], G["kd"]
    mid = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    return kd.geom_xpos[g] + v @ kd.geom_xmat[g].reshape(3, 3).T


def to_sole(p, f):
    kd = G["kd"]; b, Rsb, ob = f
    return Rsb @ (kd.xmat[b].reshape(3, 3).T @ (np.asarray(p) - kd.xpos[b]) - ob)


def cx_of(qd):
    full = dict(OLD, **qd); kpose(full)
    return float(np.mean([(to_sole(G["kd"].subtree_com[1], f)[0] - G["heel"]) * 1e3 for f in G["frames"]]))


def lowest(g):
    m, d = G["m"], G["d"]
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        return float((d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min() - m.geom_margin[g])
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
        R = d.geom_xmat[g].reshape(3, 3); s = m.geom_size[g]
        return float(d.geom_xpos[g][2] - np.abs(R[2] * s).sum() - m.geom_margin[g])
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE:
        return float(d.geom_xpos[g][2] - m.geom_size[g][0] - m.geom_margin[g])
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CAPSULE:
        R = d.geom_xmat[g].reshape(3, 3); return float(d.geom_xpos[g][2] - abs(R[2, 2]) * m.geom_size[g][1] - m.geom_size[g][0])
    raise ValueError(m.geom_type[g])


def pitch():
    ex = G["d"].xmat[G["tb"]].reshape(3, 3)[:, 0]
    return math.degrees(math.atan2(-ex[2], ex[0]))


def run(case, design, push, secs):
    m, d, ctl, names, qa = G["m"], G["d"], G["ctl"], G["names"], G["qa"]
    target0 = dict(OLD, **design.get("pose", {}))
    if case.startswith("set@T"):  # set down by hand in the design's own goal pose; "+fwd" adds the 00:35:43 set-down error
        dq = {n: STARTS["eploy1124-003535@00:35:43.86"]["q"][n] - OLD[n] for n in names} if case.endswith("+fwd") else {}
        qq_ = {n: target0[n] + dq.get(n, 0.0) for n in names}
        s = dict(q=qq_, start=dict(qq_), frm="monitor")
    else:
        s = STARTS[case]
    q0 = {n: s["q"][n] for n in names}
    ls = design.get("lead_scale", 1.0)  # 1 = the brain's lead-scaled start; the sim servo needs less lead than the robot's
    start = {n: q0[n] + (s["start"][n] - q0[n]) * ls for n in names}
    if s["frm"] == "monitor":
        for n, v in design.get("preload", {}).items():
            start[n] += v
    target = dict(OLD, **design.get("pose", {}))
    # robot-sag emulation (config "emul_ankle", rad, + = ankles forward): the robot settles about 7 mm cx further
    # forward than this sim (log0 23:54:37 stand + 3 s: robot 17.8, sim 11.0); its legs do not come all the way back on
    # the ramp (lift moves lag 3-11 deg, com-tip-test joint_shortfall_20261124.txt). Added to the ramp target only.
    ea = G.get("emul", 0.0)
    target["right_ankle"] += ea; target["left_ankle"] -= ea
    kp = design.get("kp", {"leg": 400, "head": 400})
    ramp = design.get("ramp", {"leg": 2.0, "head": 2.0})
    hdel = design.get("head_delay", 0.0)
    kpv = np.array([kp["leg"] if n in LEGS else kp["head"] for n in names], float)
    mujoco.mj_resetData(m, d)
    ctl.last_ts = 0.0; ctl._prev_motor_torque = np.zeros(len(ctl.actuator))
    G["bam"].actuator.kp = kpv.copy()
    Rt = feet_flat_rot(m, d, names, q0); qq = np.zeros(4); mujoco.mju_mat2Quat(qq, Rt.ravel())
    d.qpos[:3] = [0, 0, .12]; d.qpos[3:7] = qq; d.qpos[qa] = [q0[n] for n in names]
    mujoco.mj_forward(m, d)
    zl = min(lowest(g) for g in G["fgeoms"]); d.qpos[2] -= zl - 0.0002; mujoco.mj_forward(m, d)
    p0 = pitch(); dt = m.opt.timestep; per = int(round(0.02 / dt))
    tr = []; fell = None; maxdp = 0.0; pushed = False
    for k in range(int(secs / 0.02)):
        t = k * 0.02
        goal = []
        for n in names:
            dur, t0 = (ramp["leg"], 0.0) if n in LEGS else (ramp["head"], hdel)
            u = min(1.0, max(0.0, (t - t0) / dur)); u = u * u * (3 - 2 * u)
            goal.append(start[n] + (target[n] - start[n]) * u)
        ctl.q_target = np.array(goal)
        if push and not pushed and t >= push[0]:
            ex = d.xmat[G["tb"]].reshape(3, 3)[:, 0]; f = np.array([ex[0], ex[1], 0.0]); f /= np.linalg.norm(f)
            d.qvel[0:3] += push[1] * f; pushed = True
        for _ in range(per):
            ctl.update(); mujoco.mj_step(m, d)
        dp = pitch() - p0; maxdp = max(maxdp, abs(dp))
        if k % 5 == 4:
            qs = {n: float(d.qpos[qa[i]]) for i, n in enumerate(names)}
            tr.append([round(t + 0.02, 2), round(dp, 2), round(cx_of(qs), 2)])
        if fell is None and abs(dp) > 30:
            fell = (round(t, 2), "fwd" if dp > 0 else "back")
            break
    qs = {n: float(d.qpos[qa[i]]) for i, n in enumerate(names)}
    sag = {n: round(math.degrees(qs[n] - target[n]), 2) for n in names if n in LEGS and n.endswith(("knee", "ankle", "hip_pitch"))}
    cxs = [r[2] for r in tr]
    return dict(case=case, push=push, fell=fell, max_abs_dpitch=round(maxdp, 2), cx_min=min(cxs) if cxs else None,
                cx_max=max(cxs) if cxs else None, cx_end=cxs[-1] if cxs else None, dpitch_end=tr[-1][1] if tr else None,
                sag_end_deg=sag if fell is None else None, trace=tr)


def job(a):
    cfgd, dname, case, push = a
    if not G:
        G["fric"] = cfgd.get("fric", 1.0); G["emul"] = cfgd.get("emul_ankle", 0.0)
        setup_world(cfgd["manifest"], cfgd.get("volt", 7.2))
    r = run(case, cfgd["designs"][dname], push, cfgd.get("secs", 8.0))
    r["design"] = dname
    return r


if __name__ == "__main__":
    cfgd = json.load(open(sys.argv[1]))
    G["fric"] = cfgd.get("fric", 1.0); G["emul"] = cfgd.get("emul_ankle", 0.0)
    setup_world(cfgd["manifest"], cfgd.get("volt", 7.2))
    info = dict(manifest=os.path.basename(cfgd["manifest"]), fric=G["fric"], emul_ankle=G["emul"], mass_g=round(G["mass"] * 1e3, 1),
                cx_goal={k: round(cx_of(v.get("pose", {})), 2) for k, v in cfgd["designs"].items()})
    print(json.dumps(info), flush=True)
    jobs = [(cfgd, dn, c, p) for dn in cfgd["designs"] for c in cfgd["cases"] for p in cfgd.get("pushes", [None])]
    G.clear()
    with Pool(cfgd.get("procs", 4)) as pool:
        res = pool.map(job, jobs)
    for r in res:
        print(r["design"], r["case"], "push", r["push"], "FELL " + str(r["fell"]) if r["fell"] else "stood",
              "max|dp|", r["max_abs_dpitch"], "cx", r["cx_min"], r["cx_max"], "end", r["cx_end"], "sag", r["sag_end_deg"],
              flush=True)
    json.dump(dict(info=info, results=res), open(sys.argv[2], "w"))
