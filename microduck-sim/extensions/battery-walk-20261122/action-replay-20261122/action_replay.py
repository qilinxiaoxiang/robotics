"""Robot-action replay: the joint goals the robot's brain wrote, fed open loop into the MicroDuck sim from the robot's
logged state, to see how fast and in which channel the plant (actuators, contact, masses) parts from the robot with
the policy loop taken out.

Frames. Everything starts from the raw servo ticks: the sim joint angle is walk_brain.to_model(name, tick) with the
repository's base offsets (no ~/duck-zero-offset.json on the Mac mini), for the logged present position (pos_tick)
and the goal written that tick (goal_tick). The zero shift the robot ran (left_hip_roll 5.5, right_hip_roll -3.5,
head_roll -3.5, head_yaw -5 deg) moves the robot's logged q and its goals together; the raw ticks already hold the
real joint, exactly as the fitted cell's --zero reproduces it (sim joint = brain reading + shift). The trunk comes
from the raw BNO085 quaternion: q_trunk = raw * MOUNT_FIX * IMU_MOUNT_QUAT * S^-1 with S the sensor misalignment,
the fitted cell's --imu-pitch -2 --imu-roll -1 unless a fit moves it; the robot's brain trim (4 or 6) plays no part.
World yaw rate = raw quat applied to the raw gyro (robot) and R_trunk @ body angular velocity (sim).

Timing. Row k was logged at t_k after its goal write; its servo read finished about loop_ms - read_ms/2 earlier.
The state sample time is s_k = t_k - (loop_ms - read_ms / 2) / 1000, the goal reaches the bus at g_k = t_k - 4 ms
(plus --delay-ms). The sim starts at s_0 with the previous row's goal in force and steps 2.5 ms. KP is the logged
P gain of each row, the supply the row's battery_dv (servo_v, then 7.4 V when missing).

Stages (heavy ones run on the Mac mini, see run_replay.sh):
  cut     robot logs -> windows/<group>.json.gz: 1 s windows every 0.5 s inside balance stand, straight walk and
          turns in place (c1_robot_vs_sim.robot_segments; stand = gapcheck.stand_label "balance")
  sim     one parameter set over every window of the given groups -> results/<tag>.jsonl (per-window metrics)
  fit     joint CMA-ES over friction, servo friction, delay, kp, damping/armature, ankle zeros, IMU offset
  summary results/*.jsonl -> summary.txt
  export  every robot log -> actuator_data.npz (per-tick goal, q, dq, cur_ma, supply, kp, next-tick q index)
"""
import argparse
import glob
import gzip
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W = os.path.dirname(HERE)  # battery-walk-20261122
MAC = os.path.normpath(os.path.join(W, "..", "..", "guide", "firmware", "mac"))
sys.path.insert(0, W)
sys.path.insert(0, MAC)
if os.path.isdir(os.path.join(HERE, "_local_deps")):  # Mac mini: the MacBook's segmenters, the shared mirror left as it is
    sys.path.insert(0, os.path.join(HERE, "_local_deps"))

WIN_S, STEP_S, MAX_PER_KIND = 1.0, 0.5, 80
HORIZONS = (0.1, 0.3, 0.6, 1.0)
GROUPS_J = {"ankle": (0, 5), "knee": (1, 6), "hip_pitch": (2, 7), "hip_roll": (3, 8), "hip_yaw": (4, 9)}
KINDS = ("stand", "walk", "turnl", "turnr")
# divergence thresholds per channel (first crossing time = "diverges first")
THR = {"joint": 0.05, "tilt_deg": 3.0, "yaw_rate": 0.5}
CELL_IMU = (-2.0, -1.0)  # fitted cell --imu-pitch / --imu-roll (repro_cand_fit.sh)
CELL = dict(mu=0.4, fric=1.25, delay_ms=0.0, kp_scale=1.0, damparm=1.0, ank_r=0.0, ank_l=0.0,
            imu_pitch=CELL_IMU[0], imu_roll=CELL_IMU[1], trunk_mass=1.0)
GOAL_LAG_S = 0.004

# log groups: (group, manifest, [files relative to W]); ref650 lives on the Mac mini (stand-ref-logs/ref650, gitignored)
LOGS = {
    "C2": ["c1-robot/duck_wired_log_c2s1b-1122.slice.jsonl", "robot-logs-20261122/duck_wired_log_hdg1122.jsonl",
           "robot-logs-20261122/duck_wired_log_bat1122c.jsonl", "robot-logs-20261122/duck_wired_log_c2s2b1122.jsonl"],
    "C1": ["c1-robot/duck_wired_log_c1s1-1122.slice.jsonl", "c1-robot/duck_wired_log_c1s1b-1122b.slice.jsonl"],
    "ref650": "stand-ref-logs/ref650/*.jsonl",
}
MANIFEST = {"C2": "current", "C1": "current", "ref650": "battery-20261104"}


# ------------------------------------------------------------------ quaternions
def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw])


def qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qrot(q, v):
    return qmul(qmul(q, [0.0, *v]), qconj(q))[1:]


def q_pr(pitch_deg, roll_deg):
    """qy(pitch) * qx(roll), the brain_sim_check Rimu = rot_y(pitch) @ rot_x(roll) as a quaternion."""
    h, r = math.radians(pitch_deg) / 2, math.radians(roll_deg) / 2
    return qmul([math.cos(h), 0, math.sin(h), 0], [math.cos(r), math.sin(r), 0, 0])


def grav_body(q):
    return qrot(qconj(q), [0.0, 0.0, -1.0])


def pitch_roll(g):
    return math.degrees(math.atan2(g[0], -g[2])), math.degrees(math.atan2(g[1], -g[2]))


# ------------------------------------------------------------------ cut
def tick_to_model():
    import walk_brain as wb
    return wb.NAMES, wb.to_model, wb.VEL_UNIT, wb.SIGN, wb.IMU_MOUNT_QUAT, wb.MOUNT_FIX


def row_rec(r, names, to_model, prev_goal):
    g = r.get("goal_tick")
    goal = [to_model(n, g[str(i + 1)]) for i, n in enumerate(names)] if g else prev_goal
    kp = r.get("kp")
    if isinstance(kp, dict):
        kp = [float(kp[n]) for n in names]
    sv = (r.get("servo_v") or [None, None])[1]
    dv = r.get("battery_dv")
    return dict(t=r["t"], lm=r.get("loop_ms") or 20.0, rm=r.get("read_ms") or 10.0, f=bool(r.get("fresh")),
                q=[to_model(n, k) for n, k in zip(names, r["pos_tick"])], cur=r.get("cur_ma"),
                vel=r.get("vel_tick"), g=goal, kp=kp, v=dv / 10 if dv else sv, quat=r.get("quat"),
                gyro=r.get("gyro"), iv=bool(r.get("imu_valid")) and (r.get("imu_age") or 1) < 0.06,
                pol=r.get("policy"))


def kind_of(s, G):
    vx, vy, vt = s["cmd"]
    if s["cls"] == "stand":
        lab, _ = G.stand_label(s)
        return "stand" if lab == "balance" else None
    if abs(vy) > 1e-6:
        return None
    if vx > 0.1 and abs(vt) < 0.05:
        return "walk"
    if abs(vx) < 1e-6 and abs(vt) > 0.2:
        return "turnl" if vt > 0 else "turnr"
    return None


def cut(args):
    import c1_robot_vs_sim as C
    import gapcheck as G
    names, to_model, *_ = tick_to_model()
    for group in args.groups:
        files = LOGS[group]
        files = sorted(glob.glob(os.path.join(W, files))) if isinstance(files, str) else [os.path.join(W, f) for f in files]
        wins, seen = {k: [] for k in KINDS}, set()
        for p in files:
            if not os.path.exists(p):
                print(f"cut {group}: missing {p}", flush=True)
                continue
            segs = C.robot_segments(p, keep_rows=True)
            for s in segs:
                k = kind_of(s, G)
                R = s["rows"]
                if k is None or not all(r.get("goal_tick") and r.get("pos_tick") for r in R):
                    continue
                t = np.array([r["t"] for r in R])
                st = t[0]
                while st + WIN_S + 0.04 <= t[-1]:
                    i0 = int(np.searchsorted(t, st))
                    i1 = int(np.searchsorted(t, st + WIN_S + 0.04))
                    key = round(t[i0], 2)
                    sub = R[i0:i1 + 1]
                    if i0 >= 1 and key not in seen and sub[0].get("fresh") and sub[0].get("imu_valid") \
                            and np.max(np.diff(t[i0 - 1:i1 + 1])) < 0.1:
                        seen.add(key)
                        prev = row_rec(R[i0 - 1], names, to_model, None)
                        rows = []
                        for r in sub:
                            rows.append(row_rec(r, names, to_model, rows[-1]["g"] if rows else prev["g"]))
                        wins[k].append(dict(group=group, log=os.path.basename(p), kind=k, t0=float(t[i0]),
                                            policy=s.get("policy"), fall=s.get("fall"),
                                            seg_t0=float(t[0]), goal_prev=prev["g"], kp_prev=prev["kp"], rows=rows))
                    st += STEP_S
            print(f"cut {group}: {os.path.basename(p)} -> " + ", ".join(f"{k} {len(v)}" for k, v in wins.items()), flush=True)
        out = []
        rng = np.random.default_rng(0)
        for k, v in wins.items():
            if len(v) > MAX_PER_KIND:  # evenly over time, so one long stand does not take every slot
                v = [v[i] for i in np.linspace(0, len(v) - 1, MAX_PER_KIND).round().astype(int)]
            for i, w in enumerate(v):
                w["id"] = f"{group}-{k}-{i:03d}"
                w["split"] = "train" if rng.random() < 0.5 else "test"
            out += v
        os.makedirs(os.path.join(HERE, "windows"), exist_ok=True)
        with gzip.open(os.path.join(HERE, "windows", f"{group}.json.gz"), "wt") as f:
            json.dump(out, f)
        print(f"cut {group}: kept " + ", ".join(f"{k} {sum(w['kind'] == k for w in out)}" for k in KINDS), flush=True)


def load_windows(groups):
    out = []
    for g in groups:
        with gzip.open(os.path.join(HERE, "windows", f"{g}.json.gz"), "rt") as f:
            out += json.load(f)
    return out


# ------------------------------------------------------------------ sim
class Replayer:
    """One loaded model; replay(window, params) resets it and runs the window open loop."""

    def __init__(self, manifest):
        sys.argv = sys.argv[:1]
        import brain_sim_check as B
        import mujoco
        self.B, self.mj = B, mujoco
        a = argparse.Namespace(model="asbuilt", manifest=manifest,
                               historical_model=None if manifest == "current" else "action replay of 650 mAh logs")
        if manifest != "current":
            a.manifest = os.path.join(os.path.dirname(B.CURRENT_MODEL), "manifests", f"{manifest}.json")
        self.model_info = B.resolve_model(a)
        c0 = B.cfg(0.09, model="asbuilt", kp=200, voltage=7.4)
        c0["friction"] = 1.0
        c0["mass_manifest"] = os.path.abspath(a.manifest)
        m, d, c, names, bam = B.ev.load(c0)
        self.m, self.d, self.c, self.names, self.bam = m, d, c, names, bam
        import walk_brain as wb
        self.wb = wb
        self.idx = [names.index(n) for n in wb.NAMES]  # Brain/servo order -> actuator order
        ji = np.array([m.actuator(n).trnid[0] for n in names])
        self.qa, self.va = m.jnt_qposadr[ji], m.jnt_dofadr[ji]
        self.trunk = m.body("trunk_base").id
        self.floor = m.geom("floor").id
        self.foot_body = [m.body("ankle_right").id, m.body("ankle_left").id]
        self.foot_geoms = [{g for g in range(m.ngeom) if m.geom_bodyid[g] == b} for b in self.foot_body]
        self.fric_geoms = [self.floor] + [g for s in self.foot_geoms for g in s]
        self.base = dict(fric={p: getattr(bam, p).value for p in (
            "friction_base", "friction_stribeck", "load_friction_base", "load_friction_stribeck", "load_friction_motor",
            "load_friction_external", "load_friction_motor_stribeck", "load_friction_external_stribeck")
            if getattr(bam, p, None) is not None},
            visc=bam.friction_viscous.value, arm=m.dof_armature[self.va].copy(),
            mass=float(m.body_mass[self.trunk]), inertia=m.body_inertia[self.trunk].copy())
        self.applied = None

    def set_params(self, P):
        m, bam, B = self.m, self.bam, self.base
        key = (P["mu"], P["fric"], P["damparm"], P["trunk_mass"])
        if key == self.applied:
            return
        for g in self.fric_geoms:
            m.geom_friction[g, 0] = P["mu"]
        for p, v in B["fric"].items():
            getattr(bam, p).value = v * P["fric"]
        bam.friction_viscous.value = B["visc"] * P["damparm"]
        m.dof_armature[self.va] = B["arm"] * P["damparm"]
        m.body_mass[self.trunk] = B["mass"] * P["trunk_mass"]
        m.body_inertia[self.trunk] = B["inertia"] * P["trunk_mass"]
        self.mj.mj_setConst(m, self.d)
        self.applied = key

    def replay(self, w, P, rec=None):
        mj, m, d, c, bam = self.mj, self.m, self.d, self.c, self.bam
        self.set_params(P)
        R = w["rows"]
        n = len(self.names)
        off = np.zeros(n)  # per-actuator zero offset of the physical joint against base ticks (ankle fit)
        off[self.names.index("right_ankle")] = math.radians(P["ank_r"])
        off[self.names.index("left_ankle")] = math.radians(P["ank_l"])

        def to_act(v):
            a = np.zeros(n)
            a[self.idx] = v
            return a

        S = q_pr(P["imu_pitch"], P["imu_roll"])
        MF, IM = self.wb.MOUNT_FIX, self.wb.IMU_MOUNT_QUAT

        def trunk_q(raw):
            return qmul(qmul(qmul(raw, MF), IM), qconj(S))

        r0 = R[0]
        s_t = np.array([r["t"] - (r["lm"] - 0.5 * r["rm"]) / 1000.0 for r in R])
        g_t = np.array([r["t"] - GOAL_LAG_S for r in R]) + P["delay_ms"] / 1000.0
        T0 = s_t[0]
        mj.mj_resetData(m, d)
        qT = trunk_q(r0["quat"])
        d.qpos[3:7] = qT / np.linalg.norm(qT)
        d.qpos[self.qa] = to_act(r0["q"]) + off
        wb = self.wb
        dq0 = [v * wb.VEL_UNIT * wb.SIGN[nm] for v, nm in zip(r0["vel"], wb.NAMES)] if r0.get("vel") else [0.0] * n
        d.qvel[self.va] = to_act(dq0)
        om_w = qrot(r0["quat"], r0["gyro"] or [0, 0, 0])
        d.qvel[3:6] = qrot(qconj(d.qpos[3:7]), om_w)
        mj.mj_forward(m, d)
        pts = self.B.sole_points(m, d)
        low = [p[:, 2].min() for p in pts]
        d.qpos[2] -= min(low) - 0.0005
        mj.mj_forward(m, d)
        # stance foot (lower one) still: trunk linear velocity = minus that foot's velocity
        st = int(np.argmin(low))
        v6 = np.zeros(6)
        mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, self.foot_body[st], v6, 0)
        d.qvel[0:3] -= v6[3:6]
        mj.mj_forward(m, d)
        c.q_target = d.qpos[self.qa].copy()  # the patched bam's controller has no reset(); its only state is these two
        c.last_ts = d.time
        goals = [(-1e9, w["goal_prev"], w.get("kp_prev"))] + [(g_t[k] - T0, R[k]["g"], R[k]["kp"]) for k in range(len(R))]
        vin = [r["v"] for r in R if r["v"]]
        bam.actuator.vin = float(np.median(vin)) if vin else 7.4
        dt = m.opt.timestep
        gi = 0
        cur_goal = None
        out = dict(tau=[], ej=[], pitch=[], roll=[], tilt=[], yaw=[], ryaw=[], syaw=[], contact=[], slip=[])
        tau_end = s_t[-1] - T0
        k_cmp = 0
        t_sim = 0.0
        fell = False
        while k_cmp < len(R):
            while gi + 1 < len(goals) and goals[gi + 1][0] <= t_sim + 1e-9:
                gi += 1
            if cur_goal is not gi:
                _, g, kp = goals[gi]
                c.q_target = to_act(g) + off
                if kp is not None:
                    bam.actuator.kp = (np.array(to_act(kp)) if isinstance(kp, list) else float(kp)) * P["kp_scale"]
                cur_goal = gi
            # compare at the robot's state sample times
            while k_cmp < len(R) and s_t[k_cmp] - T0 <= t_sim + dt / 2:
                r = R[k_cmp]
                if r["f"] and r["iv"]:
                    qs = d.qpos[self.qa][self.idx] - off[self.idx]
                    e = qs - np.array(r["q"])
                    gs = grav_body(d.qpos[3:7])
                    gr = grav_body(trunk_q(r["quat"]))
                    ps, rs = pitch_roll(gs)
                    pr, rr = pitch_roll(gr)
                    Rm = d.xmat[self.trunk].reshape(3, 3)
                    syaw = float((Rm @ d.qvel[3:6])[2])
                    ryaw = float(qrot(r["quat"], r["gyro"] or [0, 0, 0])[2])
                    con = [0, 0]
                    for i in range(d.ncon):
                        cg = d.contact[i]
                        gg = {cg.geom1, cg.geom2}
                        if self.floor in gg:
                            for f in (0, 1):
                                if gg & self.foot_geoms[f]:
                                    con[f] = 1
                    sl = []
                    for f in (0, 1):
                        if con[f]:
                            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, self.foot_body[f], v6, 0)
                            sl.append(float(np.hypot(v6[3], v6[4])))
                    out["tau"].append(s_t[k_cmp] - T0)
                    out["ej"].append(e.tolist())
                    out["pitch"].append(ps - pr)
                    out["roll"].append(rs - rr)
                    out["tilt"].append(math.degrees(math.acos(float(np.clip(gs @ gr, -1, 1)))))
                    out["ryaw"].append(ryaw)
                    out["syaw"].append(syaw)
                    out["contact"].append(con)
                    out["slip"].append(float(np.mean(sl)) if sl else None)
                if rec is not None:  # self-test: this tick as a robot row would log it (ticks, raw quat and gyro)
                    qs = d.qpos[self.qa][self.idx] - off[self.idx]
                    dqs = d.qvel[self.va][self.idx]
                    raw = qmul(qmul(qmul(d.qpos[3:7], S), qconj(IM)), qconj(MF))
                    om = d.xmat[self.trunk].reshape(3, 3) @ d.qvel[3:6]
                    rec.append(dict(r, q=[round(x / wb.TICK) * wb.TICK for x in qs],
                                    vel=[int(round(v / wb.VEL_UNIT / wb.SIGN[nm])) for v, nm in zip(dqs, wb.NAMES)],
                                    quat=raw.tolist(), gyro=qrot(qconj(raw), om).tolist(), f=True, iv=True))
                k_cmp += 1
            if t_sim > tau_end + dt:
                break
            c.update()
            mj.mj_step(m, d)
            t_sim += dt
            if not np.all(np.isfinite(d.qpos)):
                fell = True
                break
        return metrics(w, out, fell)


def metrics(w, o, blew_up=False):
    tau = np.array(o["tau"])
    E = np.array(o["ej"]) if o["ej"] else np.zeros((0, 14))
    res = dict(id=w["id"], group=w["group"], kind=w["kind"], log=w["log"], t0=w["t0"], split=w["split"],
               n=len(tau), blew_up=blew_up)
    if len(tau) < 10:
        res["bad"] = True
        return res
    # yaw rate: both sides averaged over 0.1 s (5 ticks); the robot's gyro jumps ~1 rad/s tick to tick while walking
    ysm = np.convolve(np.array(o["syaw"]) - np.array(o["ryaw"]), np.ones(5) / 5, mode="same")
    tilt, pitch, roll = np.array(o["tilt"]), np.array(o["pitch"]), np.array(o["roll"])
    hz = {}
    for h in HORIZONS:
        sel = (tau >= h - 0.05) & (tau <= h + 0.05)
        if not sel.any():
            sel = np.abs(tau - h) == np.abs(tau - h).min()
        d = {g: float(np.sqrt(np.mean(E[sel][:, list(ix)] ** 2))) for g, ix in GROUPS_J.items()}
        d.update(pitch=float(np.mean(np.abs(pitch[sel]))), roll=float(np.mean(np.abs(roll[sel]))),
                 pitch_bias=float(np.mean(pitch[sel])), roll_bias=float(np.mean(roll[sel])),
                 tilt=float(np.mean(tilt[sel])), yaw_rate=float(np.sqrt(np.mean(ysm[tau <= h + 0.05] ** 2))),
                 yaw_bias=float(np.mean(ysm[tau <= h + 0.05])))
        hz[str(h)] = d
    res["h"] = hz
    over = tau[tilt > 5.0]
    res["t_tilt5"] = float(over[0]) if len(over) else None
    first = {}
    for g, ix in GROUPS_J.items():
        x = np.sqrt(np.mean(E[:, list(ix)] ** 2, axis=1))
        hit = tau[x > THR["joint"]]
        first[g] = float(hit[0]) if len(hit) else None
    hit = tau[np.maximum(np.abs(pitch), np.abs(roll)) > THR["tilt_deg"]]
    first["pitch_roll"] = float(hit[0]) if len(hit) else None
    hit = tau[np.abs(ysm) > THR["yaw_rate"]]
    first["yaw_rate"] = float(hit[0]) if len(hit) else None
    res["first"] = first
    res["first_pitch_or_roll"] = "pitch" if np.abs(pitch).max() >= np.abs(roll).max() else "roll"
    con = np.array(o["contact"])
    res["sim_contact_frac"] = con.mean(0).tolist()
    sl = [s for s in o["slip"] if s is not None]
    res["sim_slip_mean"] = float(np.mean(sl)) if sl else None
    res["sim_slip_p90"] = float(np.percentile(sl, 90)) if sl else None
    # fit loss: normalised squared error, each term capped so a sim that falls over does not swamp the sum
    lj = np.minimum((E[:, :10] / THR["joint"]) ** 2, 100.0).mean(1)
    lt = np.minimum((tilt / THR["tilt_deg"]) ** 2, 100.0)
    ly = np.minimum((ysm / THR["yaw_rate"]) ** 2, 100.0)
    res["loss"] = float(np.mean(lj + lt + ly))
    return res


def parse_params(s):
    P = dict(CELL)
    for kv in (s or "").split(","):
        if kv:
            k, v = kv.split("=")
            P[k] = float(v)
    return P


def imu_offsets():
    p = os.path.join(HERE, "imu_offset.json")
    return json.load(open(p)) if os.path.exists(p) else {}


def imu(args):
    """Sensor misalignment S from balance stands: the trunk orientation that puts both soles flat at the logged joint
    angles (static_gap.feet_flat_rot, the stand pose's own rule) against raw * MOUNT_FIX * IMU_MOUNT_QUAT, every 10th
    tick of every stand window. Median per group -> imu_offset.json (the replay's IMU offset unless --params sets it)."""
    import mujoco as mj
    from scipy.optimize import least_squares
    out = imu_offsets()
    for grp in args.groups:
        rp = Replayer(MANIFEST[grp])
        res = []
        for w in [w for w in load_windows([grp]) if w["kind"] == "stand"]:
            for r0 in w["rows"][::10]:
                if not r0["iv"]:
                    continue
                sb = qmul(qmul(r0["quat"], rp.wb.MOUNT_FIX), rp.wb.IMU_MOUNT_QUAT)
                a = np.zeros(14)
                a[rp.idx] = r0["q"]
                Rt = rp.B.feet_flat_rot(rp.m, rp.d, rp.names, dict(zip(rp.names, a)))
                qt = np.zeros(4)
                mj.mju_mat2Quat(qt, Rt.ravel())
                gs, gt = grav_body(sb), grav_body(qt)
                res.append(least_squares(lambda x: qrot(qconj(q_pr(*x)), gt) - gs, [0.0, 0.0]).x)
        res = np.array(res)
        out[grp] = dict(imu_pitch=float(np.median(res[:, 0])), imu_roll=float(np.median(res[:, 1])), n=len(res),
                        q25=np.percentile(res, 25, 0).tolist(), q75=np.percentile(res, 75, 0).tolist())
        print(grp, json.dumps(out[grp]), flush=True)
        with open(os.path.join(HERE, "imu_offset.json"), "w") as f:
            json.dump(out, f, indent=1)


def window_params(P, w, explicit, offs):
    """The run's parameters for one window: with --imu-flat, the flat-foot IMU offset of the window's group."""
    if "imu_pitch" in explicit or w["group"] not in offs:
        return P
    return dict(P, imu_pitch=offs[w["group"]]["imu_pitch"], imu_roll=offs[w["group"]]["imu_roll"])


def sim(args):
    P = parse_params(args.params)
    if args.params_file:  # e.g. results/fit_best.json: the joint fit's parameters (IMU offset included)
        P.update(json.load(open(args.params_file))["params"])
    explicit = {kv.split("=")[0] for kv in (args.params or "").split(",") if kv} | (
        set(P) if args.params_file else set())
    offs = imu_offsets() if args.imu_flat else {}
    W_ = [w for w in load_windows(args.groups)]
    if args.split:
        W_ = [w for w in W_ if w["split"] == args.split]
    by_man = {}
    for w in W_:
        by_man.setdefault(MANIFEST[w["group"]], []).append(w)
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    out = os.path.join(HERE, "results", f"{args.tag}.jsonl")
    t0 = time.time()
    with open(out + ".tmp", "w") as f:
        f.write(json.dumps(dict(meta=True, tag=args.tag, params=P, groups=args.groups,
                                imu_offsets={g: v for g, v in offs.items() if "imu_pitch" not in explicit})) + "\n")
        for man, ws in by_man.items():
            rp = Replayer(man)
            for i, w in enumerate(ws):
                r = rp.replay(w, window_params(P, w, explicit, offs))
                r["params_tag"] = args.tag
                f.write(json.dumps(r) + "\n")
                if i % 20 == 0:
                    print(f"{args.tag} {man}: {i + 1}/{len(ws)} windows, {time.time() - t0:.0f} s", flush=True)
    os.replace(out + ".tmp", out)
    print(f"{args.tag}: {len(W_)} windows in {time.time() - t0:.0f} s -> {out}", flush=True)


def selftest(args):
    """Machinery floor: replay the sim's own trajectory. Each C2 window is run once (the source run, robot goals),
    its ticks logged as the robot would (q in whole ticks, vel ticks, raw quat and gyro, same timing); the replay then
    starts from that log's tick at 0.3 s and must follow the source run. Any error left is the replay's own (start-state
    reconstruction: stance-foot trunk velocity, height, quantised q and dq), the floor under every real-robot number."""
    P = parse_params(args.params)
    rp = Replayer("current")
    out = []
    for k in KINDS:
        for w in [w for w in load_windows(["C2"]) if w["kind"] == k][:args.n]:
            rec = []
            rp.replay(w, P, rec)
            k0 = int(np.searchsorted([r["t"] for r in rec], rec[0]["t"] + 0.3))
            if k0 < 1 or len(rec) - k0 < 20:
                continue
            ws = dict(w, id=w["id"] + "-self", rows=rec[k0:], goal_prev=rec[k0 - 1]["g"], kp_prev=rec[k0 - 1]["kp"])
            r = rp.replay(ws, P)
            out.append(r)
            print(json.dumps(dict(id=ws["id"], t5=r.get("t_tilt5"), h={h: {g: round(v, 4) for g, v in d.items()}
                                                                         for h, d in r.get("h", {}).items()})), flush=True)
    with open(os.path.join(HERE, "results", "selftest.jsonl"), "w") as f:
        f.write(json.dumps(dict(meta=True, tag="selftest", params=P, groups=["C2"])) + "\n")
        for r in out:
            f.write(json.dumps(r) + "\n")


# ------------------------------------------------------------------ fit (CMA-ES, small and dependency-free)
FIT_KEYS = [("mu", 0.15, 1.3), ("fric", 0.6, 3.0), ("delay_ms", 0.0, 40.0), ("kp_scale", 0.6, 1.5),
            ("damparm", 0.4, 2.5), ("ank_r", -12.0, 12.0), ("ank_l", -12.0, 12.0), ("imu_pitch", -8.0, 12.0),
            ("imu_roll", -5.0, 4.0)]
_RP, _WIN = None, None


def _x_to_P(x):
    P = dict(CELL)  # trunk_mass stays 1.0; every FIT_KEYS entry is set below
    for (k, lo, hi), u in zip(FIT_KEYS, x):
        P[k] = lo + (hi - lo) * (0.5 - 0.5 * math.cos(math.pi * u))  # u unbounded, reflected into [lo, hi]
    return P


def _P_to_x(P):
    return np.array([math.acos(1 - 2 * (P[k] - lo) / (hi - lo)) / math.pi for k, lo, hi in FIT_KEYS])


def _init_worker(groups, split):
    global _RP, _WIN
    _WIN = [w for w in load_windows(groups) if w["split"] == split and MANIFEST[w["group"]] == "current"]
    _RP = Replayer("current")


def _loss(x):
    P = _x_to_P(x)
    L = [_RP.replay(w, P).get("loss", 1e3) for w in _WIN]
    return float(np.mean(L))


def fit(args):
    import multiprocessing as mp
    N = len(FIT_KEYS)
    lam = args.popsize
    mu = lam // 2
    wts = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1))
    wts /= wts.sum()
    mueff = 1 / np.sum(wts ** 2)
    cc, cs = (4 + mueff / N) / (N + 4 + 2 * mueff / N), (mueff + 2) / (N + mueff + 5)
    c1 = 2 / ((N + 1.3) ** 2 + mueff)
    cmu = min(1 - c1, 2 * (mueff - 2 + 1 / mueff) / ((N + 2) ** 2 + mueff))
    damps = 1 + 2 * max(0, math.sqrt((mueff - 1) / (N + 1)) - 1) + cs
    chiN = math.sqrt(N) * (1 - 1 / (4 * N) + 1 / (21 * N * N))
    m = _P_to_x(CELL)  # the fitted cell (IMU -2 / -1); the flat-foot offset is run as its own variant
    sigma = 0.12
    Cm, pc, ps = np.eye(N), np.zeros(N), np.zeros(N)
    rng = np.random.default_rng(1)
    log = open(os.path.join(HERE, "results", "fit_log.jsonl"), "w")
    best = (None, 1e9)
    with mp.get_context("spawn").Pool(args.workers, initializer=_init_worker, initargs=(args.groups, "train")) as pool:
        base = pool.map(_loss, [m])[0]
        log.write(json.dumps(dict(gen=0, cell_loss=base, P=_x_to_P(m))) + "\n")
        log.flush()
        print(f"fit: cell loss {base:.3f}", flush=True)
        best = (m.copy(), base)
        for gen in range(1, args.gens + 1):
            evals, B_ = np.linalg.eigh(Cm)
            D = np.sqrt(np.maximum(evals, 1e-20))
            Z = rng.standard_normal((lam, N))
            Y = Z * D @ B_.T
            X = m + sigma * Y
            L = np.array(pool.map(_loss, list(X)))
            order = np.argsort(L)
            if L[order[0]] < best[1]:
                best = (X[order[0]].copy(), float(L[order[0]]))
            y_w = wts @ Y[order[:mu]]
            m = m + sigma * y_w
            Cinv_half = B_ @ np.diag(1 / D) @ B_.T
            ps = (1 - cs) * ps + math.sqrt(cs * (2 - cs) * mueff) * Cinv_half @ y_w
            hs = np.linalg.norm(ps) / math.sqrt(1 - (1 - cs) ** (2 * gen)) / chiN < 1.4 + 2 / (N + 1)
            pc = (1 - cc) * pc + hs * math.sqrt(cc * (2 - cc) * mueff) * y_w
            Cm = (1 - c1 - cmu) * Cm + c1 * (np.outer(pc, pc) + (not hs) * cc * (2 - cc) * Cm) \
                + cmu * (Y[order[:mu]].T * wts) @ Y[order[:mu]]
            sigma *= math.exp((cs / damps) * (np.linalg.norm(ps) / chiN - 1))
            rec = dict(gen=gen, best=best[1], gen_best=float(L[order[0]]), gen_median=float(np.median(L)),
                       sigma=sigma, P_best=_x_to_P(best[0]), P_mean=_x_to_P(m))
            log.write(json.dumps(rec) + "\n")
            log.flush()
            print(f"fit gen {gen}: best {best[1]:.3f} gen median {np.median(L):.3f} sigma {sigma:.3f}", flush=True)
            if sigma < 0.005:
                break
    P = _x_to_P(best[0])
    with open(os.path.join(HERE, "results", "fit_best.json"), "w") as f:
        json.dump(dict(params=P, train_loss=best[1], cell_train_loss=base), f, indent=1)
    print("fit best: " + ",".join(f"{k}={P[k]:.4g}" for k, _, _ in FIT_KEYS), flush=True)


# ------------------------------------------------------------------ summary
def summary(args):
    rows = {}
    for p in sorted(glob.glob(os.path.join(HERE, "results", "*.jsonl"))):
        if p.endswith("fit_log.jsonl"):
            continue
        meta, R = None, []
        for l in open(p):
            d = json.loads(l)
            if d.get("meta"):
                meta = d
            elif not d.get("bad"):
                R.append(d)
        rows[os.path.basename(p)[:-6]] = (meta, R)

    def med(R, f):
        v = [f(r) for r in R]
        v = [x for x in v if x is not None]
        return float(np.median(v)) if v else float("nan")

    def line(R, h="0.3"):
        return (" ".join(f"{g[:5]} {math.degrees(med(R, lambda r: r['h'][h][g])):4.1f}" for g in GROUPS_J)
                + f" | pitch {med(R, lambda r: r['h'][h]['pitch']):4.1f} (bias {med(R, lambda r: r['h'][h]['pitch_bias']):+5.1f})"
                + f" roll {med(R, lambda r: r['h'][h]['roll']):4.1f} (bias {med(R, lambda r: r['h'][h]['roll_bias']):+5.1f})"
                + f" yawrate {med(R, lambda r: r['h'][h]['yaw_rate']):4.2f}")

    def first_chan(R):
        chans = list(GROUPS_J) + ["pitch_roll", "yaw_rate"]
        tm = {c: med(R, lambda r, c=c: r["first"][c] if r["first"][c] is not None else 1.5) for c in chans}
        win = {c: 0 for c in chans}
        for r in R:
            t_ = {c: r["first"][c] for c in chans if r["first"][c] is not None}
            if t_:
                win[min(t_, key=t_.get)] += 1
        return tm, win

    out = []
    pr = lambda s: out.append(s)  # noqa: E731
    pr("Action replay: robot servo goals fed open loop into the sim from the robot's logged state (medians over windows).")
    pr("Joint errors in deg RMS per group; pitch/roll |error| deg; yaw rate RMS error rad/s up to the horizon;")
    pr(f"t5 = time until trunk tilt error > 5 deg (median, >1.0 = never in the window); thresholds for 'first': joint "
       f"group RMS > {math.degrees(THR['joint']):.1f} deg, pitch or roll > {THR['tilt_deg']} deg, yaw rate (0.1 s mean) "
       f"> {THR['yaw_rate']} rad/s.")
    for tag in ("selftest", "cell", "flatimu"):
        if tag not in rows:
            continue
        meta, R = rows[tag]
        pr(f"\n== {tag}: params {meta['params']}")
        for grp in sorted({r["group"] for r in R}):
            for k in KINDS:
                S = [r for r in R if r["group"] == grp and r["kind"] == k]
                if not S:
                    continue
                pr(f"-- {grp} {k}: {len(S)} windows from {len({r['log'] for r in S})} logs")
                for h in ("0.1", "0.3", "0.6", "1.0"):
                    pr(f"   t={h}: " + line(S, h))
                t5 = [r["t_tilt5"] for r in S]
                tm, win = first_chan(S)
                pr(f"   t5 median {np.median([x if x is not None else 1.5 for x in t5]):.2f} s, "
                   f"{sum(x is not None for x in t5)}/{len(S)} reach 5 deg; first-crossing median s: "
                   + " ".join(f"{c} {v:.2f}" for c, v in tm.items()))
                pr("   diverges first (count of windows): " + " ".join(f"{c} {v}" for c, v in win.items() if v)
                   + f"; sim slip mean {med(S, lambda r: r['sim_slip_mean']) * 1000:.0f} mm/s, "
                   f"loss {med(S, lambda r: r['loss']):.2f}")
    # sweeps: one parameter at a time, loss per kind (C2 + C1 windows)
    sweeps = {}
    for tag, (meta, R) in rows.items():
        if tag.startswith("sw_"):
            _, key, val = tag.split("_", 2)
            sweeps.setdefault(key, []).append((float(val), R))
    if sweeps:
        pr("\n== single-parameter sweeps (others at the fitted cell); median window loss per kind, lower is better")
        for key, L in sorted(sweeps.items()):
            L.sort()
            pr(f"-- {key}")
            best = {}
            for val, R in L:
                cells = []
                for k in KINDS:
                    S = [r for r in R if r["kind"] == k and r["group"] in ("C2", "C1")]
                    lv = med(S, lambda r: r["loss"])
                    cells.append(f"{k} {lv:6.2f}")
                    if k not in best or lv < best[k][1]:
                        best[k] = (val, lv)
                allv = med([r for r in R if r["group"] in ("C2", "C1")], lambda r: r["loss"])
                cells.append(f"all {allv:6.2f}")
                if "all" not in best or allv < best["all"][1]:
                    best["all"] = (val, allv)
                rv = med([r for r in R if r["group"] == "ref650"], lambda r: r["loss"])
                cells.append(f"| ref650 {rv:6.2f}")
                if "ref650" not in best or rv < best["ref650"][1]:
                    best["ref650"] = (val, rv)
                pr(f"   {val:g}: " + " ".join(cells))
            pr("   best: " + ", ".join(f"{k} {v[0]:g}" for k, v in best.items())
               + ("; one value fits all kinds" if len({v[0] for k, v in best.items() if k in KINDS}) == 1
                  else "; kinds disagree"))
    for tag in ("fit_test", "fit_train", "fit_ref650", "cell_test", "cell_train"):
        if tag in rows:
            meta, R = rows[tag]
            pr(f"\n== {tag}: " + ", ".join(f"{k} loss {med([r for r in R if r['kind'] == k], lambda r: r['loss']):.2f} "
                                           f"(n {sum(r['kind'] == k for r in R)})" for k in KINDS))
            for k in KINDS:
                S = [r for r in R if r["kind"] == k]
                if S:
                    pr(f"   {k} t=0.3: " + line(S))
    txt = "\n".join(out)
    print(txt)
    with open(os.path.join(HERE, "summary.txt"), "w") as f:
        f.write(txt + "\n")


# ------------------------------------------------------------------ export (actuator-network data)
def export(args):
    names, to_model, VEL, SIGN, _, _ = tick_to_model()
    files = []
    for g in ("C2", "C1"):
        files += [os.path.join(W, f) for f in LOGS[g]]
    files += sorted(glob.glob(os.path.join(W, "robot-logs-20261122", "duck_wired_log_app1122-*.jsonl")))
    files += sorted(glob.glob(os.path.join(W, "c1-robot", "duck_wired_log_c1s1b-1122.slice.jsonl")))
    files += sorted(glob.glob(os.path.join(W, "stand-ref-logs", "ref650", "*.jsonl")))
    files = [f for f in dict.fromkeys(files) if os.path.exists(f)]
    modes = {}
    T, LOG, MODE, TQ, FR, Q, G, DQ, CUR, V, KP = ([] for _ in range(11))
    seen = set()
    for li, p in enumerate(files):
        for raw in open(p, "rb"):
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t = r.get("t")
            if t is None or r.get("pos_tick") is None or round(t, 3) in seen:
                continue
            seen.add(round(t, 3))
            gt = r.get("goal_tick")
            kp = r.get("kp")
            dv = r.get("battery_dv")
            sv = (r.get("servo_v") or [None, None])[1]
            T.append(t)
            LOG.append(li)
            MODE.append(modes.setdefault(r.get("mode") or "none", len(modes)))
            TQ.append(bool(r.get("torque")))
            FR.append(bool(r.get("fresh")))
            Q.append([to_model(n, k) for n, k in zip(names, r["pos_tick"])])
            G.append([to_model(n, gt[str(i + 1)]) for i, n in enumerate(names)] if gt else [np.nan] * 14)
            DQ.append([v * VEL * SIGN[n] for v, n in zip(r.get("vel_tick") or [0] * 14, names)])
            CUR.append(r.get("cur_ma") or [np.nan] * 14)
            V.append(dv / 10 if dv else (sv if sv else np.nan))
            KP.append([float(kp[n]) for n in names] if isinstance(kp, dict) else [float(kp) if kp else np.nan] * 14)
        print(f"export: {os.path.basename(p)} {len(T)} ticks so far", flush=True)
    o = np.argsort(np.array(T))
    A = lambda x, dt=np.float32: np.array(x, dtype=dt)[o]  # noqa: E731
    T, LOG, MODE, TQ, FR = A(T, np.float64), A(LOG, np.int16), A(MODE, np.int8), A(TQ, bool), A(FR, bool)
    Q, G, DQ, CUR, V, KP = A(Q), A(G), A(DQ), A(CUR), A(V), A(KP)
    H = 5
    dt = np.diff(T)
    okstep = np.r_[(dt > 0.005) & (dt < 0.03) & (LOG[1:] == LOG[:-1]), False]  # i -> i+1 consecutive
    good = TQ & FR & np.isfinite(G).all(1) & np.isfinite(V)
    ok = good.copy()
    for j in range(1, H):
        ok[j:] &= good[:-j] & okstep[:-j]
    ok[:H - 1] = False
    ok &= okstep & np.r_[FR[1:], False]
    idx = np.nonzero(ok)[0].astype(np.int64)
    out = os.path.join(W, "action-replay-20261122", "actuator_data.npz")
    readme = ("Per-tick robot servo data for a learned actuator model (Hwangbo et al. 2019). Arrays are per tick in time "
              "order; columns of q/goal/dq/cur_ma/kp follow `names` (servo IDs 1..14). q and goal are model rad from raw "
              "ticks with base offsets (the physical joint; zero shift already inside the ticks), dq rad/s from vel_tick, "
              "cur_ma mA, supply_v the battery guard's V (servo_v when missing), kp the P gain in force. hist_index i: "
              f"ticks i-{H - 1}..i+1 are consecutive (5-30 ms apart, same log), torque on, fresh reads, goal written; a "
              f"sample for joint j is X = stack([goal-q, dq, cur_ma, supply_v] for ticks i-{H - 1}..i), target q[i+1, j] "
              "(goal at tick i is what the servo held until the read at i+1; dt = t[i+1]-t[i]). mode_names maps mode ids; "
              "log_files maps log ids.")
    np.savez_compressed(out, t=T, log=LOG, mode=MODE, torque=TQ, fresh=FR, q=Q, goal=G, dq=DQ, cur_ma=CUR, supply_v=V,
                        kp=KP, hist_index=idx, hist_len=np.int8(H), names=np.array(names),
                        mode_names=np.array(sorted(modes, key=modes.get)), log_files=np.array([os.path.basename(f) for f in files]),
                        readme=np.array(readme))
    inv = {v: k for k, v in modes.items()}
    lines = [f"actuator_data.npz: {len(T)} ticks from {len(files)} logs, {len(idx)} usable samples per joint "
             f"({len(idx) * 0.02 / 3600:.2f} h at 50 Hz) with a {H}-tick history and next-tick q"]
    for mi in np.unique(MODE[idx]):
        n_ = int((MODE[idx] == mi).sum())
        lines.append(f"  mode {inv[mi]}: {n_} samples ({n_ * 0.02 / 3600:.2f} h)")
    is650 = np.array(["app11" in os.path.basename(files[l]) and "app1122" not in os.path.basename(files[l]) for l in LOG[idx]])
    lines.append(f"  650 mAh logs (11-04..11-17): {int(is650.sum())} samples; 3000 mAh (11-22): {int((~is650).sum())}")
    lines.append("  per joint: every joint has the same sample count (all 14 servos are read and written each tick); "
                 "samples where the joint moved (|dq| > 0.1 rad/s): "
                 + ", ".join(f"{n} {int((np.abs(DQ[idx, j]) > 0.1).sum())}" for j, n in enumerate(names)))
    txt = "\n".join(lines)
    print(txt)
    with open(os.path.join(W, "action-replay-20261122", "actuator_data_summary.txt"), "w") as f:
        f.write(txt + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    a = sp.add_parser("cut")
    a.add_argument("--groups", nargs="+", default=["C2", "C1", "ref650"])
    a = sp.add_parser("sim")
    a.add_argument("--groups", nargs="+", default=["C2", "C1"])
    a.add_argument("--params", default="", help="k=v,... over the fitted cell " + str(CELL))
    a.add_argument("--params-file", default=None, help="JSON with a params dict (results/fit_best.json)")
    a.add_argument("--imu-flat", action="store_true", help="IMU offset per group from imu_offset.json (flat-foot stands)")
    a.add_argument("--split", default=None, choices=("train", "test"))
    a.add_argument("--tag", required=True)
    a = sp.add_parser("imu")
    a.add_argument("--groups", nargs="+", default=["C2", "C1", "ref650"])
    a = sp.add_parser("fit")
    a.add_argument("--groups", nargs="+", default=["C2", "C1"])
    a.add_argument("--popsize", type=int, default=8)
    a.add_argument("--gens", type=int, default=25)
    a.add_argument("--workers", type=int, default=4)
    a = sp.add_parser("selftest")
    a.add_argument("--params", default="")
    a.add_argument("--n", type=int, default=10)
    sp.add_parser("summary")
    sp.add_parser("export")
    args = ap.parse_args()
    dict(cut=cut, imu=imu, sim=sim, selftest=selftest, fit=fit, summary=summary, export=export)[args.cmd](args)


if __name__ == "__main__":
    main()
