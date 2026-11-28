"""Rise replay (2026-11-27): the robot's logged servo goals of the official groundpick61 bends on the 650 mAh backpack
body (the 10 of 10 in bend-compare-20261124/bend_metrics.json, labels gp11xx) fed open loop into the sim on the
battery-20261104-w-20261124 body (839.78 g, the Q0 control body), through action-replay-20261122/action_replay.py's
Replayer (its loop, start-state reconstruction and comparison times are used unchanged; this file only selects the
windows, sets the Q0 conditions and reads extra signals through the Replayer's own per-tick `rec` hook).

Windows per bend: (a) from the first groundpick row (skill start) and (b) from the last row before the rise command
(the last fully bent frame), both to the hand-back plus 1.0 s of the walking policy's goals.
Conditions "q0" (q0_pick_replay.py through sim_suite.base_flags): floor and sole mu 1.0, BAM friction x1.25, supply 7.2 V,
elliptic cone, impratio 10, the model config's current limit; no ball or jaw actuator (groundpick61 ignores both).
The policy-loop-only flags (servo-read drops, sensor noise) do not act in an open-loop replay.
Start trunk attitude from the raw BNO085 quaternion with an IMU offset: "ff" = the offset that puts both soles flat at
the first frame's joint angles (static_gap.feet_flat_rot, as action_replay imu), "ref650" = the 650 mAh stands' median
(action-replay imu_offset.json), "cell" = the fitted cell's -2 / -1.

  python3 rise_replay.py cut       (MacBook: log slices -> windows/raw_<bend>.json.gz, json only, no sim)
  python3 rise_replay.py sim       (Mac mini, ~/.venvs/microduck-dyn: every window x start offset -> results/*.json)
  python3 rise_replay.py summary   (results -> summary.txt / summary.json)
"""
import argparse
import gzip
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W = os.path.normpath(os.path.join(HERE, "..", ".."))  # battery-walk-20261122
SIM_ROOT = os.path.normpath(os.path.join(W, "..", ".."))  # microduck-sim
AR_DIR = os.path.join(W, "action-replay-20261122")
MANIFEST_SRC = os.path.join(SIM_ROOT, "microduck_rl", "cmu", "model", "manifests", "battery-20261104-w-20261124.json")
MANIFEST_COPY = os.path.join(HERE, "manifests", "battery-20261104-w-20261124")  # .json appended by the Replayer
KEEP = ("t", "loop_ms", "read_ms", "fresh", "pos_tick", "vel_tick", "cur_ma", "goal_tick", "kp", "servo_v", "battery_dv",
        "quat", "gyro", "imu_valid", "imu_age", "policy", "mode", "gp_phase", "cmd", "torque")
AFTER_S = 1.0
GROUPS = {"ankle": (0, 5), "knee": (1, 6), "hip_pitch": (2, 7)}
THR_J, THR_P = 0.05, 3.0  # rad RMS over the pair (action_replay THR joint), deg trunk pitch
COND_Q0 = dict(mu=1.0, fric=1.25, delay_ms=0.0, kp_scale=1.0, damparm=1.0, ank_r=0.0, ank_l=0.0, trunk_mass=1.0)
VOLT_Q0 = 7.2
STARTS = {"cell": (-2.0, -1.0)}  # "ff" per window, "ref650" from imu_offset.json


# ------------------------------------------------------------------ cut (MacBook)
def cut(args):
    bm = json.load(open(os.path.join(W, "bend-compare-20261124", "bend_metrics.json")))
    bends = [b for b in bm["bends"] if b["label"].startswith("gp11") and b["label"] != "gp1124pollen"]
    os.makedirs(os.path.join(HERE, "windows"), exist_ok=True)
    man = json.load(open(MANIFEST_SRC))
    man["visual_variant"] = "battery-20261104"  # as q0_pick_replay.flags_for: masses unchanged, the 650 mAh pack's looks
    os.makedirs(os.path.dirname(MANIFEST_COPY), exist_ok=True)
    json.dump(man, open(MANIFEST_COPY + ".json", "w"), indent=1)
    index = []
    by_log = {}
    for i, b in enumerate(bends):
        p = b["log"] if os.path.isabs(b["log"]) else os.path.join(W, b["log"])
        by_log.setdefault(p, []).append((i, b))
    for p, L in by_log.items():
        t0 = None
        keep = {i: [] for i, _ in L}
        with open(p, "rb") as f:
            for raw in f:
                try:
                    r = json.loads(raw)
                except ValueError:
                    continue
                if r.get("t") is None:
                    continue
                if t0 is None:
                    t0 = r["t"]
                rel = r["t"] - t0
                for i, b in L:
                    if b["t_cmd"] - 0.3 <= rel <= b["t_end"] + AFTER_S + 0.1:
                        keep[i].append({k: r.get(k) for k in KEEP} | {"rel": rel})
        for i, b in L:
            rows = keep[i]
            name = f"{b['label']}_{b['t_cmd']:.0f}"
            gp = [r for r in rows if r["mode"] == "groundpick"]
            rec = dict(name=name, label=b["label"], log=p, t_cmd=b["t_cmd"], t_end=b["t_end"],
                       t_rise=b["t_cmd"] + b["rise_cmd_s"], rise_cmd_s=b["rise_cmd_s"], hold_pitch_deg=b["hold_pitch_deg"],
                       pitch_1s_after_end=b["pitch_1s_after_end"], n_rows=len(rows), n_gp=len(gp), rows=rows)
            with gzip.open(os.path.join(HERE, "windows", f"raw_{name}.json.gz"), "wt") as f:
                json.dump(rec, f)
            index.append({k: v for k, v in rec.items() if k != "rows"})
            print(f"cut {name}: {len(rows)} rows, {len(gp)} groundpick, rise cmd at +{b['rise_cmd_s']} s, "
                  f"{os.path.basename(p)}", flush=True)
    json.dump(index, open(os.path.join(HERE, "windows", "index.json"), "w"), indent=1)


# ------------------------------------------------------------------ sim (Mac mini)
def pitch_of(q):
    import action_replay as AR
    return AR.pitch_roll(AR.grav_body(q))


def build_windows(raw, AR):
    names, to_model, *_ = AR.tick_to_model()
    rows = [r for r in raw["rows"] if r.get("pos_tick") and r.get("quat")]
    rel = np.array([r["rel"] for r in rows])
    gp = [k for k, r in enumerate(rows) if r["mode"] == "groundpick"]
    end_rel = rows[gp[-1]]["rel"] + AFTER_S

    def ok(k):
        r = rows[k]
        return r.get("fresh") and r.get("imu_valid") and r.get("goal_tick")
    ia = next(k for k in gp if ok(k) and k >= 1)
    ib = max(k for k in gp if ok(k) and rows[k]["rel"] < raw["t_rise"] - 1e-6)
    out = {}
    for tag, i0 in (("a", ia), ("b", ib)):
        i1 = int(np.searchsorted(rel, end_rel))
        sub = rows[i0:i1 + 1]
        prev = None
        for r in reversed(rows[:i0]):
            if r.get("goal_tick"):
                prev = r
                break
        prev = AR.row_rec(prev or rows[i0], names, to_model, None)
        R = []
        for r in sub:
            x = AR.row_rec(r, names, to_model, R[-1]["g"] if R else prev["g"])
            x.update(rel=r["rel"], mode=r["mode"], gp=r.get("gp_phase"))
            R.append(x)
        out[tag] = dict(id=f"{raw['name']}_{tag}", group="ref650", kind="bend", log=os.path.basename(raw["log"]),
                        t0=float(rows[i0]["t"]), split="all", goal_prev=prev["g"], kp_prev=prev["kp"], rows=R,
                        rel0=rows[i0]["rel"], t_rise=raw["t_rise"], t_end_gp=rows[gp[-1]]["rel"])
    # h: control - window b with every goal frozen at the last bent frame's goal (the pose the robot held; on the robot
    # the hold lasted 0.9 to 85 s): does the sim body stay in that pose? (comparisons against the robot are meaningless
    # after the rise command; only the sim's own trunk pitch and support are read)
    b = out["b"]
    g0, kp0 = b["rows"][0]["g"], b["rows"][0]["kp"]
    out["h"] = dict(b, id=f"{raw['name']}_h", goal_prev=g0, kp_prev=kp0,
                    rows=[dict(r, g=g0, kp=kp0) for r in b["rows"]])
    return out


class Probe(list):
    """Replayer.replay's `rec` hook: called once per robot row at that row's state sample time; reads the sim."""

    def __init__(self, rp, act_state):
        super().__init__()
        self.rp, self.act_state = rp, act_state
        self.trace = []
        m = rp.m
        self.foot = set().union(*rp.foot_geoms)
        self.kt = float(rp.bam.actuator.model.kt.value)

    def append(self, x):
        rp, m, d, mj = self.rp, self.rp.m, self.rp.d, self.rp.mj
        qs = (d.qpos[rp.qa])[rp.idx]
        tau = d.actuator_force[rp.idx] if m.nu == len(rp.names) else np.full(len(rp.idx), np.nan)
        on = self.act_state.get("on")
        on = np.asarray(on)[rp.idx] if on is not None else np.zeros(len(rp.idx), bool)
        tq = rp.c.q_target[rp.idx] if hasattr(rp.c, "q_target") else np.full(len(rp.idx), np.nan)
        com = d.subtree_com[rp.trunk].copy()
        R = d.xmat[rp.trunk].reshape(3, 3)
        h = np.array([R[0, 0], R[1, 0], 0.0])
        h /= max(np.linalg.norm(h), 1e-9)
        xs, other = [], {}
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if rp.floor not in (g1, g2):
                continue
            g = g2 if g1 == rp.floor else g1
            if g in self.foot:
                xs.append(float((c.pos - com) @ h))
            else:
                f6 = np.zeros(6)
                mj.mj_contactForce(m, d, i, f6)
                nm = m.geom(g).name or f"g{g}@{m.body(int(m.geom_bodyid[g])).name}"
                other[nm] = max(other.get(nm, 0.0), float(f6[0]))
        ps, rs = pitch_of(d.qpos[3:7])
        # sole heel and toe heights over the floor (mm): rearmost / foremost sole point along the heading, per foot
        heel_toe = []
        for P in rp.B.sole_points(m, d):
            s = (P[:, :2] - com[:2]) @ h[:2]
            heel_toe.append([round(1000 * float(P[np.argmin(s), 2]), 2), round(1000 * float(P[np.argmax(s), 2]), 2),
                             round(-1000 * float(s.min()), 1)])
        self.trace.append(dict(t=x["t"], ts=float(d.time), q=qs.tolist(), tgt=tq.tolist(), tau=tau.tolist(),
                               clamp=on.astype(int).tolist(), pitch=ps, roll=rs,
                               rear=(min(xs) if xs else None), front=(max(xs) if xs else None), nfc=len(xs),
                               other=other, com_z=float(com[2]), trunk_z=float(d.xpos[rp.trunk][2]), heel_toe=heel_toe))


def run_one(rp, AR, w, P, act_state):
    probe = Probe(rp, act_state)
    cap = {}

    def grab(w_, o, fell):
        cap.update(o=o, fell=fell)
        return {}
    AR.metrics = grab
    rp.replay(w, P, rec=probe)
    return cap["o"], cap["fell"], probe.trace


def analyse(w, o, fell, trace, P, AR):
    """Per-run numbers: first divergence, pitch error sign, sim fall, rise-onset lag and saturation (robot vs sim)."""
    R = w["rows"]
    S = AR.q_pr(P["imu_pitch"], P["imu_roll"])
    MF, IM = AR.tick_to_model()[5], AR.tick_to_model()[4]
    rob = {r["t"]: r for r in R}
    T0 = R[0]["t"] - (R[0]["lm"] - 0.5 * R[0]["rm"]) / 1000.0
    tr = [x for x in trace if x["t"] in rob]
    tt = np.array([x["t"] - R[0]["t"] for x in tr])  # s from the window's first row
    rel = np.array([rob[x["t"]]["rel"] for x in tr])
    q_s = np.array([x["q"] for x in tr])
    q_r = np.array([rob[x["t"]]["q"] for x in tr])
    g_r = np.array([rob[x["t"]]["g"] for x in tr])
    ok = np.array([bool(rob[x["t"]]["f"] and rob[x["t"]]["iv"]) for x in tr])
    p_s = np.array([x["pitch"] for x in tr])
    p_r = np.array([AR.pitch_roll(AR.grav_body(AR.qmul(AR.qmul(AR.qmul(rob[x["t"]]["quat"], MF), IM), AR.qconj(S))))[0]
                    if rob[x["t"]]["quat"] else np.nan for x in tr])
    err = q_s - q_r
    res = dict(id=w["id"], start_rel=round(w["rel0"], 3), t_rise_rel=round(w["t_rise"] - w["rel0"], 3),
               t_end_rel=round(w["t_end_gp"] - w["rel0"], 3), n=len(tr), blew_up=fell, imu=[P["imu_pitch"], P["imu_roll"]])
    first = {}
    for g, ix in GROUPS.items():
        x = np.sqrt(np.mean(err[:, list(ix)] ** 2, axis=1))
        hit = np.nonzero(ok & (x > THR_J))[0]
        first[g] = float(tt[hit[0]]) if len(hit) else None
    pe = p_s - p_r
    hit = np.nonzero(ok & (np.abs(pe) > THR_P))[0]
    first["trunk_pitch"] = float(tt[hit[0]]) if len(hit) else None
    res["first"] = first
    cand = {k: v for k, v in first.items() if v is not None}
    res["first_channel"] = min(cand, key=cand.get) if cand else None
    res["first_t"] = cand[res["first_channel"]] if cand else None
    if hit.size:
        k = hit[0]
        sel = (tt >= tt[k]) & (tt <= tt[k] + 0.3)
        res["pitch_err_at_cross"] = round(float(pe[k]), 2)
        res["pitch_err_0.3s_after_cross"] = round(float(np.nanmean(pe[sel])), 2)
    for h in (0.1, 0.3, 0.6, 1.0, 2.0):
        sel = np.abs(tt - h) < 0.05
        if sel.any():
            res[f"pitch_err_{h}"] = round(float(np.nanmean(pe[sel])), 2)
            res[f"joint_err_{h}"] = {g: round(math.degrees(float(np.sqrt(np.mean(err[sel][:, list(ix)] ** 2)))), 2)
                                     for g, ix in GROUPS.items()}
    # sim fall (tilt of the sim trunk over 60 deg, the Q0 fall line), direction by sim pitch sign (+ = nose down)
    tilt = np.array([math.degrees(math.acos(min(1.0, math.cos(math.radians(x["pitch"])) * math.cos(math.radians(x["roll"])))))
                     for x in tr])
    fallk = np.nonzero(tilt > 60.0)[0]
    res["sim_fall_t"] = float(tt[fallk[0]]) if len(fallk) else None
    res["sim_fall_dir"] = None if not len(fallk) else ("backward" if p_s[fallk[0]] < 0 else "forward") \
        if abs(tr[fallk[0]]["pitch"]) >= abs(tr[fallk[0]]["roll"]) else "side"
    res["sim_fall_phase"] = None if not len(fallk) else (
        "hold" if rel[fallk[0]] < w["t_rise"] else ("rise" if rel[fallk[0]] <= w["t_end_gp"] else "after_handback"))
    res["robot_pitch_min_max"] = [round(float(np.nanmin(p_r)), 1), round(float(np.nanmax(p_r)), 1)]
    res["sim_pitch_min"] = round(float(np.nanmin(p_s)), 1)
    # state at the rise command (for window a: what the hold left behind)
    kr = int(np.argmin(np.abs(rel - w["t_rise"])))
    res["at_rise"] = dict(t=round(float(tt[kr]), 2), pitch_robot=round(float(p_r[kr]), 2), pitch_sim=round(float(p_s[kr]), 2),
                          joint_err_deg={g: [round(math.degrees(float(err[kr, i])), 2) for i in ix] for g, ix in GROUPS.items()},
                          com_rear_mm=None if tr[kr]["rear"] is None else round(-1000 * tr[kr]["rear"], 1),
                          com_front_mm=None if tr[kr]["front"] is None else round(1000 * tr[kr]["front"], 1),
                          floor_contacts_other=tr[kr]["other"])
    # rise: first 0.6 s after the rise command; lag = goal - measured (rad), robot and sim; saturation
    sel = (rel >= w["t_rise"]) & (rel <= w["t_rise"] + 0.6) & ok
    cur = np.array([rob[x["t"]]["cur"] or [np.nan] * 14 for x in tr], float)
    tau = np.array([x["tau"] for x in tr], float)
    clamp = np.array([x["clamp"] for x in tr], float)
    kt = None
    rise = {}
    for g, ix in GROUPS.items():
        ix = list(ix)
        lag_r = (g_r - q_r)[sel][:, ix]
        lag_s = (g_r - q_s)[sel][:, ix]
        rise[g] = dict(lag_robot_med_deg=round(math.degrees(float(np.median(np.abs(lag_r)))), 2) if sel.any() else None,
                       lag_sim_med_deg=round(math.degrees(float(np.median(np.abs(lag_s)))), 2) if sel.any() else None,
                       lag_robot_max_deg=round(math.degrees(float(np.max(np.abs(lag_r)))), 2) if sel.any() else None,
                       lag_sim_max_deg=round(math.degrees(float(np.max(np.abs(lag_s)))), 2) if sel.any() else None,
                       cur_robot_max_ma=round(float(np.nanmax(np.abs(cur[sel][:, ix]))), 0) if sel.any() else None,
                       cur_robot_share_over_1300=round(float(np.nanmean(np.abs(cur[sel][:, ix]) > 1300)), 3) if sel.any() else None,
                       tau_sim_max_nm=round(float(np.nanmax(np.abs(tau[sel][:, ix]))), 3) if sel.any() else None,
                       clamp_sim_share=round(float(np.mean(clamp[sel][:, ix])), 3) if sel.any() else None)
    res["rise_0.6s"] = rise
    # support: sim COM relative to the rearmost foot contact over the rise (mm, + = COM ahead of the rearmost contact)
    rs = [(tt[k], tr[k]["rear"]) for k in range(len(tr)) if rel[k] >= w["t_rise"] and rel[k] <= w["t_end_gp"]]
    margins = [-1000 * r for _, r in rs if r is not None]
    res["rise_com_ahead_of_rear_contact_mm_min"] = round(float(min(margins)), 1) if margins else None
    back = [t_ for t_, r in rs if r is not None and r > 0]
    res["rise_first_com_behind_rear_contact_t"] = float(back[0]) if back else None
    nofoot = [t_ for (t_, _), k in zip(rs, [k for k in range(len(tr)) if rel[k] >= w["t_rise"] and rel[k] <= w["t_end_gp"]])
              if tr[k]["nfc"] == 0]
    res["rise_first_no_foot_contact_t"] = float(nofoot[0]) if nofoot else None
    oth = {}
    for k, x in enumerate(tr):
        for nm, f in x["other"].items():
            if f > 0.2 and nm not in oth:
                oth[nm] = dict(t=round(float(tt[k]), 2), phase="hold" if rel[k] < w["t_rise"] else
                               ("rise" if rel[k] <= w["t_end_gp"] else "after"), n=round(f, 2))
    res["sim_other_floor_contacts"] = oth
    res["robot_cur_ma_max_rise"] = None
    return res, dict(tt=tt.tolist(), rel=rel.tolist(), p_s=p_s.tolist(), p_r=p_r.tolist(), err=err.tolist(),
                     rear=[x["rear"] for x in tr], other=[x["other"] for x in tr], clamp=clamp.tolist(),
                     heel_toe=[x.get("heel_toe") for x in tr],
                     tau=tau.tolist(), cur=cur.tolist(), lag_r=(g_r - q_r).tolist())


def sim(args):
    sys.path.insert(0, AR_DIR)
    import action_replay as AR
    import mujoco
    offs = AR.imu_offsets()
    starts = dict(STARTS, ref650=(offs["ref650"]["imu_pitch"], offs["ref650"]["imu_roll"]))
    rp = AR.Replayer(MANIFEST_COPY)
    rp.m.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    rp.m.opt.impratio = 10.0
    act = rp.bam.actuator
    act_state = {}
    orig_cc = act.compute_control

    def counted(q_target, q, dq, dt):  # as brain_sim_check's counted_control: where the current limiter binds
        if getattr(act, "max_current", None) is not None:
            raw_ = (np.asarray(q_target) - np.asarray(q)) * np.asarray(act.kp) * act.error_gain
            cen = act.model.kt.value * np.asarray(dq) / act.vin
            span = act.model.R.value * act.max_current / act.vin
            lim = np.clip(raw_, cen - span, cen + span)
            act_state["on"] = np.broadcast_to((np.abs(lim - raw_) > 1e-12) & (np.abs(lim) <= act.max_pwm),
                                              (len(rp.names),)).copy()
        return orig_cc(q_target, q, dq, dt)
    act.compute_control = counted
    names = AR.tick_to_model()[0]
    os.makedirs(os.path.join(HERE, "results" + args.tag), exist_ok=True)
    idx = json.load(open(os.path.join(HERE, "windows", "index.json")))
    meta = dict(manifest=MANIFEST_COPY + ".json", cond=COND_Q0, volt=VOLT_Q0, cone="elliptic", impratio=10.0,
                current_limit=getattr(act, "max_current", None), names=names, starts=starts,
                kt=float(act.model.kt.value))
    json.dump(meta, open(os.path.join(HERE, "results", "meta.json"), "w"), indent=1)
    t_all = time.time()
    for b in idx:
        with gzip.open(os.path.join(HERE, "windows", f"raw_{b['name']}.json.gz"), "rt") as f:
            raw = json.load(f)
        wins = build_windows(raw, AR)
        for tag, w in wins.items():
            if args.windows and tag not in args.windows.split(","):
                continue
            if not args.vlog:
                for r in w["rows"]:
                    r["v"] = VOLT_Q0
            # feet-flat offset at the first frame
            import mujoco as mj
            from scipy.optimize import least_squares
            r0 = w["rows"][0]
            sb = AR.qmul(AR.qmul(r0["quat"], rp.wb.MOUNT_FIX), rp.wb.IMU_MOUNT_QUAT)
            a = np.zeros(14)
            a[rp.idx] = r0["q"]
            Rt = rp.B.feet_flat_rot(rp.m, rp.d, rp.names, dict(zip(rp.names, a)))
            qt = np.zeros(4)
            mj.mju_mat2Quat(qt, Rt.ravel())
            gs, gt = AR.grav_body(sb), AR.grav_body(qt)
            ff = least_squares(lambda x: AR.qrot(AR.qconj(AR.q_pr(*x)), gt) - gs, [0.0, 0.0]).x
            for sname, (ip, ir) in list(starts.items()) + [("ff", (float(ff[0]), float(ff[1])))]:
                if args.starts and sname not in args.starts.split(","):
                    continue
                P = dict(COND_Q0, imu_pitch=ip, imu_roll=ir)
                for kv in filter(None, args.params.split(",")):
                    k_, v_ = kv.split("=")
                    P[k_] = float(v_)
                t0 = time.time()
                o, fell, trace = run_one(rp, AR, w, P, act_state)
                res, tr = analyse(w, o, fell, trace, P, AR)
                res.update(start=sname, window=tag, bend=b["name"], wall_s=round(time.time() - t0, 1))
                with open(os.path.join(HERE, "results" + args.tag, f"{w['id']}_{sname}.json"), "w") as f:
                    json.dump(dict(res=res, trace=tr), f)
                print(json.dumps(dict(id=w["id"], start=sname, first=res["first_channel"], t=res["first_t"],
                                      pe03=res.get("pitch_err_0.3"), fall=res["sim_fall_t"], fdir=res["sim_fall_dir"],
                                      fphase=res["sim_fall_phase"], wall=res["wall_s"])), flush=True)
    print(f"sim done in {time.time() - t_all:.0f} s", flush=True)


# ------------------------------------------------------------------ summary
def summary(args):
    import glob
    R = [json.load(open(p))["res"] for p in sorted(glob.glob(os.path.join(HERE, "results", "gp*.json")))]
    out = []
    pr = out.append
    med = lambda v: (float(np.median([x for x in v if x is not None])) if any(x is not None for x in v) else None)  # noqa
    pr("Rise replay: official groundpick61 bends (650 mAh body, robot 10 of 10) open loop on battery-20261104-w-20261124, "
       "Q0 conditions; times in s from the window start; pitch error = sim - robot, + = sim more nose-down")
    lab = dict(a="skill start", b="last bent frame", h="last bent frame, goals frozen (hold control)")
    for tag in ("a", "b", "h"):
        for st in ("ff", "ref650", "cell"):
            S = [r for r in R if r["window"] == tag and r["start"] == st]
            if not S:
                continue
            pr(f"\n== window {tag} ({lab[tag]}), start offset {st}: {len(S)} bends")
            for r in S:
                ri = r["rise_0.6s"]
                pr(f"  {r['bend']:16s} first {str(r['first_channel']):11s} at {r['first_t']}; firsts {r['first']}; "
                   f"pitch err 0.3/1.0 s {r.get('pitch_err_0.3')}/{r.get('pitch_err_1.0')}, at cross {r.get('pitch_err_at_cross')}; "
                   f"rise cmd at {r['t_rise_rel']}, hand-back {r['t_end_rel']}; sim fall {r['sim_fall_t']} {r['sim_fall_dir']} "
                   f"({r['sim_fall_phase']}); at rise: pitch robot {r['at_rise']['pitch_robot']} sim {r['at_rise']['pitch_sim']}, "
                   f"COM ahead of rear contact {r['at_rise']['com_rear_mm']} mm; rise COM margin min "
                   f"{r['rise_com_ahead_of_rear_contact_mm_min']} mm, first behind {r['rise_first_com_behind_rear_contact_t']}; "
                   f"other floor contacts {list(r['sim_other_floor_contacts'])}")
                pr("     rise 0.6 s lag med robot/sim deg: " + ", ".join(
                    f"{g} {v['lag_robot_med_deg']}/{v['lag_sim_med_deg']} (max {v['lag_robot_max_deg']}/{v['lag_sim_max_deg']})"
                    for g, v in ri.items()) + "; robot |cur| max mA / share>1300: " + ", ".join(
                    f"{g} {v['cur_robot_max_ma']}/{v['cur_robot_share_over_1300']}" for g, v in ri.items())
                    + "; sim |tau| max N m / limiter share: " + ", ".join(
                    f"{g} {v['tau_sim_max_nm']}/{v['clamp_sim_share']}" for g, v in ri.items()))
            chans = {}
            for r in S:
                chans[r["first_channel"]] = chans.get(r["first_channel"], 0) + 1
            falls = [r for r in S if r["sim_fall_t"] is not None]
            pr(f"  MEDIANS: first divergence t {med([r['first_t'] for r in S])} s, channel counts {chans}; per channel first t "
               + ", ".join(f"{c} {med([r['first'][c] for r in S])}" for c in ("ankle", "knee", "hip_pitch", "trunk_pitch"))
               + f"; pitch err 0.3 s {med([r.get('pitch_err_0.3') for r in S])}, 1.0 s {med([r.get('pitch_err_1.0') for r in S])}, "
               f"at cross {med([r.get('pitch_err_at_cross') for r in S])}; sim falls {len(falls)}/{len(S)} "
               "(" + ", ".join("%s@%.2f %s" % (r["sim_fall_dir"], r["sim_fall_t"], r["sim_fall_phase"]) for r in falls) + "); "
               f"median fall t after rise cmd {med([r['sim_fall_t'] - r['t_rise_rel'] for r in falls])}")
            for g in GROUPS:
                pr(f"    {g}: rise lag med robot {med([r['rise_0.6s'][g]['lag_robot_med_deg'] for r in S])} sim "
                   f"{med([r['rise_0.6s'][g]['lag_sim_med_deg'] for r in S])} deg; max robot "
                   f"{med([r['rise_0.6s'][g]['lag_robot_max_deg'] for r in S])} sim {med([r['rise_0.6s'][g]['lag_sim_max_deg'] for r in S])}; "
                   f"robot |cur| max {med([r['rise_0.6s'][g]['cur_robot_max_ma'] for r in S])} mA (share>1300 "
                   f"{med([r['rise_0.6s'][g]['cur_robot_share_over_1300'] for r in S])}); sim |tau| max "
                   f"{med([r['rise_0.6s'][g]['tau_sim_max_nm'] for r in S])} N m, limiter share {med([r['rise_0.6s'][g]['clamp_sim_share'] for r in S])}")
    txt = "\n".join(out)
    print(txt)
    open(os.path.join(HERE, "summary.txt"), "w").write(txt + "\n")
    json.dump(R, open(os.path.join(HERE, "summary.json"), "w"), indent=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=("cut", "sim", "summary"))
    ap.add_argument("--windows", default="", help="sim: comma list of window tags to run (a, b, h); default all")
    ap.add_argument("--starts", default="", help="sim: comma list of start offsets (ff, ref650, cell); default all")
    ap.add_argument("--params", default="", help="sim: k=v,... over the Q0 conditions (fric, kp_scale, delay_ms, damparm, mu)")
    ap.add_argument("--vlog", action="store_true", help="sim: the logged supply (Replayer default) instead of Q0's 7.2 V")
    ap.add_argument("--tag", default="", help="sim: results folder suffix (results<TAG>/) for sensitivity runs")
    a = ap.parse_args()
    dict(cut=cut, sim=sim, summary=summary)[a.cmd](a)


if __name__ == "__main__":
    main()
