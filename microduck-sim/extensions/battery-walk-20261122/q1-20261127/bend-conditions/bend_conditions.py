"""Bend conditions (2026-11-27): the robot's sensor, read and timing conditions inside the 10 groundpick61 bends
(q0-20261127/rise-replay/windows/raw_gp11*.json.gz, robot 10 of 10), per phase (descent, hold, rise), against what the
Q1 pick replay injects (noisy_check.py + brain_sim_check.py with sim_suite.base_flags):
  gyro    per axis sd = hypot(0.02, 0.35 x rms true leg joint speed)   (noisy_check, SENSOR_NOISE)
  gravity none injected (Brain gravity from the sim quaternion)        (training robot_conditions: uniform +-0.02)
  joint vel sd = hypot(0.02, 0.26 x rms leg speed)
  servo drop 0.036 per tick (Bernoulli); sensor delay 1 tick (joints and IMU), imu_age 0.024 s constant;
  action delay 1 tick; fixed 20 ms tick.
Robot leg speed = central position difference of the 10 leg servos (true-speed proxy, as the replay uses the true
speed). High-frequency part = sample minus the centred 5-sample mean, divided by sqrt(1 - 1/5) (white-noise sd
equivalent); also tick-to-tick diff / sqrt(2) (the estimator the 0.35 was fitted with). Rows used need 5 consecutive
fresh, IMU-valid rows. Log analysis only; no sim.

  ~/.venvs/microduck-walk/bin/python bend_conditions.py
"""
import glob
import gzip
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
Q1 = os.path.dirname(HERE)
W = os.path.dirname(Q1)
RR = os.path.join(W, "q0-20261127", "rise-replay")
MAC = os.path.normpath(os.path.join(W, "..", "..", "microduck_rl", "cmu", "mac"))
sys.path.insert(0, MAC)
import walk_brain as wb  # noqa: E402

NAMES = wb.NAMES
LEGS = list(range(10))
GROUPS = {"ankle": (0, 5), "knee": (1, 6), "hip_pitch": (2, 7)}
BINS = [0.0, 0.05, 0.15, 0.3, 0.6, 1.2, 99.0]
REP = dict(gyro_floor=0.02, gyro_k=0.35, vel_floor=0.02, vel_k=0.26, drop=0.036, imu_age=0.024, tick=0.020,
           action_delay_ticks=1, sensor_delay_ticks=1, gravity_sd=0.0, gravity_sd_training=0.02 / math.sqrt(3))
C5 = math.sqrt(1 - 1 / 5)


def qrot_conj(q, v):
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return R.T @ np.asarray(v)


def phase_of(r, t_rise):
    if r["mode"] != "groundpick":
        return None
    if r["rel"] >= t_rise - 1e-6:
        return "rise"
    gp = r.get("gp_phase")
    if gp is None or gp < 0.329:
        return "descent"
    return "hold"


def load(path):
    with gzip.open(path, "rt") as f:
        raw = json.load(f)
    rows = [r for r in raw["rows"] if r.get("pos_tick") and r.get("t") is not None]
    return raw, rows


def per_bend(raw, rows):
    n = len(rows)
    t = np.array([r["t"] for r in rows])
    q = np.array([[wb.to_model(nm, k) for nm, k in zip(NAMES, r["pos_tick"])] for r in rows])
    vel = np.array([[(r["vel_tick"][i] or 0) * wb.VEL_UNIT * wb.SIGN[nm] for i, nm in enumerate(NAMES)]
                    if r.get("vel_tick") else [np.nan] * 14 for r in rows])
    goal = np.array([[wb.to_model(nm, r["goal_tick"][str(i + 1)]) for i, nm in enumerate(NAMES)]
                     if r.get("goal_tick") else [np.nan] * 14 for r in rows])
    fresh = np.array([bool(r.get("fresh")) for r in rows])
    iv = np.array([bool(r.get("imu_valid")) for r in rows])
    gyro = np.array([r["gyro"] if r.get("gyro") else [np.nan] * 3 for r in rows], float)
    grav = np.array([qrot_conj(r["quat"], [0, 0, -1.0]) if r.get("quat") else [np.nan] * 3 for r in rows])
    age = np.array([r.get("imu_age") if r.get("imu_age") is not None else np.nan for r in rows], float)
    ph = [phase_of(r, raw["t_rise"]) for r in rows]
    # leg speed: central position difference over fresh neighbours
    sp = np.full(n, np.nan)
    dqd = np.full((n, 14), np.nan)
    for k in range(1, n - 1):
        if fresh[k - 1] and fresh[k + 1] and fresh[k]:
            d = (q[k + 1] - q[k - 1]) / (t[k + 1] - t[k - 1])
            dqd[k] = d
            sp[k] = float(np.sqrt(np.mean(d[LEGS] ** 2)))
    ok5 = np.zeros(n, bool)
    gres = np.full(n, np.nan)
    grres = np.full(n, np.nan)
    gdiff = np.full(n, np.nan)
    for k in range(2, n - 2):
        s = slice(k - 2, k + 3)
        if fresh[s].all() and iv[s].all() and np.isfinite(gyro[s]).all():
            ok5[k] = True
            gres[k] = float(np.sqrt(np.mean((gyro[k] - gyro[s].mean(0)) ** 2))) / C5
            grres[k] = float(np.sqrt(np.mean((grav[k] - grav[s].mean(0)) ** 2))) / C5
            gdiff[k] = float(np.sqrt(np.mean((gyro[k + 1] - gyro[k]) ** 2))) / math.sqrt(2)
    vres = np.sqrt(np.nanmean((vel[:, LEGS] - dqd[:, LEGS]) ** 2, axis=1))
    # repeated readings
    rep_pos = np.array([k > 0 and fresh[k] and rows[k]["pos_tick"] == rows[k - 1]["pos_tick"] for k in range(n)])
    rep_gyro = np.array([k > 0 and rows[k].get("gyro") == rows[k - 1].get("gyro") for k in range(n)])
    rep_quat = np.array([k > 0 and rows[k].get("quat") == rows[k - 1].get("quat") for k in range(n)])
    dt = np.r_[np.nan, np.diff(t)]
    # rise onset: per leg joint of GROUPS, first row after the rise command where goal and position have moved 0.03 rad
    kr = int(np.argmax(np.array([r["rel"] for r in rows]) >= raw["t_rise"] - 1e-6))
    onset = {}
    for g, ix in GROUPS.items():
        L = []
        for i in ix:
            g0, q0 = goal[kr - 1, i], q[kr - 1, i]
            kg = next((k for k in range(kr - 1, n) if abs(goal[k, i] - g0) > 0.03), None)
            if kg is None:
                continue
            sgn = math.copysign(1, goal[kg, i] - g0)
            kq = next((k for k in range(kg, n) if fresh[k] and sgn * (q[k, i] - q0) > 0.03), None)
            if kq is not None:
                L.append(float(t[kq] - t[kg]))
        onset[g] = L
    return dict(ph=ph, sp=sp, gres=gres, grres=grres, gdiff=gdiff, vres=vres, fresh=fresh, iv=iv, age=age,
                rep_pos=rep_pos, rep_gyro=rep_gyro, rep_quat=rep_quat, dt=dt, onset=onset, ok5=ok5,
                moving=sp > 0.05)


def sim_onset():
    """Open-loop rise replay (Q0 conditions, Replayer, no sensor noise): the same onset measure on the sim joints of
    window b (start ff), from results/<bend>_b_ff.json traces (q_sim = q_robot + err; goal = lag_r + q_robot)."""
    out = {g: [] for g in GROUPS}
    for p in sorted(glob.glob(os.path.join(RR, "results", "gp11*_b_ff.json"))):
        tr = json.load(open(p))["trace"]
        res = json.load(open(p))["res"]
        tt = np.array(tr["tt"])
        err, lag = np.array(tr["err"]), np.array(tr["lag_r"])
        kr = int(np.argmax(tt >= res["t_rise_rel"] - 1e-6))
        # in robot-relative terms: goal - q_sim = lag - err; q_sim - q_sim0 needs q_robot; use robot rows via lag:
        # q_robot = goal - lag, but goal is unknown here -> use (q_sim - goal) change: onset when goal moved 0.03 and
        # q_sim moved 0.03; goal(k) - goal(kr-1) is read from the raw window below
        bend = os.path.basename(p).replace("_b_ff.json", "")
        raw, rows = load(os.path.join(RR, "windows", f"raw_{bend}.json.gz"))
        relr = np.array([r["rel"] for r in rows])
        rel = np.array(tr["rel"])
        m = [int(np.argmin(np.abs(relr - x))) for x in rel]
        goal = np.array([[wb.to_model(nm, rows[k]["goal_tick"][str(i + 1)]) if rows[k].get("goal_tick") else np.nan
                          for i, nm in enumerate(NAMES)] for k in m])
        qr = goal - lag
        qs = qr + err
        for g, ix in GROUPS.items():
            for i in ix:
                g0, q0 = goal[kr - 1, i], qs[kr - 1, i]
                kg = next((k for k in range(kr - 1, len(tt)) if abs(goal[k, i] - g0) > 0.03), None)
                if kg is None:
                    continue
                sgn = math.copysign(1, goal[kg, i] - g0)
                kq = next((k for k in range(kg, len(tt)) if sgn * (qs[k, i] - q0) > 0.03), None)
                if kq is not None:
                    out[g].append(float(tt[kq] - tt[kg]))
    return out


def main():
    paths = sorted(glob.glob(os.path.join(RR, "windows", "raw_gp11*.json.gz")))
    B = []
    for p in paths:
        raw, rows = load(p)
        B.append((raw["name"], per_bend(raw, rows)))
    cat = lambda key, sel: np.concatenate([b[key][sel(b)] for _, b in B])  # noqa: E731
    lines, J = [], dict(bends=[n for n, _ in B], replay=REP, phases={})
    pr = lines.append
    pr(f"Bend conditions: {len(B)} robot groundpick61 bends ({', '.join(n for n, _ in B)}); replay = Q1 pick judge flags")
    for phase in ("descent", "hold", "rise", "all"):
        sel = (lambda b: np.array([x is not None for x in b["ph"]])) if phase == "all" else \
            (lambda b, ph=phase: np.array([x == ph for x in b["ph"]]))
        sp, gr, grr, gd, vr = (cat(k, sel) for k in ("sp", "gres", "grres", "gdiff", "vres"))
        fresh, iv, age = cat("fresh", sel), cat("iv", sel), cat("age", sel)
        rp, rg, rq, dt = cat("rep_pos", sel), cat("rep_gyro", sel), cat("rep_quat", sel), cat("dt", sel)
        mv = cat("moving", sel)
        P = dict(n_ticks=int(len(fresh)))
        pr(f"\n== {phase}: {len(fresh)} ticks, leg rms speed median {np.nanmedian(sp):.3f} p90 {np.nanpercentile(sp, 90):.3f} rad/s")
        P["bins"] = []
        for lo, hi in zip(BINS[:-1], BINS[1:]):
            m = (sp >= lo) & (sp < hi) & np.isfinite(gr)
            if m.sum() < 15:
                continue
            s = float(np.median(sp[m]))
            rep = math.hypot(REP["gyro_floor"], REP["gyro_k"] * s)
            robot = float(np.sqrt(np.mean(gr[m] ** 2)))
            robot_d = float(np.sqrt(np.mean(gd[m] ** 2)))
            grav = float(np.sqrt(np.mean(grr[m] ** 2)))
            vrep = math.hypot(REP["vel_floor"], REP["vel_k"] * s)
            vrob = float(np.sqrt(np.nanmean(vr[m] ** 2)))
            P["bins"].append(dict(bin=[lo, hi], n=int(m.sum()), leg_speed_med=s, gyro_robot_sd=robot, gyro_robot_diff_sd=robot_d,
                                  gyro_replay_sd=rep, grav_robot_sd=grav, grav_replay_sd=0.0,
                                  grav_training_sd=REP["gravity_sd_training"], vel_robot_sd=vrob, vel_replay_sd=vrep))
            pr(f"  leg speed [{lo:.2f},{hi:.2f}) n {m.sum():4d} med {s:.3f}: gyro robot {robot:.4f} (diff-est {robot_d:.4f}) / "
               f"replay {rep:.4f} / ratio replay:robot {rep / robot:.2f}; gravity robot {grav:.4f} / replay 0 "
               f"(training {REP['gravity_sd_training']:.4f}); joint vel robot {vrob:.3f} / replay {vrep:.3f} / {vrep / vrob:.2f}")
        drop = float(np.mean(~fresh))
        rpm = float(np.sum(rp & mv) / max(1, np.sum(fresh & mv)))
        P.update(drop_robot=drop, repeat_pos_moving=rpm, imu_invalid=float(np.mean(~iv)),
                 imu_age_med=float(np.nanmedian(age)), imu_age_p95=float(np.nanpercentile(age, 95)),
                 gyro_repeat=float(np.mean(rg)), quat_repeat=float(np.mean(rq)),
                 dt_med=float(np.nanmedian(dt)), dt_sd=float(np.nanstd(dt)), dt_p95=float(np.nanpercentile(dt, 95)),
                 dt_max=float(np.nanmax(dt)))
        pr(f"  reads: servo read dropped {drop:.3f} / replay {REP['drop']} / ratio {REP['drop'] / max(drop, 1e-9):.2f}; "
           f"fresh but identical pos while legs move {rpm:.3f}; IMU invalid {np.mean(~iv):.3f}; gyro repeated {np.mean(rg):.3f}, "
           f"quat repeated {np.mean(rq):.3f}; imu_age med {P['imu_age_med'] * 1000:.1f} ms p95 {P['imu_age_p95'] * 1000:.1f} / replay "
           f"{REP['imu_age'] * 1000:.0f} ms constant")
        pr(f"  timing: tick med {P['dt_med'] * 1000:.1f} ms sd {P['dt_sd'] * 1000:.1f} p95 {P['dt_p95'] * 1000:.1f} max "
           f"{P['dt_max'] * 1000:.1f} / replay 20.0 sd 0")
        J["phases"][phase] = P
    so = sim_onset()
    pr("\n== rise onset (goal moved 0.03 rad -> joint moved 0.03 rad, same direction), median s over both sides and bends")
    J["onset"] = {}
    for g in GROUPS:
        r_ = [x for _, b in B for x in b["onset"][g]]
        s_ = so[g]
        J["onset"][g] = dict(robot=r_, sim_openloop=s_)
        pr(f"  {g}: robot {np.median(r_) * 1000:.0f} ms (n {len(r_)}, range {min(r_) * 1000:.0f}-{max(r_) * 1000:.0f}) / "
           f"open-loop sim replay {np.median(s_) * 1000 if s_ else float('nan'):.0f} ms (n {len(s_)}) ; closed-loop replay setting "
           f"action delay 1 tick (20 ms) + read 1 tick late")
    txt = "\n".join(lines)
    print(txt)
    open(os.path.join(HERE, "bend_conditions.txt"), "w").write(txt + "\n")
    json.dump(J, open(os.path.join(HERE, "bend_conditions.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
