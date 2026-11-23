"""Fall anatomy: how MicroDuck falls on the robot (3000 mAh backpack, 650 mAh walk61 reference) and in S1's simulation.

Read-only log analysis, rows streamed line by line. Runs on the Mac mini.
Attempts and falls: c1_robot_vs_sim.attempts (IMU tilt > 30 deg = fall), log groups and slice de-duplication exactly as
stability-scorecard-20261122/scorecard.py. Action jumps: scorecard / gap_metrics definition (ticks whose action
changes > 0.5 rad on any joint, per second). Sim: s1-sim-screen-20261123 ga_ticks + ga_out (walk command vx 0.25 at
6.0 s for 10 s; fell_at from the run's .out row).

Per fall, window W = the 2.0 s before the tilt onset; lead window L = [-2.0, -0.4] s (the final topple left out):
  pitch/roll trend (deg/s, linear fit over L), detrended sd over L, dominant frequency over L (Hann FFT, 0.3-10 Hz,
  50 Hz resampled), growth = detrended sd of the second half of L / first half; jumps/s, leg rms speed (dq, and q
  difference), gyro rms; robot only: fraction of ticks with any leg |current| >= CUR_LIM_MA, max leg current, supply
  (battery_dv), max imu_age, max tick gap, imu_seq stall (no new sample for > 0.1 s).
First-seconds window F (walk attempts): pressed ticks from the first press to min(+3 s, fall - 0.4 s).
Usage: python fall_anatomy.py            writes robot_rows.jsonl, sim_rows.jsonl, summary.txt beside this file
       python fall_anatomy.py --summary  rebuilds summary.txt from the two jsonl files
"""
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W = os.path.dirname(HERE)
sys.path.insert(0, W)
sys.path.insert(0, os.path.join(W, "gap-c2-20261122"))
sys.path.insert(0, os.path.join(W, "stability-scorecard-20261122"))
import c1_robot_vs_sim as c1  # noqa: E402
import robot_attempts as ra  # noqa: E402
import scorecard as sc  # noqa: E402  (GROUPS only)

CUR_LIM_MA = 1400.0   # XL330 leg current limit is not read on the robot (CURRENT-STATE); sim limit 1.47 A, so >= 95 %
FIELDS = ("t", "mode", "cmd", "gb", "gyro_body", "q", "dq", "action", "cur_ma", "torque", "imu_valid", "imu_age",
          "imu_seq", "battery_dv", "hold", "policy")
WIN, LEAD_END, FIRST_S = 2.0, 0.4, 3.0
SIM_DIR = os.path.join(W, "s1-sim-screen-20261123")
WALK_AT = 6.0


def pr(gb):
    gb = np.asarray(gb, float)
    return np.degrees(np.arctan2(gb[:, 0], -gb[:, 2])), np.degrees(np.arctan2(gb[:, 1], -gb[:, 2]))


def osc(t, x):
    """trend deg/s, detrended sd, dominant Hz, growth ratio over one window."""
    if len(t) < 20:
        return dict(trend=None, sd=None, hz=None, growth=None)
    tt = np.arange(t[0], t[-1], 0.02)
    y = np.interp(tt, t, x)
    a, b = np.polyfit(tt, y, 1)
    r = y - (a * tt + b)
    hz = None
    if len(r) >= 32:
        X = np.abs(np.fft.rfft(r * np.hanning(len(r)), n=max(256, len(r))))
        f = np.fft.rfftfreq(max(256, len(r)), 0.02)
        m = (f >= 0.3) & (f <= 10)
        hz = float(f[m][np.argmax(X[m])])
    h = len(y) // 2

    def dsd(seg_t, seg):
        if len(seg) < 5:
            return None
        aa, bb = np.polyfit(seg_t, seg, 1)
        return float(np.std(seg - (aa * seg_t + bb)))
    s1, s2 = dsd(tt[:h], y[:h]), dsd(tt[h:], y[h:])
    return dict(trend=round(float(a), 2), sd=round(float(r.std()), 2), hz=None if hz is None else round(hz, 2),
                growth=round(s2 / s1, 2) if s1 and s2 is not None and s1 > 1e-6 else None)


def jumps_per_s(rows):
    A = [r.get("action") for r in rows]
    n, prev = 0, None
    for a in A:
        if a is not None and prev is not None and max(abs(x - y) for x, y in zip(a, prev)) > 0.5:
            n += 1
        prev = a
    dur = rows[-1]["t"] - rows[0]["t"] + 0.02 if rows else 0
    return round(n / dur, 2) if dur > 0 else None


def leg_rms(rows):
    dq = np.array([r["dq"][:10] for r in rows if r.get("dq")], float)
    q = np.array([r["q"][:10] for r in rows if r.get("q")], float)
    t = np.array([r["t"] for r in rows if r.get("q")], float)
    out = dict(leg_rms=round(float(np.sqrt((dq ** 2).mean())), 3) if len(dq) else None)
    if len(q) > 2:
        dt = np.diff(t)
        ok = (dt > 0.005) & (dt < 0.1)
        v = np.diff(q, axis=0)[ok] / dt[ok][:, None]
        out["leg_rms_q"] = round(float(np.sqrt((v ** 2).mean())), 3) if len(v) else None
    return out


def window_metrics(rows, t_end, robot=True):
    """W: [t_end - 2, t_end); L: [t_end - 2, t_end - 0.4]."""
    Wr = [r for r in rows if t_end - WIN <= r["t"] < t_end and r.get("gb")]
    Lr = [r for r in Wr if r["t"] <= t_end - LEAD_END]
    d = dict(n_w=len(Wr), n_l=len(Lr))
    if len(Wr) < 5:
        return d
    d["jumps_s"] = jumps_per_s(Wr)
    d.update(leg_rms(Wr))
    gy = np.array([r["gyro_body"] for r in Wr if r.get("gyro_body")], float)
    if len(gy):
        d["gyro_rms_xyz"] = [round(float(x), 2) for x in np.sqrt((gy ** 2).mean(axis=0))]
    if len(Lr) >= 20:
        t = np.array([r["t"] for r in Lr], float)
        p, ro = pr([r["gb"] for r in Lr])
        d["pitch"] = osc(t, p)
        d["roll"] = osc(t, ro)
        d["pitch_at_lead_end"], d["roll_at_lead_end"] = round(float(p[-1]), 1), round(float(ro[-1]), 1)
        d["pitch_at_start"], d["roll_at_start"] = round(float(p[0]), 1), round(float(ro[0]), 1)
        d["jumps_s_lead"] = jumps_per_s(Lr)
    if robot:
        cu = [r["cur_ma"][:10] for r in Wr if r.get("cur_ma")]
        if cu:
            cu = np.abs(np.array(cu, float))
            d["frac_cur_lim"] = round(float((cu.max(axis=1) >= CUR_LIM_MA).mean()), 3)
            d["max_leg_ma"] = int(cu.max())
            d["p95_leg_ma"] = int(np.percentile(cu.max(axis=1), 95))
        bv = [r["battery_dv"] for r in Wr if r.get("battery_dv")]
        d["supply_v"] = round(float(np.median(bv)) / 10, 2) if bv else None
        d["supply_min_v"] = round(min(bv) / 10, 2) if bv else None
        ages = [r["imu_age"] for r in Wr if r.get("imu_age") is not None]
        d["max_imu_age"] = round(max(ages), 3) if ages else None
        tt = [r["t"] for r in Wr]
        d["max_tick_gap"] = round(max(np.diff(tt)), 3) if len(tt) > 1 else None
        # imu_seq stall: longest time with the same imu_seq
        st, last_seq, t_seq = 0.0, None, None
        for r in Wr:
            s = r.get("imu_seq")
            if s is None:
                continue
            if s != last_seq:
                last_seq, t_seq = s, r["t"]
            else:
                st = max(st, r["t"] - t_seq)
        d["imu_seq_stall_s"] = round(st, 3)
        d["imu_stall"] = bool((d["max_imu_age"] or 0) > 0.1 or (d["max_tick_gap"] or 0) > 0.1 or st > 0.1
                              or any(not r.get("imu_valid", True) for r in Wr))
    return d


def first_metrics(rows, t0, t_lim, robot=True):
    F = [r for r in rows if t0 <= r["t"] < min(t0 + FIRST_S, t_lim) and r.get("gb")
         and (not robot or (ra.nz(r.get("cmd")) and r.get("mode") == "walk"))]
    d = dict(first_s=round(F[-1]["t"] - F[0]["t"] + 0.02, 2) if F else 0)
    if len(F) < 25:
        return d
    d["jumps_s"] = jumps_per_s(F)
    d.update(leg_rms(F))
    t = np.array([r["t"] for r in F], float)
    p, ro = pr([r["gb"] for r in F])
    d["pitch"], d["roll"] = osc(t, p), osc(t, ro)
    d["pitch_mean"], d["roll_mean"] = round(float(p.mean()), 2), round(float(ro.mean()), 2)
    gy = np.array([r["gyro_body"] for r in F if r.get("gyro_body")], float)
    if len(gy):
        d["gyro_rms_xyz"] = [round(float(x), 2) for x in np.sqrt((gy ** 2).mean(axis=0))]
    if robot:
        cu = [r["cur_ma"][:10] for r in F if r.get("cur_ma")]
        if cu:
            cu = np.abs(np.array(cu, float))
            d["frac_cur_lim"] = round(float((cu.max(axis=1) >= CUR_LIM_MA).mean()), 3)
            d["mean_leg_ma"] = round(float(cu.mean()), 0)
        bv = [r["battery_dv"] for r in F if r.get("battery_dv")]
        d["supply_v"] = round(float(np.median(bv)) / 10, 2) if bv else None
    return d


def stream_spans(path, spans):
    """rows (FIELDS only) whose t falls in any [a, b] of spans."""
    spans = sorted(spans)
    out = [[] for _ in spans]
    with open(path, "rb") as f:
        for raw in f:
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t = r.get("t")
            if t is None:
                continue
            for k, (a, b) in enumerate(spans):
                if a <= t <= b:
                    out[k].append({x: r.get(x) for x in FIELDS})
    return spans, out


def robot():
    rows, seen = [], set()
    for grp, pack, logs in sc.GROUPS:
        for rel in logs:
            path = os.path.join(W, rel)
            A = []
            for k, a in enumerate(c1.attempts(path)):
                key = round(a["t0"], 2)
                if key in seen:
                    continue
                seen.add(key)
                A.append((k, a))
            if not A:
                continue
            spans, data = stream_spans(path, [(a["t0"] - WIN - 0.5, a["t1"] + 0.1) for _, a in A])
            span_rows = {s: d for s, d in zip(spans, data)}
            for k, a in A:
                S = span_rows[(a["t0"] - WIN - 0.5, a["t1"] + 0.1)]
                fall_t = a["t0"] + a["fall"]["t"] if a.get("fall") else None
                win = [r for r in S if r["mode"] == "walk" and r.get("torque") and r.get("gb") and a["t0"] <= r["t"]
                       and (fall_t is None or r["t"] < fall_t) and r["t"] <= a["t1"]]
                stand = a["kind"] == "stand"
                cls = "stand" if stand else ra.klass([r["cmd"] for r in win if ra.nz(r["cmd"])])
                rec = dict(group=grp, backpack=pack, log=os.path.basename(rel), idx=k, kind=a["kind"], cls=cls,
                           policy=a.get("policy"), outcome=a["outcome"], fell=a["outcome"] == "fell",
                           dur=a["dur"], presses=a.get("presses"))
                if fall_t is not None:
                    pre = [r for r in S if r["t"] < fall_t]
                    pressed = [r for r in pre if ra.nz(r.get("cmd")) and r["t"] >= a["t0"]]
                    last_nz = pressed[-1]["t"] if pressed else None
                    # start of the press run that holds the last nonzero tick
                    ps = None
                    if pressed:
                        ps = pressed[-1]["t"]
                        for r in reversed(pressed):
                            if ps - r["t"] > 0.1:
                                break
                            ps = r["t"]
                    at = [r for r in S if r["t"] >= fall_t][:1]
                    rec["fall"] = dict(t_from_start=a["fall"]["t"], dir=a["fall"]["dir"], in_break=a["fall"]["in_break"],
                                       t_from_last_press_start=None if ps is None else round(fall_t - ps, 2),
                                       t_after_release=None if last_nz is None else round(fall_t - last_nz, 2),
                                       cmd_at_fall=(at[0].get("cmd") if at else None),
                                       mode_at_fall=(at[0].get("mode") if at else None))
                    rec["pre"] = window_metrics(S, fall_t, True)
                if not stand:
                    rec["first"] = first_metrics(win, a["t0"], (fall_t - LEAD_END) if fall_t else 1e18, True)
                    if a["outcome"] in ("passed", "stopped", "log end", "caught"):
                        allw = [r for r in win if ra.nz(r["cmd"])]
                        if len(allw) > 50:
                            t = np.array([r["t"] for r in allw], float)
                            p, ro = pr([r["gb"] for r in allw])
                            # oscillation over the first continuous 6 s of pressed ticks (FFT needs uniform time)
                            m = t < t[0] + 6
                            rec["good"] = dict(jumps_s=jumps_per_s(allw), **leg_rms(allw), pitch=osc(t[m], p[m]),
                                               roll=osc(t[m], ro[m]))
                rows.append(rec)
            print(f"{grp:12s} {rel}: {len(A)} attempts", flush=True)
    with open(os.path.join(HERE, "robot_rows.jsonl"), "w") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")
    return rows


def sim():
    out = []
    for tp in sorted(glob.glob(os.path.join(SIM_DIR, "ga_ticks", "*.jsonl"))):
        tag = os.path.basename(tp)[:-6]
        pol, kind, seed = tag.rsplit("_", 2)
        if kind not in ("A1gate", "A2gyro", "A4none", "A3vel", "C72gate"):
            continue
        o = json.loads([ln for ln in open(os.path.join(SIM_DIR, "ga_out", tag + ".out")) if ln.strip().startswith("{")][-1])
        T = []
        with open(tp) as f:
            for ln in f:
                r = json.loads(ln)
                T.append({x: r.get(x) for x in FIELDS})
        fell = o["fell_at"]
        rec = dict(policy=pol, kind=kind, seed=int(seed[1:]), fell=fell is not None, tool_fall_dir=o["fall_dir"],
                   fall_t_from_cmd=None if fell is None else round(fell - WALK_AT, 2), max_tilt=o["max_tilt"])
        # direction at the 30 deg crossing, as the robot counter
        prev, dir30, t30 = 0.0, None, None
        for r in T:
            if r.get("gb") and r["t"] >= WALK_AT - 6:
                p, ro = pr([r["gb"]])
                tl = math.hypot(p[0], ro[0])
                if tl > c1.FALL_DEG >= prev and dir30 is None:
                    dir30, t30 = c1.fall_dir(p[0], ro[0]), r["t"]
                prev = tl
        rec["dir30"], rec["t30_from_cmd"] = dir30, None if t30 is None else round(t30 - WALK_AT, 2)
        walk = [r for r in T if r["t"] >= WALK_AT and r.get("action") is not None]
        if fell is not None:
            te = t30 if t30 is not None else fell
            rec["pre"] = window_metrics(T, te, False)
        lim = (t30 if t30 is not None else fell) - LEAD_END if fell is not None else 1e18
        rec["first"] = first_metrics(walk, WALK_AT, lim, False)
        if fell is None:
            t = np.array([r["t"] for r in walk], float)
            p, ro = pr([r["gb"] for r in walk])
            rec["good"] = dict(jumps_s=jumps_per_s(walk), **leg_rms(walk), pitch=osc(t, p), roll=osc(t, ro))
        out.append(rec)
    with open(os.path.join(HERE, "sim_rows.jsonl"), "w") as f:
        for r in out:
            f.write(json.dumps(r) + "\n")
    return out


# ---------- summary ----------
def g(d, *ks):
    for k in ks:
        if d is None:
            return None
        d = d.get(k) if isinstance(d, dict) else None
    return d


def med(v):
    v = [x for x in v if x is not None]
    if not v:
        return "-"
    return f"{np.median(v):.2f} [{min(v):.2f}..{max(v):.2f}] n={len(v)}"


def ftype(r):
    """Failure type from the pre-fall window. Priority: stall, current, then mechanism; release is a tag."""
    p = r.get("pre") or {}
    if p.get("imu_stall"):
        return "imu_stall"
    if (p.get("frac_cur_lim") or 0) >= 0.10:
        return "current_limited"
    j = p.get("jumps_s") or 0
    lean = max(abs(g(p, "pitch", "trend") or 0), abs(g(p, "roll", "trend") or 0)) * (WIN - LEAD_END)
    osc_sd = max(g(p, "pitch", "sd") or 0, g(p, "roll", "sd") or 0)
    grow = max(g(p, "pitch", "growth") or 0, g(p, "roll", "growth") or 0)
    if j >= 8:
        return "agitated (jumps>=8/s)"
    if grow >= 1.8 and osc_sd >= 2:
        return "growing oscillation"
    if lean >= 6 and lean >= 2 * osc_sd:
        return "slow lean"
    return "other (calm, sudden)"


def summary(R, S):
    L = ["Fall anatomy, MicroDuck 3000 mAh backpack robot falls vs S1 simulated falls (fall_anatomy.py, 2026-11-23).",
         f"Fall = IMU tilt past 30 deg (c1_robot_vs_sim.attempts). Pre-fall window = 2 s before the onset; lead = -2.0..-0.4 s.",
         f"Jumps = ticks with an action change > 0.5 rad on any joint, per s. Current limit flag = any leg |I| >= {CUR_LIM_MA:.0f} mA",
         "(real limit not read on the robot). IMU stall = imu_age > 0.1 s, tick gap > 0.1 s, imu_seq unchanged > 0.1 s or imu invalid.",
         "Failure type priority: imu_stall > current_limited (>=10 % ticks) > agitated (jumps >= 8/s in the 2 s) > growing",
         "oscillation (2nd-half/1st-half detrended sd >= 1.8 and sd >= 2 deg) > slow lean (trend x 1.6 s >= 6 deg and >= 2 x sd) > other.",
         ""]
    L.append("== 1. Robot falls, 3000 mAh backpack (and 650 mAh walk61 for reference) ==")
    for grp, _, _ in sc.GROUPS:
        F = [r for r in R if r["group"] == grp and r["fell"]]
        N = [r for r in R if r["group"] == grp]
        L.append(f"-- {grp}: {len(N)} attempts, {len(F)} falls "
                 f"(walk {sum(r['kind'] == 'walk' for r in F)}, stand {sum(r['kind'] == 'stand' for r in F)})")
        types = {}
        for r in F:
            types.setdefault(ftype(r), []).append(r)
        for ty, rs in sorted(types.items(), key=lambda kv: -len(kv[1])):
            L.append(f"   {ty}: {len(rs)}  (walk {sum(x['kind'] == 'walk' for x in rs)}, stand "
                     f"{sum(x['kind'] == 'stand' for x in rs)}; dirs "
                     + ", ".join(f"{d} {sum(g(x, 'fall', 'dir') == d for x in rs)}"
                                 for d in ("forward", "backward", "left", "right")) + ")")
        for kind in ("walk", "stand"):
            K = [r for r in F if r["kind"] == kind]
            if not K:
                continue
            rel = [g(r, "fall", "t_after_release") for r in K]
            L.append(f"   {kind} falls n={len(K)}: t from first press/stand start {med([g(r, 'fall', 't_from_start') for r in K])}")
            if kind == "walk":
                L.append(f"     t from start of last press {med([g(r, 'fall', 't_from_last_press_start') for r in K])}; "
                         f"after release (cmd 0 at fall) {sum((x or 0) > 0.05 for x in rel)}/{len(K)}, "
                         f"release->fall {med([x for x in rel if (x or 0) > 0.05])}")
            L.append(f"     jumps/s {med([g(r, 'pre', 'jumps_s') for r in K])}; leg rms dq {med([g(r, 'pre', 'leg_rms') for r in K])}"
                     f"; leg rms q-diff {med([g(r, 'pre', 'leg_rms_q') for r in K])}")
            L.append(f"     pitch trend deg/s {med([g(r, 'pre', 'pitch', 'trend') for r in K])}; roll trend {med([g(r, 'pre', 'roll', 'trend') for r in K])}")
            L.append(f"     pitch sd {med([g(r, 'pre', 'pitch', 'sd') for r in K])}; roll sd {med([g(r, 'pre', 'roll', 'sd') for r in K])}; "
                     f"growth p {med([g(r, 'pre', 'pitch', 'growth') for r in K])} r {med([g(r, 'pre', 'roll', 'growth') for r in K])}")
            L.append(f"     dominant Hz pitch {med([g(r, 'pre', 'pitch', 'hz') for r in K])}; roll {med([g(r, 'pre', 'roll', 'hz') for r in K])}")
            L.append(f"     frac ticks leg I>=lim {med([g(r, 'pre', 'frac_cur_lim') for r in K])}; max leg mA {med([g(r, 'pre', 'max_leg_ma') for r in K])}; "
                     f"supply V {med([g(r, 'pre', 'supply_v') for r in K])}; IMU stall in window {sum(bool(g(r, 'pre', 'imu_stall')) for r in K)}/{len(K)}"
                     f" (max imu_age {med([g(r, 'pre', 'max_imu_age') for r in K])})")
    L.append("")
    L.append("== 2. walk61: good walks on 650 mAh vs first seconds on 3000 mAh ==")
    G = [r for r in R if r["group"] == "walk61_650" and r.get("good")]
    L.append(f"650 mAh good walks (passed/stopped/caught, whole pressed walk; osc over first 6 s) n={len(G)}: jumps/s "
             f"{med([g(r, 'good', 'jumps_s') for r in G])}; leg rms {med([g(r, 'good', 'leg_rms') for r in G])}; "
             f"pitch sd {med([g(r, 'good', 'pitch', 'sd') for r in G])} at {med([g(r, 'good', 'pitch', 'hz') for r in G])} Hz; "
             f"roll sd {med([g(r, 'good', 'roll', 'sd') for r in G])} at {med([g(r, 'good', 'roll', 'hz') for r in G])} Hz")
    for grp in ("walk61_650", "walk61_3000", "C1", "C2_seed1", "C2_seed2"):
        for fell in (False, True):
            K = [r for r in R if r["group"] == grp and r["kind"] == "walk" and r["fell"] == fell
                 and (g(r, "first", "first_s") or 0) >= 0.5 and g(r, "first", "jumps_s") is not None]
            if not K:
                continue
            L.append(f"{grp} first <=3 s of pressing, {'fell' if fell else 'no fall'} n={len(K)} (window s {med([g(r, 'first', 'first_s') for r in K])}):")
            L.append(f"   jumps/s {med([g(r, 'first', 'jumps_s') for r in K])}; leg rms {med([g(r, 'first', 'leg_rms') for r in K])}; "
                     f"leg rms q {med([g(r, 'first', 'leg_rms_q') for r in K])}")
            L.append(f"   pitch sd {med([g(r, 'first', 'pitch', 'sd') for r in K])} hz {med([g(r, 'first', 'pitch', 'hz') for r in K])}; "
                     f"roll sd {med([g(r, 'first', 'roll', 'sd') for r in K])} hz {med([g(r, 'first', 'roll', 'hz') for r in K])}")
            L.append(f"   pitch mean {med([g(r, 'first', 'pitch_mean') for r in K])}; roll mean {med([g(r, 'first', 'roll_mean') for r in K])}; "
                     f"gyro rms x {med([(g(r, 'first', 'gyro_rms_xyz') or [None])[0] for r in K])} y {med([(g(r, 'first', 'gyro_rms_xyz') or [None, None])[1] for r in K])}")
            L.append(f"   mean leg mA {med([g(r, 'first', 'mean_leg_ma') for r in K])}; frac I>=lim {med([g(r, 'first', 'frac_cur_lim') for r in K])}; "
                     f"supply V {med([g(r, 'first', 'supply_v') for r in K])}")
    L.append("")
    L.append("== 3. S1 (and walk61) in simulation, gate case vx 0.25 direct start at 6 s ==")
    for pol in sorted({s["policy"] for s in S}):
        for kind in ("A1gate", "A2gyro", "A3vel", "A4none", "C72gate"):
            K = [s for s in S if s["policy"] == pol and s["kind"] == kind]
            if not K:
                continue
            F = [s for s in K if s["fell"]]
            L.append(f"-- {pol} {kind}: {len(F)}/{len(K)} fell; t from command {med([s['fall_t_from_cmd'] for s in F])}; dirs "
                     + ", ".join(f"{d} {sum(s['dir30'] == d for s in F)}" for d in ("forward", "backward", "left", "right"))
                     + f" (tool: {', '.join(str(s['tool_fall_dir']) for s in F)})")
            if F:
                L.append(f"   pre-fall: jumps/s {med([g(s, 'pre', 'jumps_s') for s in F])}; leg rms dq {med([g(s, 'pre', 'leg_rms') for s in F])} "
                         f"q {med([g(s, 'pre', 'leg_rms_q') for s in F])}; types " + ", ".join(
                             f"{t} {sum(ftype(s) == t for s in F)}" for t in sorted({ftype(s) for s in F})))
                L.append(f"   pitch trend {med([g(s, 'pre', 'pitch', 'trend') for s in F])} sd {med([g(s, 'pre', 'pitch', 'sd') for s in F])} "
                         f"hz {med([g(s, 'pre', 'pitch', 'hz') for s in F])} growth {med([g(s, 'pre', 'pitch', 'growth') for s in F])}")
                L.append(f"   roll trend {med([g(s, 'pre', 'roll', 'trend') for s in F])} sd {med([g(s, 'pre', 'roll', 'sd') for s in F])} "
                         f"hz {med([g(s, 'pre', 'roll', 'hz') for s in F])} growth {med([g(s, 'pre', 'roll', 'growth') for s in F])}")
            L.append(f"   first <=3 s: jumps/s {med([g(s, 'first', 'jumps_s') for s in K])}; leg rms dq {med([g(s, 'first', 'leg_rms') for s in K])} "
                     f"q {med([g(s, 'first', 'leg_rms_q') for s in K])}; pitch sd {med([g(s, 'first', 'pitch', 'sd') for s in K])}; "
                     f"roll sd {med([g(s, 'first', 'roll', 'sd') for s in K])} hz {med([g(s, 'first', 'roll', 'hz') for s in K])}")
            NG = [s for s in K if s.get("good")]
            if NG:
                L.append(f"   no-fall runs whole walk: jumps/s {med([g(s, 'good', 'jumps_s') for s in NG])}; leg rms q {med([g(s, 'good', 'leg_rms_q') for s in NG])}; "
                         f"pitch sd {med([g(s, 'good', 'pitch', 'sd') for s in NG])}; roll sd {med([g(s, 'good', 'roll', 'sd') for s in NG])}")
    L.append("")
    L.append("== Per-fall list (robot) ==")
    for r in R:
        if not r["fell"]:
            continue
        p = r.get("pre") or {}
        fa = r.get("fall") or {}
        L.append(f"{r['group']:11s} {r['log'][15:38]:23s} #{r['idx']:<2d} {r['kind']:5s} {r['cls']:8s} t={fa.get('t_from_start')} "
                 f"lastpress={fa.get('t_from_last_press_start')} rel={fa.get('t_after_release')} {fa.get('dir'):8s} "
                 f"jmp={p.get('jumps_s')} leg={p.get('leg_rms')} p_tr={g(p, 'pitch', 'trend')} r_tr={g(p, 'roll', 'trend')} "
                 f"p_sd={g(p, 'pitch', 'sd')} r_sd={g(p, 'roll', 'sd')} hz={g(p, 'roll', 'hz')} grow={g(p, 'roll', 'growth')} "
                 f"Ilim={p.get('frac_cur_lim')} Imax={p.get('max_leg_ma')} V={p.get('supply_v')} age={p.get('max_imu_age')} "
                 f"gap={p.get('max_tick_gap')} -> {ftype(r)}")
    L.append("")
    L.append("== Per-fall list (sim) ==")
    for s in S:
        if not s["fell"]:
            continue
        p = s.get("pre") or {}
        L.append(f"{s['policy']:18s} {s['kind']:7s} s{s['seed']} t={s['fall_t_from_cmd']} {s['dir30']} jmp={p.get('jumps_s')} "
                 f"legq={p.get('leg_rms_q')} p_tr={g(p, 'pitch', 'trend')} r_tr={g(p, 'roll', 'trend')} p_sd={g(p, 'pitch', 'sd')} "
                 f"r_sd={g(p, 'roll', 'sd')} hz={g(p, 'roll', 'hz')} grow={g(p, 'roll', 'growth')} -> {ftype(s)}")
    open(os.path.join(HERE, "summary.txt"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    if "--summary" in sys.argv:
        R = [json.loads(x) for x in open(os.path.join(HERE, "robot_rows.jsonl"))]
        S = [json.loads(x) for x in open(os.path.join(HERE, "sim_rows.jsonl"))]
    else:
        S = sim()
        R = robot()
    summary(R, S)
