"""Trace read (2026-11-27), areas 1 and 2: files on disk only, no simulation.

Area 1: is the skill gyro table applied in the Q0c sim traces (gyro_sd against table_sd / hypot(0.02, 0.35 rms))?
Area 2: sim groundpick61 on the 650 mAh body (4 traced seeds) against the robot's 10 real bends, aligned on phase 0.40
(sim sp_phase crossing 0.40; robot gp_phase crossing 0.40) and, as asked, on sim 0.40 vs the robot rise command
(robot gp_phase 0.34). Joints folded to one leg: (right - left) / 2, right-leg sign (hip +, knee -, ankle -).
Robot trunk pitch = walk_brain.body_gravity with the 4.0 deg pitch trim the brain used on 11-02..11-17 (pack trim file
came 11-21), via duck_posture.gb_from_quat; + nose down. Sim: true trunk pitch (trace trunk_pitch_deg) and the pitch the
policy reads (trace grav, after the brain's 4 deg trim with no --imu-pitch on the sim sensor).

  microduck_rl/.venv/bin/python trace_read.py
"""
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
Q1 = os.path.dirname(HERE)
W = os.path.dirname(Q1)
CELLS = os.path.join(Q1, "out", "bw-q0c-1", "cells")
sys.path.insert(0, os.path.join(Q1, "bend-conditions"))
sys.path.insert(0, os.path.normpath(os.path.join(W, "..", "..", "guide", "firmware", "mac")))
import bend_conditions as bc  # noqa: E402
import duck_posture as dp  # noqa: E402

wb = bc.wb
TABLE = json.load(open(os.path.join(Q1, "bend-conditions", "skill_gyro_table.json")))
GRID = np.round(np.arange(-0.3, 1.501, 0.1), 2)
J3 = ("hip", "knee", "ankle")


def table_sd(ph, rms):
    name = "descent" if ph < 0.34 else ("hold" if ph < 0.40 else "rise")
    row, e = TABLE["sd"][name], TABLE["bin_edges"]
    for k in range(len(row)):
        if rms < e[k + 1]:
            return row[k]
    return row[-1]


def fold6(v):  # trace order R hip, R knee, R ankle, L hip, L knee, L ankle
    v = [np.nan if x is None else x for x in v]
    return [(v[0] - v[3]) / 2, (v[1] - v[4]) / 2, (v[2] - v[5]) / 2]


def pitch_of(gb):
    return math.degrees(math.asin(max(-1.0, min(1.0, gb[0]))))


def load_sim(cell):
    eps = []
    for p in sorted(glob.glob(os.path.join(CELLS, f"{cell}_trace_s*.jsonl"))):
        rows = [json.loads(l) for l in open(p)]
        errs = [r for r in rows if "trace_error" in r]
        rows = [r for r in rows if "trace_error" not in r]
        t = np.array([r["t"] for r in rows])
        ph = np.array([r["sp_phase"] for r in rows])
        sk = np.array([r["mode"] == "seepick" for r in rows])
        goal = np.array([fold6(r["goal"]) for r in rows])
        pos = np.array([fold6(r["pos_true"]) for r in rows])
        pt = np.array([r["trunk_pitch_deg"] for r in rows])
        ps = np.array([pitch_of(r["grav"]) for r in rows])
        eps.append(dict(path=p, rows=rows, errs=errs, t=t, ph=ph, sk=sk, goal=goal, pos=pos, pitch_true=pt, pitch_seen=ps))
    return eps


def load_robot():
    B = []
    for p in sorted(glob.glob(os.path.join(W, "q0-20261127", "rise-replay", "windows", "raw_gp11*.json.gz"))):
        raw, rows = bc.load(p)
        rows = [r for r in rows if r.get("quat") and r.get("goal_tick")]
        t = np.array([r["rel"] for r in rows])
        q = np.array([[wb.to_model(n, k) for n, k in zip(wb.NAMES, r["pos_tick"])] for r in rows])
        g = np.array([[wb.to_model(n, r["goal_tick"][str(i + 1)]) for i, n in enumerate(wb.NAMES)] for r in rows])
        f = lambda a: np.c_[(a[:, 2] - a[:, 7]) / 2, (a[:, 1] - a[:, 6]) / 2, (a[:, 0] - a[:, 5]) / 2]  # noqa: E731
        gp = np.array([r.get("gp_phase") if r.get("gp_phase") is not None else np.nan for r in rows])
        gp = np.where(np.array([r["mode"] == "groundpick" for r in rows]), gp, np.nan)
        pitch = np.array([pitch_of(dp.gb_from_quat(r["quat"])) for r in rows])
        B.append(dict(name=raw["name"], t=t, t_rise=raw["t_rise"], t_cmd=raw["t_cmd"], goal=f(g), pos=f(q), pitch=pitch,
                      gp=gp, fresh=np.array([bool(r.get("fresh")) for r in rows]), qfull=q, quat=[r["quat"] for r in rows]))
    return B


def first_cross(t, ph, x, mask=None):
    ok = (ph >= x - 1e-9) & (mask if mask is not None else True)
    k = int(np.argmax(ok))
    return t[k] if ok.any() else None


def sample(t, y, t0):
    out = []
    for dt in GRID:
        k = int(np.argmin(np.abs(t - (t0 + dt))))
        out.append(y[k] if abs(t[k] - (t0 + dt)) < 0.03 else np.nan)
    return np.array(out)


def med_rng(a):
    a = np.array(a, float)
    m = np.nanmedian(a, axis=0)
    return m, np.nanmin(a, axis=0), np.nanmax(a, axis=0)


def area1(lines, J):
    J["area1"] = {}
    for cell in ("groundpick61_b650_t0", "seepick61_b650_t0", "groundpick61_w918_t0"):
        n_sk = m_sk = n_out = m_out = 0
        errs = 0
        worst = 0.0
        for ep in load_sim(cell):
            errs += len(ep["errs"])
            for r in ep["rows"]:
                if not np.isfinite(r["gyro_sd"]) or not np.isfinite(r["leg_rms"]):
                    continue
                if r["mode"] == "seepick":
                    exp = table_sd(r["sp_phase"], r["leg_rms"])
                    n_sk += 1
                    m_sk += abs(r["gyro_sd"] - exp) <= 1e-4
                    worst = max(worst, abs(r["gyro_sd"] - exp))
                else:
                    exp = math.hypot(0.02, 0.35 * r["leg_rms"])
                    n_out += 1
                    m_out += abs(r["gyro_sd"] - exp) <= 1e-4 + 1e-5 * 0  # rounding of the trace is 1e-5 / 1e-4
        J["area1"][cell] = dict(seepick_ticks=n_sk, seepick_match=m_sk, outside_ticks=n_out, outside_match=m_out,
                                trace_errors=errs, seepick_max_abs_diff=worst)
        lines.append(f"area1 {cell}: seepick ticks {m_sk}/{n_sk} match table (max |diff| {worst:.5f}); outside "
                     f"{m_out}/{n_out} match hypot(0.02,0.35 rms); trace_error rows {errs}")


def sim_events(ep):
    t, ph, sk = ep["t"], ep["ph"], ep["sk"]
    t40 = first_cross(t, ph, 0.40, sk)
    t34 = first_cross(t, ph, 0.34, sk)
    t33 = first_cross(t, ph, 0.33, sk)
    t0 = t[int(np.argmax(sk))]
    pre = sk & (ph < 0.40)
    kb = np.where(pre)[0][int(np.argmax(ep["pitch_true"][pre]))]
    fell = next((t[k] for k in range(len(t)) if sk[k] and abs(ep["pitch_true"][k]) > 45 and t[k] > t40), None)
    return dict(t0=t0, t33=t33, t34=t34, t40=t40, kb=kb, fell=fell)


def robot_events(b):
    t, gp = b["t"], b["gp"]
    t40 = first_cross(t, np.nan_to_num(gp, nan=-1), 0.40)
    t33 = first_cross(t, np.nan_to_num(gp, nan=-1), 0.33)
    hold = (t >= t33) & (t < b["t_rise"]) & b["fresh"]
    if hold.sum() < 5:  # rise command came before the phase reached 0.33: the last 0.2 s before the command
        hold = (t >= b["t_rise"] - 0.2) & (t < b["t_rise"]) & b["fresh"]
    return dict(t40=t40, t33=t33, hold=hold, t_rise=b["t_rise"], hold_s=b["t_rise"] - t33)


def table(lines, title, series):
    """series: list of (label, 2-d array [n_eps, len(GRID)])"""
    lines.append(title)
    lines.append("  t(s)  " + "  ".join(f"{lab:>22s}" for lab, _ in series))
    for i, dt in enumerate(GRID):
        cells = []
        for _, A in series:
            m, lo, hi = med_rng(A)
            cells.append(f"{m[i]:7.2f} [{lo[i]:6.2f},{hi[i]:6.2f}]")
        lines.append(f"  {dt:+.1f}  " + "  ".join(f"{c:>22s}" for c in cells))


def area2(lines, J):
    R = load_robot()
    S = load_sim("groundpick61_b650_t0")
    SP = load_sim("seepick61_b650_t0")
    J["area2"] = dict(robot_bends=[b["name"] for b in R], sim_traces=[os.path.basename(e["path"]) for e in S])
    ev_r = [robot_events(b) for b in R]
    ev_s = [sim_events(e) for e in S]
    ev_p = [sim_events(e) for e in SP]
    # robot: when does phase 0.40 come after the rise command
    d40 = [e["t40"] - e["t_rise"] for e in ev_r]
    lines.append(f"\nrobot: gp_phase 0.40 comes {np.median(d40):.2f} s after the rise command (range {min(d40):.2f}-{max(d40):.2f}); "
                 f"the rise command restarts the phase at 0.34 (held at 0.33 before)")
    sim_hold = [e["t40"] - e["t33"] for e in ev_s]
    lines.append(f"hold at the bottom: robot phase 0.33 -> rise command median {np.median([e['hold_s'] for e in ev_r]):.2f} s "
                 f"(range {min(e['hold_s'] for e in ev_r):.2f}-{max(e['hold_s'] for e in ev_r):.2f}); sim phase 0.33 -> 0.40 "
                 f"{np.median(sim_hold):.2f} s")
    J["area2"]["robot_t40_after_rise_cmd"] = d40
    J["area2"]["robot_hold_s"] = [e["hold_s"] for e in ev_r]
    J["area2"]["sim_fell_t_after_t40"] = [None if e["fell"] is None else e["fell"] - e["t40"] for e in ev_s]
    # bottom pose
    lines.append("\nbottom pose (robot: quiet hold, gp 0.33 before the rise command; sim: phase 0.33-0.40 window; joints rad, "
                 "pitch deg):")
    rb = {k: [] for k in ("hip", "knee", "ankle", "ghip", "gknee", "gankle", "pitch")}
    for b, e in zip(R, ev_r):
        h = e["hold"]
        for i, j in enumerate(J3):
            rb[j].append(float(np.median(b["pos"][h, i])))
            rb["g" + j].append(float(np.median(b["goal"][h, i])))
        rb["pitch"].append(float(np.median(b["pitch"][h])))

    def simbot(eps, evs):
        sb = {k: [] for k in ("hip", "knee", "ankle", "ghip", "gknee", "gankle", "pitch", "pitch_seen", "pitch_max")}
        for ep, e in zip(eps, evs):
            w = ep["sk"] & (ep["ph"] >= 0.33) & (ep["ph"] < 0.40)
            for i, j in enumerate(J3):
                sb[j].append(float(np.median(ep["pos"][w, i])))
                sb["g" + j].append(float(np.median(ep["goal"][w, i])))
            sb["pitch"].append(float(np.median(ep["pitch_true"][w])))
            sb["pitch_seen"].append(float(np.median(ep["pitch_seen"][w])))
            sb["pitch_max"].append(float(ep["pitch_true"][e["kb"]]))
        return sb
    sb = simbot(S, ev_s)
    spb = simbot(SP, ev_p)
    fmt = lambda a: f"{np.median(a):6.2f} [{min(a):6.2f},{max(a):6.2f}]"  # noqa: E731
    for k in rb:
        lines.append(f"  {k:10s} robot {fmt(rb[k])}   sim gp61 {fmt(sb[k])}   sim seepick61 {fmt(spb[k])}")
    for k in ("pitch_seen", "pitch_max"):
        lines.append(f"  {k:10s} {'':28s}   sim gp61 {fmt(sb[k])}   sim seepick61 {fmt(spb[k])}")
    J["area2"]["bottom"] = dict(robot=rb, sim_groundpick61=sb, sim_seepick61=spb)
    # timeline tables, phase-aligned
    for align in ("phase040", "sim040_vs_robot_rise_cmd"):
        ser = {}
        for i, j in enumerate(J3):
            ser[f"sim goal {j}"] = [sample(e["t"], e["goal"][:, i], v["t40"]) for e, v in zip(S, ev_s)]
            ser[f"sim pos {j}"] = [sample(e["t"], e["pos"][:, i], v["t40"]) for e, v in zip(S, ev_s)]
            ser[f"rob goal {j}"] = [sample(b["t"], b["goal"][:, i], v["t40"] if align == "phase040" else v["t_rise"])
                                    for b, v in zip(R, ev_r)]
            ser[f"rob pos {j}"] = [sample(b["t"], b["pos"][:, i], v["t40"] if align == "phase040" else v["t_rise"])
                                   for b, v in zip(R, ev_r)]
        ser["sim pitch true"] = [sample(e["t"], e["pitch_true"], v["t40"]) for e, v in zip(S, ev_s)]
        ser["sim pitch seen"] = [sample(e["t"], e["pitch_seen"], v["t40"]) for e, v in zip(S, ev_s)]
        ser["rob pitch seen"] = [sample(b["t"], b["pitch"], v["t40"] if align == "phase040" else v["t_rise"])
                                 for b, v in zip(R, ev_r)]
        J["area2"][f"timeline_{align}"] = {k: [list(map(float, a)) for a in v] for k, v in ser.items()}
        lines.append(f"\n== timeline, align {align} (median [min,max]; sim n {len(S)}, robot n {len(R)})")
        for j in J3:
            table(lines, f" {j}", [(f"sim goal", np.array(ser[f'sim goal {j}'])), ("sim pos", np.array(ser[f'sim pos {j}'])),
                                   ("rob goal", np.array(ser[f'rob goal {j}'])), ("rob pos", np.array(ser[f'rob pos {j}']))])
        table(lines, " trunk pitch deg", [("sim true", np.array(ser["sim pitch true"])), ("sim seen", np.array(ser["sim pitch seen"])),
                                         ("rob seen(=trim4)", np.array(ser["rob pitch seen"]))])
    # whole skill timeline from the skill start (sim) / bend command (robot), descent only, by phase
    lines.append("\n== descent by phase (median over eps): phase, sim pos hip/knee/ankle, sim pitch true/seen | robot pos, robot pitch")
    for x in (0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.33):
        s_ = []
        for e in S:
            k = int(np.argmax(e["sk"] & (e["ph"] >= x)))
            s_.append(list(e["pos"][k]) + [e["pitch_true"][k], e["pitch_seen"][k]])
        r_ = []
        for b in R:
            k = int(np.argmax(np.nan_to_num(b["gp"], nan=-1) >= x))
            r_.append(list(b["pos"][k]) + [b["pitch"][k]])
        s_, r_ = np.median(s_, 0), np.median(r_, 0)
        lines.append(f"  {x:.2f}: sim {s_[0]:.2f}/{s_[1]:.2f}/{s_[2]:.2f} pitch {s_[3]:.1f}/{s_[4]:.1f} | robot "
                     f"{r_[0]:.2f}/{r_[1]:.2f}/{r_[2]:.2f} pitch {r_[3]:.1f}")
    # sim only: seepick61 vs groundpick61
    lines.append("\n== sim only, aligned on phase 0.40: seepick61_b650 (rises) vs groundpick61_b650 (falls)")
    for i, j in enumerate(J3):
        table(lines, f" {j}", [("gp61 goal", np.array([sample(e['t'], e['goal'][:, i], v['t40']) for e, v in zip(S, ev_s)])),
                               ("gp61 pos", np.array([sample(e['t'], e['pos'][:, i], v['t40']) for e, v in zip(S, ev_s)])),
                               ("sp61 goal", np.array([sample(e['t'], e['goal'][:, i], v['t40']) for e, v in zip(SP, ev_p)])),
                               ("sp61 pos", np.array([sample(e['t'], e['pos'][:, i], v['t40']) for e, v in zip(SP, ev_p)]))])
    table(lines, " trunk pitch true deg", [("gp61", np.array([sample(e['t'], e['pitch_true'], v['t40']) for e, v in zip(S, ev_s)])),
                                          ("sp61", np.array([sample(e['t'], e['pitch_true'], v['t40']) for e, v in zip(SP, ev_p)]))])
    # goal speed in the rise (max |d goal/dt| over 0..1 s after t40)
    for lab, eps, evs in (("gp61", S, ev_s), ("sp61", SP, ev_p)):
        sp = []
        for e, v in zip(eps, evs):
            w = (e["t"] >= v["t40"] - 0.3) & (e["t"] <= v["t40"] + 1.0)
            dg = np.abs(np.diff(e["goal"][w], axis=0)) / 0.02
            sp.append(dg.max(0))
        lines.append(f"  {lab} max goal speed hip/knee/ankle rad/s over -0.3..+1.0 s: {np.round(np.median(sp, 0), 2).tolist()}")
    rs = []
    for b, v in zip(R, ev_r):
        w = (b["t"] >= v["t40"] - 0.3) & (b["t"] <= v["t40"] + 1.0)
        dg = np.abs(np.diff(b["goal"][w], axis=0)) / np.maximum(np.diff(b["t"][w]), 1e-3)[:, None]
        rs.append(dg.max(0))
    lines.append(f"  robot gp61 max goal speed hip/knee/ankle rad/s: {np.round(np.median(rs, 0), 2).tolist()}")
    return R, ev_r


def main():
    lines, J = [], {}
    area1(lines, J)
    area2(lines, J)
    txt = "\n".join(lines)
    print(txt)
    open(os.path.join(HERE, "trace_read_area12.txt"), "w").write(txt + "\n")
    json.dump(J, open(os.path.join(HERE, "trace_read_area12.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
