"""Descent read (2026-11-27): sim groundpick61_b650 (4 traced seeds) against the robot's 10 bends from the skill start,
by time since the skill start (sim: first seepick tick; robot: first groundpick row), joints folded (right - left) / 2,
trunk pitch the policy reads (sim grav; robot body_gravity with the 4.0 deg trim) and the sim's true pitch.
Also seepick61_b650 for the sim-only comparison. Files only.

  microduck_rl/.venv/bin/python descent_read.py
"""
import json
import os

import numpy as np

import trace_read as tr

HERE = os.path.dirname(os.path.abspath(__file__))
STEPS = np.round(np.arange(0.0, 1.81, 0.06), 2)


def at(t, y, x):
    k = int(np.argmin(np.abs(t - x)))
    return y[k] if abs(t[k] - x) < 0.03 else np.nan


def main():
    R = tr.load_robot()
    S = tr.load_sim("groundpick61_b650_t0")
    P = tr.load_sim("seepick61_b650_t0")
    lines = ["descent from the skill start (median over eps): t | sim gp61 goal h/k/a  pos h/k/a  pitch seen(true) | "
             "robot goal h/k/a  pos h/k/a  pitch seen | sim sp61 goal h/k/a pos h/k/a pitch seen"]
    J = {"t": STEPS.tolist(), "rows": []}

    def row(eps, t0s, goal, pos, pseen, ptrue, x):
        g = np.nanmedian([[at(e["t"], e[goal][:, i], t0 + x) for i in range(3)] for e, t0 in zip(eps, t0s)], 0)
        p = np.nanmedian([[at(e["t"], e[pos][:, i], t0 + x) for i in range(3)] for e, t0 in zip(eps, t0s)], 0)
        ps = np.nanmedian([at(e["t"], e[pseen], t0 + x) for e, t0 in zip(eps, t0s)])
        pt = np.nanmedian([at(e["t"], e[ptrue], t0 + x) for e, t0 in zip(eps, t0s)]) if ptrue else np.nan
        return g, p, ps, pt
    st = [e["t"][int(np.argmax(e["sk"]))] for e in S]
    pt0 = [e["t"][int(np.argmax(e["sk"]))] for e in P]
    rt = [b["t"][int(np.argmax(np.isfinite(b["gp"])))] for b in R]
    for x in STEPS:
        sg, sp, ss, stt = row(S, st, "goal", "pos", "pitch_seen", "pitch_true", x)
        rg, rp, rs, _ = row(R, rt, "goal", "pos", "pitch", None, x)
        pg, pp, ps, _ = row(P, pt0, "goal", "pos", "pitch_seen", None, x)
        f = lambda v: "/".join(f"{a:5.2f}" for a in v)  # noqa: E731
        lines.append(f" {x:4.2f} | {f(sg)}  {f(sp)}  {ss:5.1f}({stt:5.1f}) | {f(rg)}  {f(rp)}  {rs:5.1f} | {f(pg)} {f(pp)} {ps:5.1f}")
        J["rows"].append(dict(t=float(x), sim_goal=sg.tolist(), sim_pos=sp.tolist(), sim_pitch_seen=float(ss),
                              sim_pitch_true=float(stt), rob_goal=rg.tolist(), rob_pos=rp.tolist(), rob_pitch=float(rs),
                              sp61_goal=pg.tolist(), sp61_pos=pp.tolist(), sp61_pitch_seen=float(ps)))
    # same, aligned on the goal itself: first tick where the folded hip goal passes 0.80 rad (removes any tick offset
    # between the sim's first seepick tick and the robot's first logged groundpick row)
    lines.append("\ndescent aligned on hip goal crossing 0.80 rad: t | sim goal h/k/a pos h/k/a pitch seen(true) | robot goal h/k/a "
                 "pos h/k/a pitch seen")
    sa = [e["t"][int(np.argmax(e["sk"] & (e["goal"][:, 0] > 0.8)))] for e in S]
    ra = [b["t"][int(np.argmax(np.isfinite(b["gp"]) & (b["goal"][:, 0] > 0.8)))] for b in R]
    lines.append(f"  crossing after the skill start: sim {np.round(np.array(sa) - np.array(st), 2).tolist()} s, robot "
                 f"{np.round(np.array(ra) - np.array(rt), 2).tolist()} s")
    J["goal_aligned"] = []
    for x in np.round(np.arange(-0.1, 0.61, 0.04), 2):
        sg, sp, ss, stt = row(S, sa, "goal", "pos", "pitch_seen", "pitch_true", x)
        rg, rp, rs_, _ = row(R, ra, "goal", "pos", "pitch", None, x)
        f = lambda v: "/".join(f"{a:5.2f}" for a in v)  # noqa: E731
        lines.append(f" {x:+5.2f} | {f(sg)}  {f(sp)}  {ss:5.1f}({stt:5.1f}) | {f(rg)}  {f(rp)}  {rs_:5.1f}")
        J["goal_aligned"].append(dict(t=float(x), sim_goal=sg.tolist(), sim_pos=sp.tolist(), sim_pitch_seen=float(ss),
                                      sim_pitch_true=float(stt), rob_goal=rg.tolist(), rob_pos=rp.tolist(), rob_pitch=float(rs_)))
    # robot standing pose before the bend and the sim's standing pose before the skill
    lines.append("\nquiet stand just before the skill (median of the last 0.3 s; h/k/a rad, pitch seen deg):")
    rs = [(np.nanmedian(b["pos"][(b["t"] > t0 - 0.3) & (b["t"] < t0)], 0), np.nanmedian(b["pitch"][(b["t"] > t0 - 0.3) & (b["t"] < t0)]))
          for b, t0 in zip(R, rt)]
    ss = [(np.nanmedian(e["pos"][(e["t"] > t0 - 0.3) & (e["t"] < t0)], 0), np.nanmedian(e["pitch_seen"][(e["t"] > t0 - 0.3) & (e["t"] < t0)]),
           np.nanmedian(e["pitch_true"][(e["t"] > t0 - 0.3) & (e["t"] < t0)])) for e, t0 in zip(S, st)]
    lines.append(f"  robot pos {np.round(np.median([r[0] for r in rs], 0), 3).tolist()} pitch seen {np.median([r[1] for r in rs]):.1f} "
                 f"[{min(r[1] for r in rs):.1f},{max(r[1] for r in rs):.1f}]")
    lines.append(f"  sim   pos {np.round(np.median([s[0] for s in ss], 0), 3).tolist()} pitch seen {np.median([s[1] for s in ss]):.1f} "
                 f"true {np.median([s[2] for s in ss]):.1f}")
    txt = "\n".join(lines)
    print(txt)
    open(os.path.join(HERE, "descent_read.txt"), "w").write(txt + "\n")
    json.dump(J, open(os.path.join(HERE, "descent_read.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
