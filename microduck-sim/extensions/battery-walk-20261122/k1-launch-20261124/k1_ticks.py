"""Summaries of skill_reads.py --ticks-out files (numpy only, seconds on a laptop).

  bend FILE.npz           falls: direction (pitch > 0 = nose down / forward, < 0 = backward; |roll| > |pitch| = side),
                          phase at the fall; in the 0.3 s before each fall, per joint group (both legs pooled), the share
                          of ticks with |actuator force| >= 0.60 N m and the mean |joint - target| (rad)
  sit FILE.npz EPISODES   falls by direction; for cycles that fail the hand-off (episode rows), the rise's last 2 s:
                          final pitch sign and value, steady or rocking (pitch std over the last 2 s above 3 deg), and
                          per condition the envs where it never held within 4 s
"""
import json
import sys

import numpy as np

CEIL = 0.60


def groups(names):
    return {g: [i for i, n in enumerate(names) if g in n] for g in ("hip_pitch", "knee", "ankle")}


def direction(p, r):
    if abs(r) > abs(p):
        return "side"
    return "forward" if p > 0 else "backward"


def bend(path):
    z = np.load(path)
    dt = float(z["dt"])
    pitch, roll = z["pitch"].astype(float), z["roll"].astype(float)
    q, qt, f = z["q"].astype(float), z["q_target"].astype(float), z["force"].astype(float)
    gr = groups(list(z["joint_names"]))
    fell, ft = z["fell"], z["fall_t"]
    w = round(0.3 / dt)
    dirs, phases = {}, []
    sat = {g: [] for g in gr}
    err = {g: [] for g in gr}
    for e in np.nonzero(fell)[0]:
        k = int(round(ft[e] / dt)) - 1
        dk = direction(pitch[k, e], roll[k, e])
        dirs[dk] = dirs.get(dk, 0) + 1
        phases.append(float(z["cmd"][k, e]))
        a = max(0, k - w)
        for g, ids in gr.items():
            sat[g].append(float((np.abs(f[a:k + 1, e][:, ids]) >= CEIL).mean()))
            err[g].append(float(np.abs(q[a:k + 1, e][:, ids] - qt[a:k + 1, e][:, ids]).mean()))
    ph = np.array(phases)
    return dict(falls=int(fell.sum()), n=int(fell.size), direction=dirs,
                fall_phase_median=round(float(np.median(ph)), 3) if len(ph) else None,
                fall_phase_range=[round(float(ph.min()), 3), round(float(ph.max()), 3)] if len(ph) else None,
                ceiling_share_0p3s={g: round(float(np.mean(v)), 3) for g, v in sat.items() if v},
                track_err_rad_0p3s={g: round(float(np.mean(v)), 3) for g, v in err.items() if v})


def sit(path, episodes):
    z = np.load(path)
    dt = float(z["dt"])
    pitch, roll, tilt = (z[k].astype(float) for k in ("pitch", "roll", "tilt"))
    q = z["q"].astype(float)
    names = list(z["joint_names"])
    knees = [i for i, n in enumerate(names) if "knee" in n]
    fell, ft = z["fell"], z["fall_t"]
    dirs = {}
    for e in np.nonzero(fell)[0]:
        k = int(round(ft[e] / dt)) - 1
        d = direction(pitch[k, e], roll[k, e])
        dirs[d] = dirs.get(d, 0) + 1
    rows = json.load(open(episodes))
    bad = [r["env"] for r in rows if r["cycle"] and not r["cycle_handoff"]]
    cmd = z["cmd"].astype(float)
    rise0 = int(np.nonzero((cmd[:-1, 0] > 0.5) & (cmd[1:, 0] < 0.5))[0][0]) + 1  # flag 1 -> 0
    last = round(2.0 / dt)
    four = rise0 + round(4.0 / dt)
    out = dict(forward=0, backward=0, steady=0, rocking=0, final_pitch=[], fail=dict(knee=0, rate=0, tilt=0))
    for e in bad:
        p = pitch[-last:, e]
        rate = np.diff(pitch[:, e]) / dt
        flips = int((np.diff(np.sign(rate[-last:])) != 0).sum())
        out["forward" if p[-1] > 0 else "backward"] += 1
        out["rocking" if p.std() > 3.0 else "steady"] += 1  # rate sign flips count sensor-scale noise; std decides
        out.setdefault("rate_flips_median", []).append(flips)
        out["final_pitch"].append(round(float(p[-1]), 1))
        seg = slice(rise0, four)
        kmax = np.abs(q[seg, e][:, knees]).max(1)
        rr = np.abs(np.radians(rate[rise0 - 1:four - 1]))
        out["fail"]["knee"] += int(not (kmax < 0.6).any())
        out["fail"]["rate"] += int(not (rr < 1.0).any())
        out["fail"]["tilt"] += int(not (tilt[seg, e] < 12.0).any())
    fp = np.array(out["final_pitch"])
    out["final_pitch"] = dict(median=round(float(np.median(fp)), 1), min=float(fp.min()), max=float(fp.max())) \
        if len(fp) else None
    return dict(falls=int(fell.sum()), fall_direction=dirs, handoff_fail_cycles=len(bad), **out)


if __name__ == "__main__":
    kind = sys.argv[1]
    print(json.dumps(bend(sys.argv[2]) if kind == "bend" else sit(sys.argv[2], sys.argv[3])))
