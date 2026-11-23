"""Summary of the forward-lean cause sweep (repro_cand_fit/cs_<variant>, one candidate cause per tag on the fitted
cell, bw-c1-s1b set, 3 seeds, --tick-diag) against the robot's c1s1b stands.

Per tag, balance stand (stand61, zero command, t >= 3 s, runs that did not fall): trunk pitch the policy sees (deg),
leg joints (servo ID order, rad), ankle and knee servo torques (N m, sim) and the centre of pressure along the trunk's
forward axis (mm from the COM, + = in front). Stand mode: falls, fall time and direction, pitch over 0.2-0.6 s.
Robot line: the same from c1-robot/duck_wired_log_c1s1b-1122.slice.jsonl with leg currents (mA) in place of torques.
Usage: python3 cause_sweep_sum.py [TAG ...]   (default: every repro_cand_fit/cs_* directory)"""
import glob, json, os, sys
import numpy as np

W = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, W)
J = [0, 1, 2, 5, 6, 7]   # R_ank R_knee R_hp L_ank L_knee L_hp (servo ID order index)
T = [0, 1, 5, 6]         # R_ank R_knee L_ank L_knee


def pitch(gb):
    gb = np.asarray(gb, float)
    return np.degrees(np.arctan2(gb[:, 0], -gb[:, 2]))


def load(p):
    return [json.loads(l) for l in open(p) if l.startswith("{") and '"t"' in l[:8]]


def result(p):
    out = None
    for l in open(p):
        if l.startswith('{"model"'):
            out = json.loads(l)
    return out or {}


def tag_line(tag):
    d = os.path.join(W, "repro_cand_fit", tag)
    P, Q, TAU, COP, nfall, nrun, volts = [], [], [], [], 0, 0, []
    for p in sorted(glob.glob(f"{d}/stand_s*.jsonl")):
        res = result(p[:-6] + ".out"); nrun += 1; volts.append(res.get("volt"))
        if res.get("fell_at") is not None:
            nfall += 1; continue
        R = [r for r in load(p) if r.get("mode") == "walk" and r.get("gb") and r["t"] >= 3.0]
        P += list(pitch([r["gb"] for r in R])); Q += [r["q"][:10] for r in R]
        TAU += [r["diag"]["tau"][:10] for r in R if r.get("diag")]
        COP += [r["diag"]["support_mm"]["cop"] for r in R if r.get("diag") and r["diag"].get("support_mm")
                and r["diag"]["support_mm"].get("cop") is not None]
    sm = []
    for p in sorted(glob.glob(f"{d}/standmode_s*.jsonl")):
        res = result(p[:-6] + ".out")
        R = [r for r in load(p) if r.get("gb") and 0.2 <= r["t"] <= 0.6]
        sm.append((res.get("fell_at"), res.get("fall_dir"), float(np.mean(pitch([r["gb"] for r in R]))) if R else None))
    s = f"{tag[3:]:14s} stand falls {nfall}/{nrun}"
    if Q:
        q = np.mean(Q, 0); tau = np.mean(TAU, 0) if TAU else np.full(10, np.nan)
        s += (f" pitch {np.mean(P):+5.1f} q " + " ".join(f"{q[i]:+.3f}" for i in J) +
              " | tau " + " ".join(f"{tau[i]:+.3f}" for i in T) + f" | cop {np.mean(COP):+5.1f} mm" if COP else "")
    s += " | standmode " + " ".join(
        f"{'%.2fs' % f if f is not None else 'held'}{(d or '')[:1]}{'' if pm is None else ' %+.1f' % pm}" for f, d, pm in sm)
    s += " | V " + ",".join(f"{v}" for v in volts)
    return s


def robot_line():
    import c1_stand_posture as SP
    import pack_stand_compare as PC
    path = os.path.join(W, "c1-robot", "duck_wired_log_c1s1b-1122.slice.jsonl")
    R = SP.robot_rows(path)
    q = np.mean([r["q"][:10] for r in R], 0)
    i = np.mean([r["cur_ma"][:10] for r in R if r.get("cur_ma")], 0)
    s = (f"{'ROBOT c1s1b':14s} balance n {len(R)} pitch {np.mean(pitch([r['gb'] for r in R])):+5.1f} q " +
         " ".join(f"{q[k]:+.3f}" for k in J) + " | mA " + " ".join(f"{i[k]:+5.0f}" for k in T))
    st = [S for kind, S in PC.stretches(path, {"stand"}) if abs(np.mean(pitch([r["gb"] for r in S]))) < 20]  # upright
    if st:
        sp = [float(np.mean(pitch([r["gb"] for r in S]))) for S in st]
        qs = np.mean([r["q"][:10] for S in st for r in S], 0)
        s += (f"\n{'ROBOT c1s1b':14s} standmode {len(st)} quiet stretches, held, pitch {min(sp):+.1f}..{max(sp):+.1f} q "
              + " ".join(f"{qs[k]:+.3f}" for k in J))
    return s


if __name__ == "__main__":
    tags = sys.argv[1:] or sorted(os.path.basename(p) for p in glob.glob(os.path.join(W, "repro_cand_fit", "cs_*")))
    print("columns: q R_ank R_knee R_hp L_ank L_knee L_hp (rad); tau / mA R_ank R_knee L_ank L_knee; "
          "standmode per seed: fall time + direction (f/b), pitch 0.2-0.6 s")
    try:
        print(robot_line())
    except Exception as e:  # the robot slice lives on the MacBook only
        print(f"robot line skipped: {e}")
    for t in tags:
        print(tag_line(t))
