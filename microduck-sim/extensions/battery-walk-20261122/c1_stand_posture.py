"""Stand posture: robot vs sim for one policy set, from the steady balance-stand stretches (zero command, stand
policy, no action jumps in the window). Prints mean leg joint angles (servo ID order, rad), the policy's gravity
pitch/roll (deg) and the action means, so a gravity offset (IMU) can be told from a body-posture offset (COM).
If the joints match and gravity pitch differs, the IMU frame differs; if the joints differ, the body balances
differently. Usage: python3 c1_stand_posture.py --set c1s1b [--sim-tags c1s1b c1s1b_comxp3 ...]"""
import argparse, glob, json, os
import numpy as np
import c1_robot_vs_sim as C

NAMES = ["R_ank", "R_knee", "R_hp", "R_hr", "R_hy", "L_ank", "L_knee", "L_hp", "L_hr", "L_hy"]


def steady(rows, skip=1.0):
    t0 = rows[0]["t"]
    return [r for r in rows if r["t"] - t0 >= skip]


def post(rows):
    q = np.array([r["q"][:10] for r in rows], float)
    P, Ro = C.angles(rows)
    return q.mean(0), float(P.mean()), float(Ro.mean()), len(rows)


def robot_rows(path):
    out = []
    for s in C.robot_segments(path, keep_rows=True):
        if s["cls"] == "stand" and s["policy"] == "stand" and s["fall"] is None and len(s["rows"]) >= 100:
            out += steady(s["rows"])
    return out


def sim_rows(tag):
    d = os.path.join(C.W, "repro_cand_fit", tag)
    out = []
    for p in sorted(glob.glob(f"{d}/stand_s*.jsonl")):
        T = [json.loads(l) for l in open(p) if l.startswith("{")]
        T = [r for r in T if r.get("mode") == "walk" and r.get("gb") and r.get("q") and r["t"] >= 3.0]
        P, Ro = C.angles(T) if T else ([], [])
        if len(T) and np.max(np.hypot(P, Ro)) < 30:
            out += T
    return out


def line(name, r):
    if not r:
        print(f"{name:18s} no rows"); return
    q, p, ro, n = post(r)
    print(f"{name:18s} n {n:5d} pitch {p:+5.1f} roll {ro:+5.1f} | " + " ".join(f"{k} {v:+.3f}" for k, v in zip(NAMES, q)))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", default="c1s1b")
    ap.add_argument("--sim-tags", nargs="*")
    a = ap.parse_args()
    local = os.path.join(C.W, "c1-robot", f"duck_wired_log_{a.set}-1122.slice.jsonl")
    line("robot " + a.set, robot_rows(local))
    for t in a.sim_tags or [a.set]:
        line("sim " + t, sim_rows(t))
