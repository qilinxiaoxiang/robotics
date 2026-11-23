"""Walk lean and yaw: robot straight-walk segments vs sim walks of the same set, first WIN s after the walk command.
Yaw = integral of gyro_body z (deg, + = left) over the window; pitch/roll mean of the policy's gravity (deg);
jumps/s as c1_robot_vs_sim.py; fall time. Sim window starts at t = 1 s (walk-at). Usage:
  python3 c1_walk_yaw.py --set c1s1b --sim-tags c1s1b c1s1b_imup0 ..."""
import argparse, glob, json, os
import numpy as np
import c1_robot_vs_sim as C

WIN = 2.0


def summ(rows):
    t = np.array([r["t"] for r in rows], float)
    t0 = t[0]
    k = t - t0 < WIN
    R = [r for r, kk in zip(rows, k) if kk]
    g = np.array([r.get("gyro_body") or [0, 0, 0] for r in R], float)
    tt = t[k]
    yaw = float(np.degrees(np.sum(g[:-1, 2] * np.diff(tt)))) if len(tt) > 1 else 0.0
    P, Ro = C.angles(R)
    A = np.array([r["action"] for r in R if r.get("action") is not None], float)
    j = float((np.abs(np.diff(A, axis=0)).max(1) > 0.5).sum() / (tt[-1] - tt[0] + 0.02)) if len(A) > 1 else 0.0
    return yaw, float(P.mean()), float(Ro.mean()), j


def show(name, runs):
    if not runs:
        print(f"{name:20s} none"); return
    a = np.array([r[:4] for r in runs], float)
    f = [r[4] for r in runs if r[4] is not None]
    print(f"{name:20s} n {len(runs):2d} yaw{WIN:.0f}s {np.nanmedian(a[:,0]):+6.1f} ({' '.join(f'{x:+.0f}' for x in a[:,0])}) "
          f"pitch {np.nanmedian(a[:,1]):+5.1f} ({' '.join(f'{x:+.1f}' for x in a[:,1])}) roll {np.nanmedian(a[:,2]):+5.1f} "
          f"jumps/s {np.nanmedian(a[:,3]):5.1f} falls {len(f)}/{len(runs)} med {np.median(f) if f else float('nan'):.1f}s")


def robot(path):
    out = []
    for s in C.robot_segments(path, keep_rows=True):
        if s["cls"] == "walk" and s["dur"] >= 0.8:
            out.append(summ(s["rows"]) + ((s["fall"] or {}).get("t"),))
    return out


def sim(tag):
    out = []
    for p in sorted(glob.glob(os.path.join(C.W, "repro_cand_fit", tag, "walk_s*.jsonl"))):
        T = [json.loads(l) for l in open(p) if l.startswith("{")]
        T = [r for r in T if r.get("mode") == "walk" and r.get("gb") and r.get("q") and r["t"] >= 1.0]
        if len(T) <= 10:
            out.append((np.nan, np.nan, np.nan, np.nan, 0.0)); continue
        P, Ro = C.angles(T)
        kk = np.nonzero(np.hypot(P, Ro) > C.FALL_DEG)[0]
        fa = None
        if len(kk):
            fa = round(T[int(kk[0])]["t"] - 1.0, 2); T = T[:int(kk[0])]
        if len(T) > 10:
            out.append(summ(T) + (fa,))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", default="c1s1b")
    ap.add_argument("--robot-sets", nargs="*", default=None)
    ap.add_argument("--sim-tags", nargs="*")
    a = ap.parse_args()
    for s in a.robot_sets or [a.set]:
        show("robot " + s, robot(os.path.join(C.W, "c1-robot", f"duck_wired_log_{s}-1122.slice.jsonl")))
    for t in a.sim_tags or [a.set]:
        show("sim " + t, sim(t))
