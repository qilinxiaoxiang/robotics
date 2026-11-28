"""Stock-body gait check (2026-11-28): hip-yaw toe-out and action jumps from brain_sim_check tick logs.
Usage: python3 gait_read.py LABEL=GLOB [LABEL=GLOB ...]
Rows: mode walk with a nonzero command; the first 1.0 s of the walk dropped (walk_measures.py press rule).
Toe-out (deg) = mean q[4] (right_hip_yaw, ID 5) - mean q[9] (left_hip_yaw, ID 10); robot logs read the same way
(walk-measures-20261124/walk_measures.txt: walk61 L -3.7 R +1.4 -> 5.1; b2 L -12.1 R +14.4 -> 26.5).
Jumps per s: ticks where any joint's action changes by more than 0.5 rad (compare.jumps rule)."""
import glob, gzip, json, math, sys
import numpy as np

def rows(f):
    op = gzip.open if f.endswith(".gz") else open
    with op(f, "rt") as h:
        for line in h:
            try: yield json.loads(line)
            except Exception: pass

def one(f):
    t, q, a = [], [], []
    for r in rows(f):
        cmd = r.get("cmd") or r.get("command")
        if r.get("mode") != "walk" or r.get("q") is None: continue
        if cmd is not None and not any(abs(x) > 1e-6 for x in cmd[:3]): continue
        t.append(r["t"]); q.append(r["q"]); a.append(r.get("action"))
    if len(t) < 100: return None
    t = np.array(t); q = np.array(q); keep = t >= t[0] + 1.0
    toe = math.degrees(q[keep, 4].mean() - q[keep, 9].mean())
    A = [x for x, k in zip(a, keep) if k and x is not None]
    A = np.array(A); j = int((np.abs(np.diff(A, axis=0)) > 0.5).any(axis=1).sum()) if len(A) > 1 else 0
    dur = t[keep][-1] - t[keep][0]
    return dict(toe=toe, L=math.degrees(q[keep, 9].mean()), R=math.degrees(q[keep, 4].mean()), jumps_s=j / dur, secs=dur)

for arg in sys.argv[1:]:
    lab, pat = arg.split("=", 1)
    res = [r for r in (one(f) for f in sorted(glob.glob(pat))) if r]
    if not res: print(f"{lab:22s} no walk rows"); continue
    T = np.array([r["toe"] for r in res]); J = np.array([r["jumps_s"] for r in res])
    print(f"{lab:22s} n {len(res):2d} toe-out {T.mean():5.1f} (sd {T.std():.1f}, L {np.mean([r['L'] for r in res]):+.1f} R {np.mean([r['R'] for r in res]):+.1f})"
          f"  jumps/s {J.mean():.2f} (sd {J.std():.2f})  walk secs {np.mean([r['secs'] for r in res]):.1f}")
