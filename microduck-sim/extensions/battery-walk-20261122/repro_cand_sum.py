"""Summary for repro_cand_fit.sh: one line per run and a median line per kind.
Usage: repro_cand_sum.py OUTDIR   (reads OUTDIR/{stand,walk}_s<seed>.out and .jsonl, prints to stdout)
fell_at, fall_dir: brain_sim_check's final JSON line. jumps_per_s: ticks whose policy action changes by > 0.5 rad on
any joint, per second of walk-mode ticks (traj_cmp.py a_jumps_per_s). pitch_sd: deg, std of trunk pitch from the
body gravity vector (atan2(gb_x, -gb_z)). Window: stand = all walk-mode ticks; walk = t in [1, 26) (walking from 1 s);
both cut at the first tick tilted over 30 deg."""
import glob
import json
import math
import os
import sys

import numpy as np


def run(out_path, kind):
    res = None
    for line in reversed(open(out_path).read().splitlines()):
        if line.startswith("{"):
            try:
                res = json.loads(line)
                break
            except ValueError:
                pass
    tl = out_path[:-4] + ".jsonl"
    T = [json.loads(l) for l in open(tl) if l.startswith("{")] if os.path.exists(tl) else []
    T = [r for r in T if r.get("mode") == "walk" and r.get("gb")]
    if kind == "walk":
        T = [r for r in T if 1.0 <= r["t"] < 26.0]
    P = np.array([math.degrees(math.atan2(r["gb"][0], -r["gb"][2])) for r in T])
    Ro = np.array([math.degrees(math.atan2(r["gb"][1], -r["gb"][2])) for r in T])
    k = np.nonzero(np.hypot(P, Ro) > 30.0)[0]
    n = int(k[0]) if len(k) else len(T)
    A = np.array([r["action"] for r in T[:n] if r.get("action") is not None], float)
    jumps = int((np.abs(np.diff(A, axis=0)).max(axis=1) > 0.5).sum()) if len(A) > 1 else 0
    return dict(fell_at=res.get("fell_at") if res else "NO_RESULT", fall_dir=res.get("fall_dir") if res else None,
                jumps_per_s=round(jumps / (n * 0.02), 2) if n else None,
                pitch_sd=round(float(P[:n].std()), 2) if n > 1 else None, ticks=n)


def main():
    D = sys.argv[1]
    bad = 0
    for kind in ("stand", "walk"):
        rows = []
        for p in sorted(glob.glob(f"{D}/{kind}_s*.out"), key=lambda s: int(s.rsplit("_s", 1)[1][:-4])):
            r = run(p, kind)
            bad += r["fell_at"] == "NO_RESULT"
            rows.append(r)
            print(f"{kind:5s} seed {os.path.basename(p)[len(kind) + 2:-4]:>2s} fell_at={r['fell_at']} fall_dir={r['fall_dir']} "
                  f"jumps_per_s={r['jumps_per_s']} pitch_sd={r['pitch_sd']}")
        ok = [r for r in rows if r["fell_at"] != "NO_RESULT"]
        falls = sum(r["fell_at"] is not None for r in ok)
        js = [r["jumps_per_s"] for r in ok if r["jumps_per_s"] is not None]
        ps = [r["pitch_sd"] for r in ok if r["pitch_sd"] is not None]
        ft = [r["fell_at"] for r in ok if r["fell_at"] is not None]
        print(f"MEDIAN {kind}: falls {falls}/{len(ok)} median_fell_at={round(float(np.median(ft)), 2) if ft else None} "
              f"jumps_per_s={round(float(np.median(js)), 2) if js else None} pitch_sd={round(float(np.median(ps)), 2) if ps else None}")
    return 1 if bad else 0


sys.exit(main())
