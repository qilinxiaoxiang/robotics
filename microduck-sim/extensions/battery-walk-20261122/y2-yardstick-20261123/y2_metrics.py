"""Stage Y2 measures on sim tick logs, computed exactly as straight-stability-20261123 does for the robot and the sim
(straight_stability.sim_log windows "whole" = the walk, "first5" = its first 5 s; summarize.slow 0.6 s heading-change
rate; lag_and_split pooled slope of slow yaw rate on slow turn input at 0.4 s lag, per-run mean removed).
Runs ON the Mac mini (imports straight_stability from the mirror).
  python y2_metrics.py <out.json> <cell> [<cell> ...]          cells read ticks/<cell>_s*.jsonl
  options: --walk-s S (window length; default 20), --replay-dir D (cells whose name starts with rp_: walk-s per run from
  D/<run>.json's last time)"""
import glob
import json
import os
import sys

import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(H, "..", "straight-stability-20261123"))
import straight_stability as ss  # noqa: E402

SLOW = 0.3


def slow(t, x, half=SLOW, diff=True):  # summarize.slow, copied (summarize.py reads res.json at import)
    t, x = np.asarray(t, float), np.asarray(x, float)
    lo = np.searchsorted(t, t - half)
    hi = np.clip(np.searchsorted(t, t + half, side="right") - 1, 0, len(t) - 1)
    if diff:
        dt = t[hi] - t[lo]
        return np.where(dt > 0.3, (x[hi] - x[lo]) / np.where(dt > 0, dt, 1), np.nan)
    c = np.concatenate([[0], np.cumsum(x)])
    return (c[hi + 1] - c[lo]) / (hi - lo + 1)


def lag_pairs(d, L=0.4):
    t, y = np.asarray(d["_t"], float), np.asarray(d["_y"], float)
    tu = np.asarray(d["_tu"], float)
    if not np.isfinite(tu).any():
        return None
    sr = slow(t, y)
    st = slow(t, np.nan_to_num(tu, nan=np.nanmean(tu)), diff=False)
    n = int(round(L / 0.02))
    if len(t) <= n + 20:
        return None
    a, b = st[:len(st) - n], sr[n:]
    ok = np.isfinite(a) & np.isfinite(b)
    return a[ok] - a[ok].mean(), b[ok] - b[ok].mean()


def slope(pairs):
    pairs = [p for p in pairs if p is not None]
    if not pairs:
        return None, None
    X = np.concatenate([p[0] for p in pairs])
    Y = np.concatenate([p[1] for p in pairs])
    if np.std(X) < 1e-6:
        return None, None
    return float(np.polyfit(X, Y, 1)[0]), float(np.corrcoef(X, Y)[0, 1])


def stat(v):
    v = [x for x in v if x is not None and np.isfinite(x)]
    if not v:
        return None
    return dict(mean=round(float(np.mean(v)), 2), sd=round(float(np.std(v, ddof=1)), 2) if len(v) > 1 else None,
                med=round(float(np.median(v)), 2), n=len(v))


def cell(name, walk_s, replay_dir):
    runs = []
    pat = name if "/" in name else os.path.join(H, "ticks", f"{name}_s*.jsonl")  # a path glob reads earlier runs
    for p in sorted(glob.glob(pat)):
        ws = walk_s
        if replay_dir and name.startswith("rp_"):
            rj = json.load(open(os.path.join(replay_dir, name[3:].split("__")[0] + ".json")))
            ws = rj[-1][0] + 0.02
        w = {d["window"]: d for d in ss.sim_log(p, ws)}
        if not w:
            runs.append(dict(log=os.path.basename(p), fell_before_50_ticks=True))
            continue
        row = dict(log=os.path.basename(p))
        for lab, d in w.items():
            sr = slow(d["_t"], d["_y"])
            pr = lag_pairs(d)
            s1, r1 = slope([pr])
            row[lab] = dict(dur=d["dur"], j3=d.get("j3"), jall=d.get("jall"), slow_sd=round(float(np.nanstd(sr)), 2),
                            yaw_sd=d.get("yaw_sd"), yaw_mean=d.get("yaw_mean"), turn_sd=d.get("turn_sd"),
                            turn_peak=d.get("turn_peak"), frac_gt035=d.get("frac_turn_gt035"),
                            frac_clamp=d.get("frac_turn_ge1"), roll_sd=d.get("roll_sd"), pitch_sd=d.get("pitch_sd"),
                            slope_run=None if s1 is None else round(s1, 1))
            row[lab]["_pairs"] = pr
        runs.append(row)
    out = dict(cell=name, n_runs=len(runs))
    for lab in ("whole", "first5"):
        R = [r[lab] for r in runs if lab in r]
        if not R:
            continue
        s, r = slope([x["_pairs"] for x in R])
        out[lab] = dict(slope_pooled=None if s is None else round(s, 1), r_pooled=None if r is None else round(r, 2),
                        **{k: stat([x.get(k) for x in R]) for k in ("slope_run", "slow_sd", "j3", "jall", "yaw_sd",
                                                                    "turn_sd", "turn_peak", "frac_gt035",
                                                                    "frac_clamp", "roll_sd", "pitch_sd", "dur")})
    for r in runs:
        for lab in ("whole", "first5"):
            if lab in r:
                r[lab].pop("_pairs", None)
    out["runs"] = runs
    return out


def main():
    a = sys.argv[1:]
    walk_s, replay_dir = 20.0, None
    if "--walk-s" in a:
        i = a.index("--walk-s")
        walk_s = float(a[i + 1])
        del a[i:i + 2]
    if "--replay-dir" in a:
        i = a.index("--replay-dir")
        replay_dir = a[i + 1]
        del a[i:i + 2]
    outp, cells = a[0], a[1:]
    res = {c: cell(c, walk_s, replay_dir) for c in cells}
    old = json.load(open(outp)) if os.path.exists(outp) else {}
    old.update(res)
    json.dump(old, open(outp, "w"), indent=1)
    for c, o in res.items():
        w, f = o.get("whole", {}), o.get("first5", {})
        g = lambda d, k: (d.get(k) or {}).get("mean")  # noqa: E731
        gs = lambda d, k: (d.get(k) or {}).get("sd")  # noqa: E731
        print(f"{c}: n {o['n_runs']} | whole slope {w.get('slope_pooled')} (run sd {gs(w, 'slope_run')}) "
              f"slow_sd {g(w, 'slow_sd')}+-{gs(w, 'slow_sd')} | first5 slope {f.get('slope_pooled')} slow_sd "
              f"{g(f, 'slow_sd')}+-{gs(f, 'slow_sd')} j3 {g(f, 'j3')}+-{gs(f, 'j3')} clamp {g(w, 'frac_clamp')} "
              f">0.35 {g(w, 'frac_gt035')} turn_sd {g(w, 'turn_sd')}", flush=True)


if __name__ == "__main__":
    main()
