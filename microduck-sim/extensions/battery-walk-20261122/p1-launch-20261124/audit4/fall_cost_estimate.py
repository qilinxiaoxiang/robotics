#!/usr/bin/env python3
"""ESTIMATE of the first-episode value with a one-off cost c per first fall, from the saved audit4 rows (on4).

The rows hold, per policy, the first-episode value V (W0), the number of (env, offset) pairs, the number of envs
whose first episode ended in a fall, and the alive share; they do NOT hold per-env fall ticks (pack_frozen_screen.py
now saves first_fall_ticks and first_episode_fall_discount D for later runs, where V(c) = V - c x D exactly).
Estimate: D = falls x E[K(T) | T < 20 s] / pairs, K(T) = sum over offsets s = 0, 0.5, ... 14 s with s <= T of
gamma^((T - s)/dt). First-fall time T per policy is modelled as exponential, rate fitted so that E[min(T, 20 s)] /
20 s equals the measured alive share. Bounds: K from the same model with offsets taken at the far (K low) or near
(K high) end of each 0.5 s interval, i.e. the fall a whole interval later or at the offset itself.

  python3 fall_cost_estimate.py out/incentive_w4.json
"""
import json
import math
import sys

DT, GAMMA, H = 0.02, 0.99, 20.0
OFFS = [0.5 * i for i in range(29)]
COSTS = (2, 5, 10, 20, 40)
WALKER = "off1_5250"
NAMES = {"off1_6000": "stander", "off1_5250 fed vx 0.04": "creep", "off1_5250 fed vx 0.6": "lunge 0.6",
         "off1_5250 fed vx 1": "lunge 1.0"}
DECIDE = ("stander", "creep", "lunge 0.6")
LINE = 0.85


def fit_rate(alive):
    lo, hi = 1e-6, 50.0
    for _ in range(200):
        mid = (lo + hi) / 2
        share = (1 - math.exp(-H * mid)) / (H * mid)
        lo, hi = (mid, hi) if share > alive else (lo, mid)
    return (lo + hi) / 2


def k_of(t, shift=0.0):
    return sum(GAMMA ** (max(0.0, t - s + shift) / DT) for s in OFFS if s <= t)


def mean_k(rate, shift=0.0, n=4000):
    num = den = 0.0
    for i in range(n):
        t = (i + 0.5) * H / n
        w = rate * math.exp(-rate * t)
        num += w * k_of(t, shift)
        den += w
    return num / den


def main():
    rows = [json.loads(x) for x in open(sys.argv[1]) if x.strip()]
    by = {r["policy"]: r for r in rows if r.get("gate_mode") == "on4"}
    est = {}
    for p, r in by.items():
        lam = fit_rate(r["alive_share"])
        ks = {"mid": mean_k(lam), "low": mean_k(lam, shift=0.5), "high": mean_k(lam, shift=-0.5)}
        est[p] = dict(V=r["first_episode_value"]["W0"], D={k: r["falls_first_episode"] * v / r["first_episode_value_pairs"]
                                                           for k, v in ks.items()},
                      falls=r["falls_first_episode"], implied_falls=round(256 * (1 - math.exp(-H * lam))),
                      K=ks["mid"])
    out = []
    for p, e in est.items():
        out.append(f"  {NAMES.get(p, p):10s} V {e['V']:6.2f} falls {e['falls']:3d} (model {e['implied_falls']:3d}) "
                   f"K {e['K']:.2f} D {e['D']['mid']:.4f} [{e['D']['low']:.4f}, {e['D']['high']:.4f}]")
    chosen = {}
    for band in ("mid", "low", "high"):
        best = None
        for c in COSTS:
            vw = est[WALKER]["V"] - c * est[WALKER]["D"][band]
            sh = {NAMES[p]: (est[p]["V"] - c * est[p]["D"][band]) / vw if vw > 0 else float("nan") for p in NAMES}
            ok = vw > 0 and all(sh[n] <= LINE for n in DECIDE)
            if band == "mid":
                out.append(f"  c {c:3d}: walker V {vw:6.2f} | " + ", ".join(f"{n} {v:.3f}" for n, v in sh.items())
                           + (" -> meets line" if ok else (" -> walker value <= 0" if vw <= 0 else " -> fails")))
            if ok and best is None:
                best = c
        chosen[band] = best
        # continuous threshold for lunge 0.6 against the walker
        a, b = est["off1_5250 fed vx 0.6"], est[WALKER]
        cstar = (a["V"] - LINE * b["V"]) / (a["D"][band] - LINE * b["D"][band])
        s, cmax = est["off1_6000"], (s_ := None)
        cmax = (LINE * b["V"] - s["V"]) / (LINE * b["D"][band] - s["D"][band])
        out.append(f"  band {band}: lunge 0.6 reaches 0.85 at c = {cstar:.1f}; stander stays <= 0.85 up to c = "
                   f"{cmax:.1f}; smallest listed c meeting the line: {best}")
    print("\n".join(out))


if __name__ == "__main__":
    main()
