#!/usr/bin/env python3
"""N1 incentive audit: what standing still earns against following, per near press cycle, under the near_pose reward
(2.0 exp(-d^2/0.03^2) + 1.0 exp(-yaw^2/0.10^2) per s) and the stock tracking terms (2.0 exp(-ev^2/0.1), 2.0
exp(-ew^2/0.5) per s). Holds U(0.4, 1.6) s, dwell U(0.5, 2.0) s, command smoothing tau 0.09 s."""
import numpy as np

rng = np.random.default_rng(0)
N, DT, TAU = 20000, 0.02, 0.09
SP, SY = 0.03, 0.10


def cycle(kind):
    h = rng.uniform(0.4, 1.6)
    dw = rng.uniform(0.5, 2.0)
    v = dict(fwd=rng.uniform(0.04, 0.12), side=rng.uniform(0.04, 0.10), turn=rng.uniform(0.15, 0.50))[kind]
    t = np.arange(0, h + dw, DT)
    want = np.where(t < h, v, 0.0)
    d = np.zeros_like(t)  # delivered (smoothed) command
    for i in range(1, len(t)):
        d[i] = d[i - 1] + (DT / TAU) * (want[i] - d[i - 1]) if TAU > DT else want[i]
    tgt = np.cumsum(d) * DT
    T = h + dw
    if kind == "turn":
        # standing: the in-place law asks vth + 3 err, the target runs ahead of the request; lower bound on the error
        stand_near = 2.0 * T + np.sum(np.exp(-tgt ** 2 / SY ** 2)) * DT
        stand_stock = 2.0 * T + np.sum(2.0 * np.exp(-d ** 2 / 0.5)) * DT
    else:
        stand_near = np.sum(2.0 * np.exp(-tgt ** 2 / SP ** 2)) * DT + 1.0 * T
        stand_stock = np.sum(2.0 * np.exp(-d ** 2 / 0.1)) * DT + 2.0 * T
    follow_near, follow_stock = 3.0 * T, 4.0 * T
    return T, tgt[-1], stand_near, follow_near, stand_stock, follow_stock, h


for kind in ("fwd", "side", "turn"):
    r = np.array([cycle(kind) for _ in range(N)])
    T, tgt, sn, fn, ss, fs, h = r.T
    unit = "rad" if kind == "turn" else "m"
    print(f"{kind}: cycle {T.mean():.2f} s, target mean {tgt.mean():.3f} {unit} (p10 {np.percentile(tgt, 10):.3f}, "
          f"p50 {np.percentile(tgt, 50):.3f}, p90 {np.percentile(tgt, 90):.3f}); near_pose per cycle: standing "
          f"{sn.mean():.2f} vs following {fn.mean():.2f} (gap {(fn - sn).mean() / T.mean():.2f} per s); stock tracking "
          f"per cycle: standing {ss.mean():.2f} vs following {fs.mean():.2f} (gap {(fs - ss).mean() / T.mean():.3f} per s)")
    if kind != "turn":
        print(f"   share of targets <= 0.03 m: {(tgt <= 0.03).mean():.3f}; <= 0.06 m: {(tgt <= 0.06).mean():.3f}")
