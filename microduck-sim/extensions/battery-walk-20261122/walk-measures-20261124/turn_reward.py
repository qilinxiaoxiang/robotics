"""What the training's turn-tracking reward pays for the turns the robot really made. MacBook, read-only.
Usage: ~/.venvs/microduck-dyn/bin/python turn_reward.py CACHE_DIR > turn_reward.txt

The term (mjlab tasks/velocity/mdp/rewards.py track_angular_velocity, weight 2.0, std^2 = 0.5 in
microduck_velocity_env_cfg.py line 345), per control tick:
    exp(-((cmd_wz - wz)^2 + wx^2 + wy^2) / std^2)      with the body's own angular velocity (rad/s)
Here it is evaluated on the logged gyro_body of turn-in-place presses (vx 0, vy 0, |vtheta| 0.5; same press rule and
1.0 s head cut as walk_measures.py), raw 47 Hz rows, for the training width 0.5 and for narrower widths.
"yaw only" drops wx and wy. "cycle mean" replaces wz, wx, wy by their mean over one gait cycle (centred window of that
policy's own cycle length) before the exponential. "slow rows" are rows whose 0.2 s yaw rate is under a quarter of the
press mean (the stutter measure of walk_measures.py)."""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from walk_measures import POL, load, presses  # noqa: E402

WIDTHS = (0.5, 0.2, 0.1, 0.05)
CMD = 0.5


def smooth(t, x, half):
    lo = np.searchsorted(t, t - half)
    hi = np.searchsorted(t, t + half, side="right")
    cs = np.concatenate([[0.0], np.cumsum(x)])
    return (cs[hi] - cs[lo]) / (hi - lo)


def main():
    cache = sys.argv[1]
    here = os.path.dirname(os.path.abspath(__file__))
    R = json.load(open(os.path.join(here, "walk_measures.json")))
    print("Reference values of the term (yaw only): steady turn at the command 1.00; "
          + "; ".join(f"width {w}: standing still {np.exp(-CMD ** 2 / w):.2f}, quarter speed "
                      f"{np.exp(-(0.75 * CMD) ** 2 / w):.2f}" for w in WIDTHS))
    for g in POL:
        pol = load(cache, g)
        cyc = (R.get(g) or {}).get("cycle")
        if not pol or not cyc:
            continue
        Z, XY, ZC, XYC, SLOW, secs, n = [], [], [], [], [], 0.0, 0
        for _f, d in pol:
            for c, k in presses(d):
                if not (c[0] == 0 and c[1] == 0 and abs(abs(c[2]) - CMD) < 0.01):
                    continue
                sg = np.sign(c[2])
                t = d["t"][k]
                gy = d["gyro"][k]
                if np.isnan(gy).any():
                    continue
                wz = gy[:, 2] * sg
                Z.append((CMD - wz) ** 2)
                XY.append(gy[:, 0] ** 2 + gy[:, 1] ** 2)
                h = cyc / 2
                ZC.append((CMD - smooth(t, wz, h)) ** 2)
                XYC.append(smooth(t, gy[:, 0], h) ** 2 + smooth(t, gy[:, 1], h) ** 2)
                ws = smooth(t, wz, 0.1)
                SLOW.append(ws < 0.25 * ws.mean())
                secs += t[-1] - t[0]
                n += 1
        if not Z:
            print(f"{g:15s} no turn presses")
            continue
        Z, XY, ZC, XYC, SLOW = map(np.concatenate, (Z, XY, ZC, XYC, SLOW))
        print(f"{g:15s} {secs:5.1f} s, {n} presses, cycle {cyc:.3f} s, slow rows {SLOW.mean():.2f}, "
              f"yaw-rate sd {np.sqrt(np.mean(Z) - (CMD - (CMD - np.sqrt(Z)).mean()) ** 2) if False else np.std(CMD - np.sign(1) * np.sqrt(Z)):.2f}")
        for w in WIDTHS:
            full = np.exp(-(Z + XY) / w)
            yaw = np.exp(-Z / w)
            cm = np.exp(-(ZC + XYC) / w)
            cmy = np.exp(-ZC / w)
            print(f"    width {w:<4}: per tick full {full.mean():.3f} | yaw only {yaw.mean():.3f} "
                  f"(slow rows {yaw[SLOW].mean():.3f}, other rows {yaw[~SLOW].mean():.3f}) | "
                  f"cycle mean full {cm.mean():.3f} | cycle mean yaw only {cmy.mean():.3f}")
        print(f"    mean squared errors (rad/s)^2: yaw {Z.mean():.3f}, roll+pitch rates {XY.mean():.3f}; "
              f"after cycle mean: yaw {ZC.mean():.3f}, roll+pitch {XYC.mean():.4f}")
        # Pollen's own averaged form (mdp.py head_pose_bias_penalty): L1 on a causal exponential average of the error.
        line = []
        for tau in (0.25, 0.5, 1.0):
            vals = []
            for _f, d in pol:
                for c, k in presses(d):
                    if not (c[0] == 0 and c[1] == 0 and abs(abs(c[2]) - CMD) < 0.01):
                        continue
                    t = d["t"][k]
                    e = CMD - d["gyro"][k][:, 2] * np.sign(c[2])
                    if np.isnan(e).any():
                        continue
                    m, out = 0.0, np.empty(len(e))
                    for i in range(len(e)):
                        a = 0.0 if i == 0 else 1.0 - np.exp(-(t[i] - t[i - 1]) / tau)
                        m = e[0] if i == 0 else m + a * (e[i] - m)
                        out[i] = abs(m)
                    vals.append(out[t - t[0] >= 2 * tau])
            v = np.concatenate(vals) if vals else np.array([np.nan])
            line.append(f"tau {tau} s: {np.nanmean(v):.3f}")
        print("    mean |exponential average of the yaw error| (rad/s; 0 = steady at the command; standing still 0.50): "
              + ", ".join(line))


if __name__ == "__main__":
    main()
