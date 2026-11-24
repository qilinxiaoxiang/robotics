"""Classify every fall in the sitstand61 sit reads of bw-k1-reads-j (copied to reads-j/).

Read-only: loads the per-tick npz and per-episode json written by skill_reads.py --ticks-out / --episodes-out.
Tick k (0-based) is the state after step k, time (k+1)*dt. Schedule: flag 0 for 0-2 s, flag 1 for 2-6 s, flag 0 for
6-12 s. A fall is the first tick with tilt > 60 deg (skill_reads.py line 242). Signed pitch: + = nose down (forward),
retarget.txt lines 15-18.

Usage: python sit_ref_falls.py  (prints the digest; the caller writes it into sit_ref_falls.txt)
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent / "reads-j"
CASES = [
    ("official body, official conditions", "sit_ref_official_offcond"),
    ("official body, robot conditions", "sit_ref_official"),
    ("current CMU body, robot conditions", "sit_ref_current"),
]
DT = 0.02
SEATED_ALPHA_T = 2.0 + 0.98 * 2.0  # flag up at 2.0 s, alpha slews 1/2 s per s, seated mask alpha >= 0.98 -> 3.96 s


def window(t):
    if t <= 2.0 + 1e-9:
        return "stand0"
    if t <= 6.0 + 1e-9:
        return "sit"
    return "rise"


def knee_state(kn):
    if kn >= 1.0:
        return "seated"
    if kn <= 0.35:
        return "standing"
    return "between"


def main():
    for label, stem in CASES:
        z = np.load(HERE / f"{stem}_ticks.npz")
        eps = json.loads((HERE / f"{stem}_episodes.json").read_text())
        names = [str(x) for x in z["joint_names"]]
        kl, kr = names.index("left_knee"), names.index("right_knee")
        pitch = z["pitch"].astype(np.float32)  # (T, n) deg
        tilt = z["tilt"].astype(np.float32)
        q = z["q"].astype(np.float32)
        knee = 0.5 * (np.abs(q[:, :, kl]) + np.abs(q[:, :, kr]))  # mean |knee| as skill_reads.py line 233
        T, n = pitch.shape
        rate = np.diff(pitch, axis=0, prepend=pitch[:1]) / DT  # deg/s
        fell = z["fell"].astype(bool)
        fall_t = z["fall_t"]
        rows = []
        for i in range(n):
            if not fell[i]:
                continue
            t = float(fall_t[i])
            k = int(round(t / DT)) - 1
            sgn = "forward" if pitch[k, i] > 0 else "backward"
            kb = max(0, k - 15)  # 0.3 s before the fall
            st = knee_state(float(knee[kb, i]))
            # motion of the knees over the 0.5 s before: rising = knee falling by > 0.15 rad, sitting = rising by > 0.15
            k5 = max(0, k - 25)
            dk = float(knee[k, i] - knee[k5, i])
            motion = "folding" if dk > 0.15 else ("unfolding" if dk < -0.15 else "steady")
            after = tilt[k:, i]
            rec = bool((after < 20.0).any())
            # abrupt backward pitch-rate step (a seated_tip kick is -1.5..-3.25 rad/s = -86..-186 deg/s in one tick)
            lo = int(round(SEATED_ALPHA_T / DT)) - 1
            kick_ticks = [kk for kk in range(max(lo, 1), min(k + 1, int(6.0 / DT)))
                          if rate[kk, i] - rate[kk - 1, i] < -70.0]
            ep = eps[i]
            rows.append(dict(env=i, t=t, win=window(t), dir=sgn, pitch=float(pitch[k, i]), knee_before=float(knee[kb, i]),
                             state=st, motion=motion, recovered_below20=rec, end_tilt=float(tilt[-1, i]),
                             kick_t=[round((kk + 1) * DT, 2) for kk in kick_ticks], seated_t=ep.get("first_seated_t_s")))
        print(f"== {label} ({stem}): {len(rows)} falls of {n}")
        for w in ("stand0", "sit", "rise"):
            sub = [r for r in rows if r["win"] == w]
            fw = sum(r["dir"] == "forward" for r in sub)
            states = {s: sum(r["state"] == s for r in sub) for s in ("standing", "between", "seated")}
            mot = {m: sum(r["motion"] == m for r in sub) for m in ("folding", "steady", "unfolding")}
            print(f"  {w}: {len(sub)} falls, forward {fw}, backward {len(sub) - fw}; 0.3 s before: {states}; "
                  f"knees over last 0.5 s: {mot}; tilt back under 20 deg later: {sum(r['recovered_below20'] for r in sub)}")
            if w == "sit":
                pre = [r for r in sub if r["t"] < SEATED_ALPHA_T]
                post = [r for r in sub if r["t"] >= SEATED_ALPHA_T]
                kicked = [r for r in post if r["kick_t"]]
                print(f"    sit split: {len(pre)} before 3.96 s (descent, no seated events possible), {len(post)} after;"
                      f" of those after, {len(kicked)} show an abrupt backward pitch-rate step after 3.96 s")
        for r in rows:
            print(f"   env {r['env']:3d} t {r['t']:5.2f} {r['win']:6s} {r['dir']:8s} pitch {r['pitch']:+6.1f} "
                  f"knee-0.3s {r['knee_before']:.2f} {r['state']:8s} {r['motion']:9s} rec {int(r['recovered_below20'])} "
                  f"end_tilt {r['end_tilt']:5.1f} kick {r['kick_t'][:3]} seated_t {r['seated_t']}")
        # non-fall outcomes, for context
        nf = [e for e in eps if not e["fell"]]
        print(f"  non-fallers {len(nf)}: rise_end_tilt>=20: {sum(e['rise_end_tilt'] >= 20 for e in nf)}, "
              f"rise_end_z<0.10: {sum(e['rise_end_z'] < 0.10 for e in nf)}, handoff: "
              f"{sum(e.get('handoff_t_s') is not None for e in nf)}")
        # backward kick signature in non-fallers too (is the detector seeing kicks at all?)
        lo = int(round(SEATED_ALPHA_T / DT)) - 1
        nk = 0
        for i in range(n):
            if fell[i] and fall_t[i] < SEATED_ALPHA_T:
                continue
            hi = int(6.0 / DT) if not fell[i] else min(int(6.0 / DT), int(round(float(fall_t[i]) / DT)))
            if any(rate[kk, i] - rate[kk - 1, i] < -70.0 for kk in range(lo, hi)):
                nk += 1
        print(f"  envs alive after 3.96 s with an abrupt backward pitch-rate step in 3.96-6 s: {nk}")
        print()


if __name__ == "__main__":
    main()
