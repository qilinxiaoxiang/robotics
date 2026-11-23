"""What the brain's heading loop feeds the policy as its turn input, per walk-mode segment of a robot brain log.

    python3 heading_table.py LOG.jsonl [more logs ...]          per-segment lines and a per-log summary
    python3 heading_table.py --summary LOG.jsonl [...]          summary only (for the long 650 mAh logs)

walk_brain.py (walk mode): turn = clip(yaw_trim + vtheta + HEADING_KP x heading error + HEADING_KI x integral, +-2.0)
while walking (vx or vy set); clip(vtheta + KP x error, +-spin_max) for a turn in place. The log row carries "turn"
(the policy's yaw-rate command, obs "command"[2]) and "yaw_trim"; cmd.vtheta is Shawn's. Per segment (walk or turn,
c1_robot_vs_sim.robot_segments): commanded vtheta, the trim at its start, the heading-loop part (turn - vtheta - trim
while walking, turn - vtheta in place), the turn input's mean over the first 1 s and the whole segment, its largest
magnitude, the share of ticks with |turn| >= 1.0, the measured yaw rate (gyro z) over the first 1 s and the whole
segment, and the fall. For a fall, |turn| over the 0.5 s before it.
"""
import math
import os
import sys

import numpy as np

W = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, W)
import c1_robot_vs_sim as C  # noqa: E402


def seg_heading(s):
    R = s["rows"]
    t = np.array([r["t"] for r in R], float) - R[0]["t"]
    vx, vy, vth = s["cmd"]
    turn = np.array([r.get("turn") if r.get("turn") is not None else np.nan for r in R], float)
    trim = np.array([r.get("yaw_trim") if r.get("yaw_trim") is not None else np.nan for r in R], float)
    walking = math.hypot(vx, vy) > 1e-3
    loop = turn - vth - (trim if walking else 0.0)
    gz = np.degrees(np.array([(r.get("gyro_body") or [0, 0, 0])[2] for r in R], float))
    k1 = t < 1.0
    d = dict(kind="walk" if walking else "turn", vth=vth, trim0=float(trim[0]) if not np.isnan(trim[0]) else None,
             turn1=float(np.nanmean(turn[k1])), turn=float(np.nanmean(turn)), turn_max=float(np.nanmax(np.abs(turn))),
             big=float(np.nanmean(np.abs(turn) >= 1.0)), loop1=float(np.nanmean(loop[k1])), loop=float(np.nanmean(loop)),
             yaw1=float(gz[k1].mean()), yaw=float(gz.mean()), dur=s["dur"], fall=s["fall"])
    if s["fall"]:
        kf = t >= s["fall"]["t"] - 0.5
        d["turn_pre_fall"] = float(np.nanmean(np.abs(turn[kf]))) if kf.any() else None
    return d


def table(path):
    out = []
    for s in C.robot_segments(path, keep_rows=True):
        if s["cls"] in ("walk", "turn"):
            out.append(seg_heading(s))
    return out


def main():
    args = sys.argv[1:]
    only_sum = args and args[0] == "--summary"
    if only_sum:
        args = args[1:]
    for p in args:
        D = table(p)
        print(f"== {os.path.basename(p)}: {len(D)} walk/turn segments")
        if not only_sum:
            for d in D:
                fl = f" FALL {d['fall']['t']:.1f}s {d['fall']['dir']} |turn| last 0.5s {d['turn_pre_fall']:.2f}" if d["fall"] else ""
                print(f"  {d['kind']} vth {d['vth']:+.2f} trim {d['trim0'] if d['trim0'] is None else round(d['trim0'], 2)} "
                      f"{d['dur']:4.1f}s turn 1s {d['turn1']:+.2f} all {d['turn']:+.2f} max {d['turn_max']:.2f} "
                      f">=1 {d['big']:.0%} loop 1s {d['loop1']:+.2f} all {d['loop']:+.2f} yaw 1s {d['yaw1']:+.0f} "
                      f"all {d['yaw']:+.0f} deg/s{fl}")
        for kind in ("walk", "turn"):
            K = [d for d in D if d["kind"] == kind]
            if not K:
                continue
            big = [d for d in K if d["turn_max"] >= 1.0]
            small = [d for d in K if d["turn_max"] < 1.0]
            fb, fs = sum(1 for d in big if d["fall"]), sum(1 for d in small if d["fall"])
            print(f"  {kind}: n {len(K)} falls {sum(1 for d in K if d['fall'])} | |turn| 1st s median "
                  f"{np.median([abs(d['turn1']) for d in K]):.2f} max median {np.median([d['turn_max'] for d in K]):.2f} "
                  f"loop 1st s median {np.median([d['loop1'] for d in K]):+.2f} trim median "
                  f"{np.median([d['trim0'] for d in K if d['trim0'] is not None] or [np.nan]):+.2f} | "
                  f"segments reaching |turn|>=1: {len(big)} ({fb} fell) vs below: {len(small)} ({fs} fell)")


if __name__ == "__main__":
    main()
