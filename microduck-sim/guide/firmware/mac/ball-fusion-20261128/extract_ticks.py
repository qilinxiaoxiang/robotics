"""Cut the brain ticks the replay needs out of the 2026-11-28 move-scatter merge into data/ticks.npz (committed).

Source: merged.npz of the near-ball move-scatter analysis (brain tick slices copied off the A7Z by that session; the
raw brain logs stay on the robot). Kept: the e2ec diagnostic run (both seepick attempts a1, a2 with recorded frames)
and a window around each of the five move-scatter moves whose translation the standing camera measured
(move-scatter/moves_final.json "lm"). Per tick: t, src, q (14, walk_brain.NAMES order), gb, gyro_body, quat (raw
BNO085), acc (raw BNO085 accelerometer, sensor frame, m/s^2, gravity included), cmd (vx, vy, vtheta, for_s), mode,
yaw (body heading, rad: walk_brain.yaw_of(body_quat(quat)), the brain's own), names (the q order, walk_brain.NAMES).

    python3 extract_ticks.py [MERGED_NPZ]
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = sys.argv[1] if len(sys.argv) > 1 else ("/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/"
                                             "7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/move-scatter/merged.npz")
MOVES = os.path.join(HERE, "..", "..", "..", "..", "extensions", "battery-walk-20261122", "near-ball-20261128",
                     "robot-20261128", "move-scatter", "moves_final.json")


def main():
    z = np.load(SRC)
    keep = z["src"] == "e2ecdiag"
    for m in json.load(open(MOVES)):
        if m.get("lm"):
            a, b = m["lm"]["b0"]["t"] - 2.0, m["lm"]["b1"]["t"] + 1.0
            keep |= (z["src"] == m["src"]) & (z["t"] >= a) & (z["t"] <= b)
    out = {k: z[k][keep] for k in ("t", "src", "q", "gb", "gyro", "quat", "acc", "cmd", "mode")}
    o = np.argsort(out["t"], kind="stable")
    out = {k: v[o] for k, v in out.items()}
    sys.path.insert(0, os.path.join(HERE, ".."))
    from walk_brain import NAMES, body_quat, yaw_of
    out["yaw"] = np.array([yaw_of(body_quat(list(q))) for q in out["quat"]])
    out["names"] = np.array(NAMES)
    os.makedirs(os.path.join(HERE, "data"), exist_ok=True)
    np.savez_compressed(os.path.join(HERE, "data", "ticks.npz"), **out)
    print("ticks", int(keep.sum()), "sources", sorted(set(out["src"])))


if __name__ == "__main__":
    main()
