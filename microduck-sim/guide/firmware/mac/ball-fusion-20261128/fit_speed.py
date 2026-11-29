"""Fit the command speed prior (mean and spread, per command class) from the robot moves whose translation is known.

Truth (2026-11-28 robot record, 918 g body, bw-q-lean-imu / bw-s3-wh-2):
  - the five moves of move-scatter/moves_final.json with "lm": the ball seen standing before and after the move
    (dx, dy = the body's displacement in its start frame)
  - FINDINGS.md section 1, quoted values without an "lm" row: the second face turn (2.98 s, k 42) "walked about 10 cm
    toward the ball"; "A 1.4 s creep moved 7 to 8 cm"; the e2ec step backs (prim back, src e2ecdiag) "did not retreat"
Model: d = v * dur along the body's forward axis. ball_fusion's speed follows the command with a first-order lag
(time constant tau): the onset loses what the coast after the command gives back, so the distance is v * dur. tau is
the median first foot lift after the command (moves_final.json first_lift: forward 0.47-0.58 s, back 0.36-0.53 s)
taken as the lag. The fit gives v's mean and sd per class (forward vx > 0, back vx < 0, turn vx 0
with vtheta) and the sideways sd per second of the move, pooled. With 2 to 7 moves per class the sds are floored at
SD_FLOOR.

    python3 fit_speed.py      -> speed_fit.json beside this file
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MOVES = os.path.join(HERE, "..", "..", "..", "..", "extensions", "battery-walk-20261122", "near-ball-20261128",
                     "robot-20261128", "move-scatter", "moves_final.json")
SD_FLOOR = 0.015


def cls(vx, vth):
    return "forward" if vx > 0 else "back" if vx < 0 else "turn" if vth else "stand"


def main():
    moves = json.load(open(MOVES))
    rows = []
    for m in moves:
        if m.get("lm"):
            rows.append(dict(k=m["k"], cls=cls(m["vx"], m["vth"]), dur=m["dur"], dx=m["lm"]["dx"], dy=m["lm"]["dy"],
                             src="moves_final lm"))
    k42 = next(m for m in moves if m["k"] == 42)
    rows.append(dict(k=42, cls="turn", dur=k42["dur"], dx=0.10, dy=None, src="FINDINGS: about 10 cm toward the ball"))
    rows.append(dict(k=None, cls="forward", dur=1.4, dx=0.075, dy=None, src="FINDINGS: a 1.4 s creep moved 7 to 8 cm"))
    for m in moves:
        if m["src"] == "e2ecdiag" and m["prim"] == "back" and not m.get("lm"):
            rows.append(dict(k=m["k"], cls="back", dur=m["dur"], dx=0.0, dy=None,
                             src="FINDINGS: no e2ec step back retreated"))
    fit = {}
    for c in ("forward", "back", "turn"):
        vs = [r["dx"] / r["dur"] for r in rows if r["cls"] == c]
        fit[c] = dict(n=len(vs), v=[round(v, 4) for v in vs], mean=round(float(np.mean(vs)), 4),
                      sd=round(max(SD_FLOOR, float(np.std(vs, ddof=1)) if len(vs) > 1 else SD_FLOOR), 4))
    side = [abs(r["dy"]) / r["dur"] for r in rows if r["dy"] is not None and r["dur"] > 0.3]
    fit["side_sd"] = round(max(SD_FLOOR, float(np.sqrt(np.mean(np.square(side))))), 4)
    lifts = [m["first_lift"][1] for m in moves if m.get("first_lift") and m["first_lift"][1] and m["vx"] and m["dur"] > 0.5]
    fit["tau_s"] = round(float(np.median(lifts)), 3)
    fit["first_lift_s"] = dict(n=len(lifts), min=round(min(lifts), 3), max=round(max(lifts), 3))
    out = dict(model="d = v * dur; speed lag tau = median first foot lift", rows=rows, fit=fit)
    with open(os.path.join(HERE, "speed_fit.json"), "w") as f:
        json.dump(out, f, indent=1)
    for c, v in fit.items():
        print(c, v)


if __name__ == "__main__":
    main()
