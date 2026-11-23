"""Case M (run_gate_ablation.sh: 7.2 V, gyro 0.20, drop 0.036, friction 1.25, vel noise 0.26, vx 0.25 direct start
at 6 s, walk 20 s, 6 seeds): action jumps per s over the first 3 s of the walk, next to the whole-walk number the case
was scored on (noisy_check's jumps_cmd_s). Review item 4 of S2 review_20261123_1545.

The first-3-s number uses the robot trial's own definition: fall_anatomy.first_metrics(rows, t0, t_lim, robot=False),
as s1_trial.py calls it per press (t0 = the walk command, here 6.0 s; t_lim = fall - LEAD_END when the run fell);
a jump is a tick-to-tick action change over 0.5 rad on any joint (fall_anatomy.jumps_per_s).

Runs on the Mac mini (read-only, streamed):
  PYTHONPATH=<E>/fall-anatomy-20261123:<E> python jumps_first3s.py <E>/s1-sim-screen-20261123
"""
import json
import os
import statistics
import sys

import fall_anatomy as fa

CASES = (("walk61", "bw-s1-ref-walk61_FOg20cell"), ("S1 seed 1", "bw-s1-cur-s1_FMg20cell"),
         ("S1 seed 2", "bw-s1-cur-s2_FPg20cell"))
WALK_AT = 6.0


def last_json(path):
    out = None
    for line in open(path):
        if line.startswith("{"):
            try:
                out = json.loads(line)
            except ValueError:
                pass
    return out


def main(screen):
    for label, stem in CASES:
        first, whole = [], []
        for k in range(6):
            res = last_json(os.path.join(screen, "fa_out", f"{stem}_s{k}.out"))
            fell = res.get("fell_at")
            lim = fell - fa.LEAD_END if fell is not None else float("inf")
            rows = []
            with open(os.path.join(screen, "fa_ticks", f"{stem}_s{k}.jsonl")) as f:
                for raw in f:
                    r = json.loads(raw)
                    if WALK_AT - 0.1 <= r["t"] <= WALK_AT + fa.FIRST_S + 0.1:
                        rows.append(r)
            m = fa.first_metrics(rows, WALK_AT, lim, robot=False)
            first.append(m.get("jumps_s"))
            whole.append(res.get("jumps_cmd_s"))
            print(json.dumps(dict(policy=label, seed=k, fell_at=fell, first_s=m.get("first_s"),
                                  jumps_s_first3=m.get("jumps_s"), jumps_s_whole_walk=res.get("jumps_cmd_s"))))
        f3 = [x for x in first if x is not None]
        print(json.dumps(dict(policy=label, median_first3=statistics.median(f3) if f3 else None,
                              median_whole_walk=statistics.median([x for x in whole if x is not None]),
                              first3=first, whole_walk=whole)))


if __name__ == "__main__":
    main(sys.argv[1])
