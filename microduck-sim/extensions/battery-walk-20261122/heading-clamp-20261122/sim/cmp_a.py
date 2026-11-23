import json, os, sys
base = os.path.expanduser("~/code/hdg1122")
names = ["w30_s0", "w30_s1", "w30_tq+010", "w30_tq-010", "w30_tq+020", "w25_tq+010", "arc_r", "spin_r", "spin_l", "spin_r_tq"]
keys = ("dist_x", "yaw_walk_deg", "path_m", "fell_at", "max_tilt", "turn_mean", "action_jumps")
for n in names:
    for lab in ("before2", "after_a"):
        p = os.path.join(base, lab, n + ".out")
        try:
            d = json.loads(open(p).read().strip().splitlines()[-1])
            print(f"{n:12s} {lab:7s}", " ".join(f"{k}={d.get(k)}" for k in keys))
        except Exception as e:
            print(f"{n:12s} {lab:7s} missing ({type(e).__name__})")
