"""Turn-replay files for stage Y2: the turn input (trim + heading hold, rad/s) the robot's bw-s1-cur-s2 was fed on the
five straight evening presses of 2026-11-23 (duck_wired_log_app1123-nohip-165437.jsonl, cut 0.4 s before a fall), from
straight-stability-20261123/res_ticks.json group s2_evening. Writes replay/ev<i>.json = [[s from press start, turn], ...]
for brain_sim_check.py --turn-replay, plus replay/index.json; also the seven morning presses (log_trim.jsonl) as replay/am<i>.json (press start, duration, robot slow yaw sd)."""
import json
import os

import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
SS = os.path.join(H, "..", "straight-stability-20261123")
TT = json.load(open(os.path.join(SS, "res_ticks.json")))
RR = json.load(open(os.path.join(SS, "res.json")))
os.makedirs(os.path.join(H, "replay"), exist_ok=True)
idx = []
for i, k, R, pre in [(i, k, RR[g]["presses"], pre) for g, pre in (("s2_evening", "ev"), ("s2_morning", "am"))
                     for i, k in enumerate(TT[g])]:
    t = np.array(k["t"], float)
    tu = np.array([np.nan if v is None else v for v in k["tu"]], float)
    ok = np.isfinite(tu)
    tu = np.interp(t, t[ok], tu[ok])
    json.dump([[round(float(a), 3), round(float(b), 4)] for a, b in zip(t, tu)],
              open(os.path.join(H, "replay", f"{pre}{i}.json"), "w"))
    idx.append(dict(name=f"{pre}{i}", log=k["log"], t0=k["t0"], dur=round(float(t[-1] + 0.02), 2),
                    turn_mean=round(float(tu.mean()), 3), turn_sd=round(float(tu.std()), 3),
                    frac_clamp=round(float(np.mean(np.abs(tu) >= 0.999)), 2),
                    robot_j3=R[i].get("j3"), robot_yaw_deg=R[i].get("yaw_deg")))
json.dump(idx, open(os.path.join(H, "replay", "index.json"), "w"), indent=1)
for d in idx:
    print(d)
