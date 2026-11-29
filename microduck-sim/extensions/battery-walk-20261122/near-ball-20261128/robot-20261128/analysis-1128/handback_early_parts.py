"""Which input makes the walking policy's first action large at the best early row of each pick (handback_early.json
best_rows_before_rebow min_dev_at): handback_replay's counterfactuals at that row, one input group at a time from the
trial's quiet stand (gravity+gyro, the pick's last action, leg joint positions+velocities), max leg |a - a_stand| (rad).
Run after handback_early.py: <venv python> handback_early_parts.py --cache eps.pkl. Output: handback_early_parts.json."""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import handback as hb  # noqa: E402
import handback_early as he  # noqa: E402
import handback_replay as hr  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache", default=None)
    a = ap.parse_args()
    res = json.load(open(os.path.join(HERE, "handback_early.json")))
    best = {b["stamp"]: b for b in res["best_rows_before_rebow"]}
    eps = he.load_episodes(a.cache)
    trials = {x["stamp"]: x for x in hb.trials()}
    rp = he.Replay()
    run = lambda o: rp.sess.run(None, {rp.sess.get_inputs()[0].name: o[None]})[0][0]  # noqa: E731
    out = []
    for e in eps:
        stamp = next((k for k, x in trials.items() if x["t0"] <= e["t0"] <= x["t1"]), None) or f"untracked-{e['t0']:.1f}"
        b = best.get(stamp)
        if not b or b["min_dev_at"] is None:
            continue
        rows = e["rows"]
        a_stand, _ = he.stand_action(e, trials.get(stamp))
        k0 = next(i for i, r in enumerate(rows) if r.get("mode") == "seepick")
        j = min(range(k0, len(rows)), key=lambda i: abs(rows[i]["t"] - rows[k0]["t"] - b["min_dev_at"]))
        ref = [r for r in rows if r["t"] < e["t0"] and r.get("mode") == "walk" and r.get("action")][:25]
        last = next(rows[i]["action"] for i in range(j - 1, -1, -1) if rows[i].get("action") is not None)
        p = hr.parts(rows[j], last, rp.default, head_override=np.zeros(4))
        ps = hr.parts(ref[-1], a_stand, rp.default, head_override=np.zeros(4))
        ps["last"] = a_stand
        legs = np.isin(np.arange(14), hr.LEG_K)

        def dev(**sub):
            pp = dict(p, **sub)
            return round(float(np.max(np.abs((run(hr.obs_of(pp)) - a_stand)[hr.LEG_K]))), 3)
        out.append(dict(stamp=stamp, hold=b["hold"], at_s=b["min_dev_at"], as_is=dev(),
                        stand_gravity=dev(grav=ps["grav"], gyro=ps["gyro"]), stand_last_action=dev(last=a_stand),
                        stand_leg_joints=dev(qpos=np.where(legs, ps["qpos"], p["qpos"]), qvel=np.where(legs, ps["qvel"], p["qvel"])),
                        stand_last_and_joints=dev(last=a_stand, qpos=np.where(legs, ps["qpos"], p["qpos"]),
                                                  qvel=np.where(legs, ps["qvel"], p["qvel"])),
                        last_action_leg_max=round(float(np.max(np.abs((np.array(last) - a_stand)[hr.LEG_K]))), 3)))
    with open(os.path.join(HERE, "handback_early_parts.json"), "w") as f:
        json.dump(out, f, indent=1)
    for r in out:
        print(r)


if __name__ == "__main__":
    main()
