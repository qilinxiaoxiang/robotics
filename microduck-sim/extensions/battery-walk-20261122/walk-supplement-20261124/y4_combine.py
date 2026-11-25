"""Stage Y4 combine: cell.json files of one run -> y4_replay.json and y4_replay.txt, the four pass-line numbers first.

    python y4_combine.py --cells out/cells/bw-y4-1 --stretches out/stretches.json --out-json y4_replay.json \
        --out-txt y4_replay.txt

Pass (TRAIN-CONTRACT.json stage Y4): 17:18:56 log at least 8 of 16 replays fall and at least 3 of every 4 sim falls at
zero command after a release; 17:01:11 burst log at most 2 of 16 fall; back -0.2 under 0.3 swings per s per foot in at
least 12 of 16; back -0.4 base speed between -0.05 and +0.02 m/s in at least 12 of 16. Kill: 17:18:56 falls in fewer
than 3 of 16, or 17:01:11 in more than 8 of 16. Speeds are leg odometry (evening.py's measure, as the robot's numbers);
the sim's true trunk speed is given beside them.
"""
import argparse
import glob
import json
import os

import numpy as np


def load(cells_dir):
    out = {}
    for p in sorted(glob.glob(os.path.join(cells_dir, "*", "cell.json"))):
        c = json.load(open(p))
        out[c["cell"]] = c
    return out


def by_seed(cells, log):
    """seed -> list of (cell, sim measure or None)."""
    S = {}
    for name, c in cells.items():
        if c["log"] != log:
            continue
        for s in c["seeds"]:
            S.setdefault(s["seed"], []).append((name, s["sim"], s["exit"]))
    return S


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cells", required=True)
    ap.add_argument("--stretches", required=True)
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--out-txt", required=True)
    a = ap.parse_args()
    st = {c["cell"]: c for c in json.load(open(a.stretches))["cells"]}
    cells = load(a.cells)
    missing = [k for k in st if k not in cells]
    L = []
    res = dict(cells_expected=sorted(st), cells_found=sorted(cells), cells_missing=missing)

    # (1) 17:18:56
    S = by_seed(cells, "app1124-171856")
    fell_seeds = sum(any(m and m["falls"] for _, m, _ in v) for v in S.values())
    falls = [f for v in S.values() for _, m, _ in v if m for f in m["falls"]]
    zero_after = sum(f["after_release"] and not f["held"] for f in falls)
    held = sum(f["held"] for f in falls)
    n1 = len(S)
    p1 = fell_seeds >= 8 and (len(falls) > 0 and zero_after / len(falls) >= 0.75)
    res["p1_1718"] = dict(seeds=n1, seeds_with_fall=fell_seeds, sim_falls=len(falls), at_zero_after_release=zero_after,
                          while_held=held, share_zero_after_release=round(zero_after / len(falls), 3) if falls else None,
                          robot="4 falls in 4 stretches, 4 of 4 at zero command after a release, 0 while held",
                          pass_line="seeds with a fall >= 8 of 16 and share >= 0.75", met=bool(p1))
    # (2) 17:01:11
    S2 = by_seed(cells, "steprcn030-1124-170111")
    f2 = sum(any(m and m["falls"] for _, m, _ in v) for v in S2.values())
    res["p2_1701"] = dict(seeds=len(S2), seeds_with_fall=f2, robot="0 falls in 384 s",
                          pass_line="seeds with a fall <= 2 of 16", met=bool(len(S2) and f2 <= 2))
    # (3) back -0.2 (17:13:37)
    S3 = by_seed(cells, "steprcn030-1124-171337")
    sw = []
    for v in S3.values():
        b = next((m["back_0.2"] for _, m, _ in v if m and m.get("back_0.2")), None)
        sw.append(None if b is None else b["swings_per_s_foot"])
    rb = next((c["robot"]["back_0.2"] for c in st.values() if c["robot"].get("back_0.2")), None)
    n3 = sum(x is not None and x < 0.3 for x in sw)
    res["p3_back02"] = dict(seeds=len(S3), seeds_measured=sum(x is not None for x in sw), seeds_under_0p3=n3,
                            per_seed_swings=sw, robot=rb, pass_line="under 0.3 swings/s/foot in >= 12 of 16",
                            met=bool(n3 >= 12))
    # (4) back -0.4 (17:18:56)
    v4, t4 = [], []
    for s, v in sorted(S.items()):
        segs = [m["back_0.4"] for _, m, _ in v if m and m.get("back_0.4")]
        if not segs:
            v4.append(None); t4.append(None); continue
        w = np.array([x["dur_s"] for x in segs])
        v4.append(round(float(np.dot(w, [x["odo_v"] for x in segs]) / w.sum()), 4))
        tv = [x["true_v"] for x in segs]
        t4.append(None if any(x is None for x in tv) else round(float(np.dot(w, tv) / w.sum()), 4))
    rb4 = [c["robot"]["back_0.4"] for c in st.values() if c["robot"].get("back_0.4")]
    n4 = sum(x is not None and -0.05 <= x <= 0.02 for x in v4)
    n4t = sum(x is not None and -0.05 <= x <= 0.02 for x in t4)
    res["p4_back04"] = dict(seeds=len(S), seeds_measured=sum(x is not None for x in v4), seeds_in_band_odo=n4,
                            seeds_in_band_true=n4t, per_seed_odo_v=v4, per_seed_true_v=t4, robot=rb4,
                            pass_line="base speed -0.05..+0.02 m/s in >= 12 of 16 (leg odometry)", met=bool(n4 >= 12))
    kill = (n1 and fell_seeds < 3) or (len(S2) and f2 > 8)
    res["kill"] = bool(kill)
    res["verdict"] = ("incomplete: cells missing " + ", ".join(missing)) if missing else (
        "KILL: the sim does not show tonight's failures" if kill else
        "PASS" if all(res[k]["met"] for k in ("p1_1718", "p2_1701", "p3_back02", "p4_back04")) else "not passed")
    # per cell detail beside the robot
    res["cells"] = {}
    for name, c in sorted(cells.items()):
        r = c["robot"]
        zero_sim = [z for s in c["seeds"] if s["sim"] for z in s["sim"]["zero_after_release"]]
        res["cells"][name] = dict(
            log=c["log"], span_s=c["span_s"], wall_s=c["wall_s"], all_ok=c["all_ok"],
            robot_falls=r["falls"], robot_zero_after_release=r["zero_after_release"],
            robot_back=[p for p in r["presses"] if p["kind"] == "back"],
            sim_seeds_with_fall=sum(bool(s["sim"] and s["sim"]["falls"]) for s in c["seeds"]),
            sim_falls=[dict(seed=s["seed"], **f) for s in c["seeds"] if s["sim"] for f in s["sim"]["falls"]],
            sim_guard_stops=[dict(seed=s["seed"], at=s["bsc"]["guard_stop_at"], why=s["bsc"]["guard_why"])
                             for s in c["seeds"] if s["bsc"] and s["bsc"].get("guard_stop_at") is not None],
            sim_zero_after_release_median=None if not zero_sim else dict(
                n=len(zero_sim), jumps_s=float(np.median([z["jumps_s"] for z in zero_sim if z["jumps_s"] is not None])),
                swings_per_s_foot=float(np.median([z["swings_per_s_foot"] for z in zero_sim
                                                   if z["swings_per_s_foot"] is not None])),
                pitch_mean=float(np.median([z["pitch_mean"] for z in zero_sim]))),
            sim_back=[dict(seed=s["seed"], presses=[p for p in s["sim"]["presses"] if p["kind"] == "back"])
                      for s in c["seeds"] if s["sim"]])
    json.dump(res, open(a.out_json, "w"), indent=1)
    p = res
    L.append(f"Stage Y4 replay of the 2026-11-24 evening hand test (rcn030_w918 in walk61 and stand61, 918 g, real case)")
    L.append(f"verdict: {p['verdict']}")
    L.append(f"(1) 17:18:56: {p['p1_1718']['seeds_with_fall']} of {p['p1_1718']['seeds']} seeds fall at least once; "
             f"{p['p1_1718']['at_zero_after_release']} of {p['p1_1718']['sim_falls']} sim falls at zero command after a "
             f"release ({p['p1_1718']['share_zero_after_release']}), {p['p1_1718']['while_held']} while held "
             f"[robot: 4 falls, 4 of 4 after a release] met {p['p1_1718']['met']}")
    L.append(f"(2) 17:01:11: {p['p2_1701']['seeds_with_fall']} of {p['p2_1701']['seeds']} seeds fall [robot 0] "
             f"met {p['p2_1701']['met']}")
    L.append(f"(3) back -0.2: {p['p3_back02']['seeds_under_0p3']} of {p['p3_back02']['seeds']} seeds under 0.3 "
             f"swings/s/foot, per seed {p['p3_back02']['per_seed_swings']} [robot {p['p3_back02']['robot']}] "
             f"met {p['p3_back02']['met']}")
    L.append(f"(4) back -0.4: {p['p4_back04']['seeds_in_band_odo']} of {p['p4_back04']['seeds']} seeds in -0.05..+0.02 "
             f"m/s on leg odometry ({p['p4_back04']['seeds_in_band_true']} on true trunk speed); odo "
             f"{p['p4_back04']['per_seed_odo_v']}, true {p['p4_back04']['per_seed_true_v']} met {p['p4_back04']['met']}")
    L.append(f"kill: {p['kill']}; cells missing: {missing}")
    for name, c in p["cells"].items():
        L.append(f"\n{name} ({c['log']}, {c['span_s']} s, wall {c['wall_s']} s, all ok {c['all_ok']})")
        L.append("  robot falls: " + json.dumps([(f["t_s"], f["direction"], f["cmd"], f["held"], f["s_since_release"])
                                                 for f in c["robot_falls"]]))
        L.append(f"  sim: {c['sim_seeds_with_fall']} seeds fall; " + json.dumps(
            [(f["seed"], f["t_s"], f["direction"], f["cmd"], f["held"], f["s_since_release"]) for f in c["sim_falls"]]))
        if c["sim_guard_stops"]:
            L.append("  sim guard stops: " + json.dumps(c["sim_guard_stops"]))
        L.append("  robot zero after release (start, dur, jumps/s, swings/s/foot, pitch, fall): " + json.dumps(
            [(z["start_s"], z["dur_s"], z["jumps_s"], z["swings_per_s_foot"], z["pitch_mean"], z["ends_in_fall"])
             for z in c["robot_zero_after_release"]]))
        L.append(f"  sim zero after release, median over seeds: {c['sim_zero_after_release_median']}")
        if c["robot_back"]:
            L.append("  robot back presses: " + json.dumps([(b["cmd"][0], b["dur_s"], b.get("swings_per_s_foot"),
                                                             b.get("odo_v")) for b in c["robot_back"]]))
    open(a.out_txt, "w").write("\n".join(L) + "\n")
    print("\n".join(L[:8]))


if __name__ == "__main__":
    main()
