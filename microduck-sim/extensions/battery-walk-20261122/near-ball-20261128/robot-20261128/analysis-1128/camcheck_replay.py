"""Replay of the 2026-11-28 bites under the two ball-position rules of approach.Approach.project.

For every bite in region.json, the ball estimate the pick used is the median of the last pick_map.rsm.MEASURE_N
standing sightings before the pick start (region.from_trace). Each sighting is recomputed with
  edge    the recorded (x, y): box bottom edge on z = 0, pushed out by size/2 from the trunk origin (as run)
  centre  the box centre (u, v) on the plane z = size/2 (approach.POS_CENTRE, seepick's obj_radius = size/2)
  centre+corr  centre with a correction from camcheck_headpose.py (argument NAME=VALUE, e.g. mount_roll=-2.1)
with the joints of the brain row nearest the capture time, and the beak tip at the close start (and its nearest
approach) is put against each estimate: tip minus ball (cm, foot frame at the measurement, as region.py).

usage: python camcheck_replay.py [NAME=VALUE]   (writes camcheck_replay.json beside this file)"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import camcheck_headpose as hp  # noqa: E402  (kin_for, point; imports camcheck_size)
import region  # noqa: E402

cs = hp.cs


def trial_rows(stamp):
    tag = stamp[len("1128-"):]
    name = ("pick_map_1128_" + tag) if not tag[0].isdigit() else ("pickrun_" + stamp)
    return cs.jl(os.path.join(cs.PICK_FILES, name + ".jsonl"))


def estimates(stamp, corr):
    rows = trial_rows(stamp)
    start = next(r for r in rows if str(r.get("why", "")).startswith("pick map:"))
    aims = [r["meas"] for r in rows if r.get("phase") == "aim" and "meas" in r and r["t"] <= start["t"]]
    last = aims[-region.pick_map.rsm.MEASURE_N:]
    br = cs.brain_rows(stamp[len("1128-"):]) or cs.brain_rows(stamp)
    kins = {"centre": hp.BASE}
    if corr:
        kins["centre+corr"] = hp.kin_for(corr)
    out = {"edge": [], "centre": [], "centre+corr": []}
    b0 = None
    for m in last:
        b, dt = cs.nearest(br, m["t"])
        b0 = b0 or b
        out["edge"].append((m["x"], m["y"]))
        q = dict(zip(cs.NAMES, b["q"]))
        for name, k in kins.items():
            p = corr if name == "centre+corr" else {}
            qq = dict(q)
            qq["head_yaw"] = qq["head_yaw"] * p.get("head_yaw_gain", 1.0) + p.get("head_yaw_off", 0.0)
            xy = k.pixel_to_ground(m["u"], m["v"], qq, np.array(b["gb"], float), 640, 360, z=m["size"] / 2)
            if xy is not None:
                out[name].append(xy)
    _, h0 = region.feet_frame(dict(zip(cs.NAMES, b0["q"])), b0["gb"])
    med = {k: np.median(np.array(v), 0) for k, v in out.items() if v}
    return med, h0, len(last)


def main():
    corr = {}
    for a in sys.argv[1:]:
        k, v = a.split("=")
        corr[k] = float(v)
    reg = json.load(open(os.path.join(HERE, "region.json")))
    res = []
    for b in reg["bites"]:
        cl = (b.get("brain") or {}).get("close_start")
        if not cl:
            continue
        med, h0, n = estimates(b["stamp"], corr)
        c, s = math.cos(h0), math.sin(h0)
        row = dict(stamp=b["stamp"], outcome=b["outcome"], n=n, rules={})
        for name, xy in med.items():
            d = xy - med["edge"]                     # ball moves by d (measurement foot frame)
            df = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])   # into the feet frame (region.to_feet)
            tip = np.array(cl["tip_minus_ball_cm"]) - df * 100
            near = np.array(b["brain"]["nearest"]["tip_minus_ball_cm"]) - df * 100
            row["rules"][name] = dict(ball=[round(float(v), 4) for v in xy], shift_cm=[round(float(v) * 100, 2) for v in d],
                                      close_cm=[round(float(v), 2) for v in tip], near_cm=[round(float(v), 2) for v in near])
        res.append(row)
        print(f"{b['stamp']:>12} {b['outcome']:>4} ball x {med['edge'][0]*100:5.1f} y {med['edge'][1]*100:5.1f} | " +
              " | ".join(f"{k} shift {r['shift_cm'][0]:+.2f},{r['shift_cm'][1]:+.2f} close {r['close_cm'][0]:+.1f},"
                         f"{r['close_cm'][1]:+.1f}" for k, r in row["rules"].items()))
    summary = {}
    for name in res[0]["rules"]:
        if not all(name in r["rules"] for r in res):
            continue
        hold = [r["rules"][name]["close_cm"] for r in res if r["outcome"] == "held"]
        miss = [r["rules"][name]["close_cm"] for r in res if r["outcome"] == "miss"]
        hx, hy = max(abs(p[0]) for p in hold), max(abs(p[1]) for p in hold)
        inside = sum(1 for p in miss if abs(p[0]) <= hx and abs(p[1]) <= hy)
        hd = [math.hypot(*p) for p in hold]
        md = [math.hypot(*p) for p in miss]
        summary[name] = dict(hold_absdx_max=round(hx, 2), hold_absdy_max=round(hy, 2),
                             hold_dist_cm=[round(v, 2) for v in hd], miss_dist_min=round(min(md), 2),
                             miss_absdy_min=round(min(abs(p[1]) for p in miss), 2),
                             misses_inside_hold_box=inside, n_hold=len(hold), n_miss=len(miss))
        print(f"{name:>12}: holds |dx| <= {hx:.1f} |dy| <= {hy:.1f} cm, hold dist {[round(v, 1) for v in hd]}; misses "
              f"inside that box {inside}/{len(miss)}, nearest miss {min(md):.1f} cm, min miss |dy| "
              f"{summary[name]['miss_absdy_min']:.1f}")
    json.dump(dict(correction=corr, trials=res, summary=summary), open(os.path.join(HERE, "camcheck_replay.json"), "w"),
              indent=1)


if __name__ == "__main__":
    main()
