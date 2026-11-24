"""Summarize s2c_screens.sh: falls from each run's brain_sim_check result row (.out last line, fell_at), steadiness
and yaw from metrics.json (y2_metrics.py, straight_stability measures), deploy gate lines from check/<run>.log.
  python s2c_summary.py <screen dir>   -> <dir>/results.json and a text summary on stdout"""
import glob
import json
import os
import re
import sys

import numpy as np

O = sys.argv[1]
RUNS = ["bw-s2c-a1", "bw-s2c-a2", "bw-s2c-b1", "bw-s2c-b2", "bw-s2c-ref-s1s2"]
SCR = ["A", "Bp", "Bn"]
WALK_AT = 6.0
met = json.load(open(os.path.join(O, "metrics.json"))) if os.path.exists(os.path.join(O, "metrics.json")) else {}


def last_json(p):
    try:
        lines = [l for l in open(p) if l.startswith("{")]
        return json.loads(lines[-1]) if lines else None
    except OSError:
        return None


def med(v):
    v = [x for x in v if x is not None and np.isfinite(x)]
    return round(float(np.median(v)), 2) if v else None


def mean(v):
    v = [x for x in v if x is not None and np.isfinite(x)]
    return round(float(np.mean(v)), 2) if v else None


res = {}
for r in RUNS:
    res[r] = {}
    for s in SCR:
        seeds = []
        for k in range(12):
            o = last_json(os.path.join(O, "out", f"{r}_{s}_s{k}.out"))
            if o is None:
                seeds.append(dict(seed=k, missing=True))
                continue
            fa = o.get("fell_at")
            seeds.append(dict(seed=k, fell=fa is not None, fell_at_s=fa,
                              fell_walk_s=None if fa is None else round(fa - WALK_AT, 2),
                              yaw_walk_deg=o.get("yaw_walk_deg"), jumps_cmd_s=o.get("jumps_cmd_s"),
                              max_tilt_cmd=o.get("max_tilt_cmd")))
        key = os.path.join(O, "ticks", f"{r}_{s}_s*.jsonl")
        m = met.get(key, {})
        byname = {x["log"]: x for x in m.get("runs", [])}
        for d in seeds:
            w = byname.get(f"{r}_{s}_s{d['seed']}.jsonl", {})
            wh, f5 = w.get("whole", {}), w.get("first5", {})
            d.update(yaw_rate_dps=wh.get("yaw_mean"), slow_sd=wh.get("slow_sd"), turn_sd=wh.get("turn_sd"),
                     frac_clamp=wh.get("frac_clamp"), j3=f5.get("j3"), walk_dur=wh.get("dur"))
        ok = [d for d in seeds if not d.get("missing")]
        res[r][s] = dict(n=len(ok), falls=sum(d["fell"] for d in ok),
                         med_j3=med([d["j3"] for d in ok]), med_slow_sd=med([d["slow_sd"] for d in ok]),
                         med_turn_sd=med([d["turn_sd"] for d in ok]), med_frac_clamp=med([d["frac_clamp"] for d in ok]),
                         med_yaw_rate_dps=med([d["yaw_rate_dps"] for d in ok]),
                         mean_yaw_rate_dps=mean([d["yaw_rate_dps"] for d in ok]),
                         mean_jumps_cmd_s=mean([d["jumps_cmd_s"] for d in ok]), seeds=seeds)
    lp = os.path.join(O, "check", f"{r}.log")
    if os.path.exists(lp):
        L = open(lp).read().splitlines()
        res[r]["C"] = dict(log=lp, verdict=[l.strip() for l in L if "verdict" in l or l.startswith("deploy_policy:")],
                           worse=[l.strip() for l in L if "worse" in l and ":" in l and "verdict" not in l],
                           guard=[l.strip() for l in L if "walk_zero_walk_guard" in l],
                           fell=[l.strip() for l in L if re.search(r"fell", l)])
json.dump(res, open(os.path.join(O, "results.json"), "w"), indent=1)
for r in RUNS:
    a, bp, bn = res[r]["A"], res[r]["Bp"], res[r]["Bn"]
    print(f"{r}: A falls {a['falls']}/{a['n']} j3 {a['med_j3']} slow_sd {a['med_slow_sd']} turn_sd {a['med_turn_sd']} "
          f"clamp {a['med_frac_clamp']} yaw {a['med_yaw_rate_dps']} dps | B+0.3 mean yaw {bp['mean_yaw_rate_dps']} dps "
          f"falls {bp['falls']}/{bp['n']} | B-0.3 mean yaw {bn['mean_yaw_rate_dps']} dps falls {bn['falls']}/{bn['n']}")
    if "C" in res[r]:
        c = res[r]["C"]
        for l in c["verdict"] + c["guard"] + c["worse"]:
            print("   C:", l)
