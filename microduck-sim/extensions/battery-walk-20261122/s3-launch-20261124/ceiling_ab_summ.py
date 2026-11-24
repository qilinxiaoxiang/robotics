"""Summarise bw-s3-ceil-ab: per policy, S3 cell and current limit the falls of 12, action jumps, median j3, median
yaw sd and slow sd (y2_metrics), mean walk-window clamp share per leg group and the per-joint clamp share in the 0.5 s
before each fall; Y1 cells: falls of 10 and the same clamp numbers.  python ceiling_ab_summ.py <run dir> -> JSON"""
import json
import os
import sys

import numpy as np

O = sys.argv[1]
met = json.load(open(os.path.join(O, "metrics_ab.json")))
TAGS = ("frozen-b2", "bw-s3-w0-1_5999", "bw-s3-wh-2_5999")
LIMS = ("I147", "I175")
G = ("hip", "knee", "ankle")


def row(name):
    p = os.path.join(O, "logs", name + ".out")
    try:
        lines = [l for l in open(p) if l.startswith("{")]
        return json.loads(lines[-1]) if lines else None
    except OSError:
        return None


def rnd(v, k=3):
    v = [x for x in v if x is not None and np.isfinite(x)]
    return None if not v else round(float(np.median(v)), k)


def mean(v, k=4):
    v = [x for x in v if x is not None and np.isfinite(x)]
    return None if not v else round(float(np.mean(v)), k)


def clamp_block(rows, key):
    return {g: mean([(r.get(key) or {}).get(g) for r in rows]) for g in G}, \
        {g: max([(r.get(key) or {}).get(g) or 0.0 for r in rows] or [0.0]) for g in G}


def prefall(rows):
    pf = [r["clamp_prefall_joint"] for r in rows if r.get("clamp_prefall_joint")]
    if not pf:
        return None
    return {n: round(float(np.mean([x[n] for x in pf])), 3) for n in pf[0] if "hip" in n or "knee" in n or "ankle" in n}


res = dict(s3={}, y1={})
for t in TAGS:
    for s in ("A", "Bp", "Bn"):
        for l in LIMS:
            rows, miss = [], 0
            for k in range(12):
                r = row(f"{t}_{s}_s{k}_{l}")
                if r is None:
                    miss += 1
                else:
                    rows.append(r)
            m = next((v for kk, v in met.items() if kk.endswith(f"/ticks/{t}_{s}_s*_{l}.jsonl")), {})
            runs = m.get("runs", [])
            cm, cx = clamp_block(rows, "clamp_share")
            res["s3"][f"{t}|{s}|{l}"] = dict(
                n=len(rows), missing=miss, falls=sum(r.get("fell_at") is not None for r in rows),
                action_jumps_cmd=sum(r.get("action_jumps_cmd") or 0 for r in rows),
                mean_jumps_cmd_s=mean([r.get("jumps_cmd_s") for r in rows], 3),
                med_j3=rnd([x.get("first5", {}).get("j3") for x in runs], 2),
                med_yaw_sd=rnd([x.get("whole", {}).get("yaw_sd") for x in runs], 2),
                med_slow_sd=rnd([x.get("whole", {}).get("slow_sd") for x in runs], 2),
                mean_yaw=mean([x.get("whole", {}).get("yaw_mean") for x in runs], 2),
                clamp_mean=cm, clamp_max=cx, current_limit={r.get("current_limit") for r in rows}.pop() if rows else None,
                volt={r.get("volt") for r in rows}.pop() if rows else None, prefall=prefall(rows))
for cell in ("y1old_none", "y1cur_shift"):
    for l in LIMS:
        rows = [r for r in (row(f"{cell}_s{k}_{l}") for k in range(10)) if r is not None]
        cm, cx = clamp_block(rows, "clamp_share_run")
        res["y1"][f"{cell}|{l}"] = dict(
            n=len(rows), falls=sum(r.get("fell_at") is not None for r in rows),
            fell_at=[r.get("fell_at") for r in rows], action_jumps=sum(r.get("action_jumps") or 0 for r in rows),
            clamp_mean_run=cm, clamp_max_run=cx, volt={r.get("volt") for r in rows}.pop() if rows else None,
            prefall=prefall(rows))
print(json.dumps(res, indent=1, default=str))
