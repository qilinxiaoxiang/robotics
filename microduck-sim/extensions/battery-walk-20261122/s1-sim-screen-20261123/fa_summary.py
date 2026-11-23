"""Single-factor ablation rows (record only). Reads fa_out/rows.jsonl and farep_out/rows.jsonl (metrics.py; walk window
6..26 s for fa_out, 6..16 s for the R rerun), the .out rows, tick logs and commands_*.txt; writes one row per run with kind
factor_ablation_record_only: case, policy, seed, flags (the exact noisy_check.py arguments), fell, fall time (s after the
walk command), fall phase (F-H: walk1 0-8 s, zero 8-14 s, walk2 14-20 s, after 20 s), action jumps/s as metrics.py counts
them (any action change > 0.5 rad tick to tick, over the upright walk window), jumps/s and policies per phase for F-H.
Usage: python fa_summary.py > factor_ablation.jsonl ; the per-case summary goes to stderr."""
import json, os, sys
from collections import defaultdict
import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
CASE = {"FAdrop": "A", "FBfric": "B", "FCgyrodropfric": "C", "FDdelay2": "D", "FEimuhz35": "E", "FFsched": "F",
        "FGschedgyro": "G", "FHschedgyro": "H", "FIgyro20": "I", "FJgyro25": "J", "FKgyro20": "K", "FYgyro35": "Y",
        "A2gyro": "R", "FLg20dropfric": "L", "FMg20cell": "M", "FNg25cell": "N", "FOg20cell": "O", "FPg20cell": "P",
        "FQg20cellzero": "Q"}
PHASES = (("walk1", 0.0, 8.0), ("zero", 8.0, 14.0), ("walk2", 14.0, 20.0), ("after", 20.0, 1e9))


def cmds(path):
    out = {}
    for line in open(path):
        tl = line.split("--tick-log ")[1].split()[0]
        args = line.split("noisy_check.py ")[1].split(" --tick-log")[0]
        out[os.path.basename(tl)[:-6]] = args
    return out


groups = defaultdict(list)
for d, cfile in (("farep_out", "commands_farep.txt"), ("fa_out", "commands_fa.txt")):
    if not os.path.exists(os.path.join(H, d, "rows.jsonl")):
        continue
    flags = cmds(os.path.join(H, d, cfile))
    tdir = d.replace("_out", "_ticks")
    for line in open(os.path.join(H, d, "rows.jsonl")):
        r = json.loads(line)
        tag = f"{r['policy']}_{r['kind']}_s{r['seed']}"
        out = json.loads([l for l in open(os.path.join(H, d, tag + ".out")) if l.strip().startswith("{")][-1])
        case = CASE[r["kind"]]
        r.update(case=case, variant_id=r["kind"], flags=flags[tag], action_jumps_cmd=out.get("action_jumps_cmd"),
                 sensor_noise=out.get("sensor_noise"), drop=out.get("drop"), imu_hz=out.get("imu_hz"),
                 end_mode=out.get("end_mode"), kind="factor_ablation_record_only")
        if case in "FGH":
            ft = r["fall_time_s"]
            r["fall_phase"] = None if ft is None else next(p for p, a, b in PHASES if a <= ft < b)
            ticks = [json.loads(l) for l in open(os.path.join(H, tdir, tag + ".jsonl"))]
            end = 6.0 + (ft if ft is not None else 20.0)
            ph = {}
            for p, a, b in PHASES[:3]:
                w = [x for x in ticks if 6.0 + a <= x["t"] < min(6.0 + b, end) and x.get("action") is not None]
                if len(w) < 2:
                    ph[p] = None
                    continue
                act = np.array([x["action"] for x in w])
                j = int((np.abs(np.diff(act, axis=0)).max(axis=1) > 0.5).sum())
                ph[p] = dict(jumps_per_s=round(j / (len(w) * 0.02), 2),
                             policies=sorted({x.get("policy", "?") for x in w}))
            r["phases"] = ph
        else:
            r["fall_phase"] = None
        print(json.dumps(r))
        groups[(case, r["policy"])].append(r)

for (case, pol), rows in sorted(groups.items()):
    rows.sort(key=lambda r: r["seed"])
    falls = [f"s{r['seed']} {r['fall_time_s']} s {r['fall_dir']}" + (f" ({r['fall_phase']})" if r["fall_phase"] else "")
             for r in rows if r["fell"]]
    js = [r["action_jumps_per_s"] for r in rows]
    line = (f"{case} {rows[0]['variant_id']} {pol}: falls {len(falls)}/{len(rows)} [{'; '.join(falls) or 'none'}]; "
            f"jumps/s median {float(np.median(js)):.2f} (range {min(js)}-{max(js)}); "
            f"speed median {float(np.median([r['speed_mps'] for r in rows if r['speed_mps'] is not None] or [np.nan])):.3f} m/s")
    if case in "FGH":
        for p in ("walk1", "zero", "walk2"):
            v = [r["phases"][p]["jumps_per_s"] for r in rows if r["phases"].get(p)]
            pols = sorted({x for r in rows if r["phases"].get(p) for x in r["phases"][p]["policies"]})
            line += f"; {p} jumps/s median {float(np.median(v)) if v else float('nan'):.2f} {pols}"
    print(line, file=sys.stderr)
