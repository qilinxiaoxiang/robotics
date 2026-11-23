"""Gate-case noise ablation rows (record only). Reads ga_out/rows.jsonl (metrics.py, walk window 6..16 s) and the tick
logs; adds kind gate_ablation_record_only, the variant, and leg_rms_speed_q_rad_s: rms leg speed from the tick-to-tick
difference of q (no noise is added to q, so this is the true speed up to the 20 ms difference), beside metrics.py's
leg_rms_speed_rad_s from dq (the velocity the policy sees: includes the velocity noise in A1gate, A3vel, C72gate).
Also the gate's own action_jumps_cmd from the .out row. Usage: python ga_summary.py > ga_out/rows_final.jsonl; the
per-variant summary goes to stderr."""
import json, os, sys
from collections import defaultdict
import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
VARIANT = {"A1gate": "1 gate noise (gyro 0.35/0.02, vel 0.26/0.02)", "A2gyro": "2 gyro noise only",
           "A3vel": "3 joint-velocity noise only", "A4none": "4 no sensor noise",
           "C72gate": "gate noise at --volt 7.2 (CURRENT-STATE servo_rail_v)"}
groups = defaultdict(list)
for line in open(os.path.join(H, "ga_out", "rows.jsonl")):
    r = json.loads(line)
    tag = f"{r['policy']}_{r['kind']}_s{r['seed']}"
    ticks = [json.loads(l) for l in open(os.path.join(H, "ga_ticks", tag + ".jsonl"))]
    out = json.loads([l for l in open(os.path.join(H, "ga_out", tag + ".out")) if l.strip().startswith("{")][-1])
    end = min(16.0, out["fell_at"]) if out["fell_at"] is not None else 16.0
    w = [x for x in ticks if 6.0 <= x["t"] < end and x.get("q")]
    q = np.array([x["q"][:10] for x in w]); t = np.array([x["t"] for x in w])
    v = np.diff(q, axis=0) / np.diff(t)[:, None]
    r["leg_rms_speed_q_rad_s"] = round(float(np.sqrt((v ** 2).mean())), 3) if len(v) else None
    r["action_jumps_cmd"] = out.get("action_jumps_cmd")
    r["sensor_noise"] = out.get("sensor_noise")
    r["gate_case"] = "vx0.25/direct"
    r["variant"] = VARIANT[r["kind"]]
    r["variant_id"] = r["kind"]
    r["kind"] = "gate_ablation_record_only"
    print(json.dumps(r))
    groups[(r["policy"], r["variant_id"])].append(r)
for (pol, vid), rows in groups.items():
    rows.sort(key=lambda r: r["seed"])
    falls = [f"s{r['seed']} {r['fall_time_s']} s {r['fall_dir']}" for r in rows if r["fell"]]
    up = [r for r in rows if not r["fell"]]
    rng = lambda k, rs: f"{min(r[k] for r in rs)}-{max(r[k] for r in rs)}" if rs else "n/a"  # noqa: E731
    print(f"{pol} {vid}: falls {len(falls)}/{len(rows)} [{'; '.join(falls) or 'none'}]; walkers' speed {rng('speed_mps', up)} m/s, "
          f"jumps/s {rng('action_jumps_per_s', up)}, leg rms q {rng('leg_rms_speed_q_rad_s', up)} "
          f"(dq {rng('leg_rms_speed_rad_s', up)}) rad/s; all runs jumps/s {rng('action_jumps_per_s', rows)}", file=sys.stderr)
