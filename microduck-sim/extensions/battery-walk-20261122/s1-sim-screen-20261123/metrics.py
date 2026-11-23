"""One results.jsonl row per run from brain_sim_check.py result (.out) + tick log, walk window only (walk_at..walk_at+walk_s,
ticks before the fall). Legs = tick-log q/dq slots 0-9 (head 10-13). Usage: python metrics.py OUTDIR TICKDIR > results.jsonl"""
import glob, json, math, os, sys
import numpy as np
WALK_AT, WALK_S = (float(sys.argv[3]), float(sys.argv[4])) if len(sys.argv) > 4 else (6.0, 15.0)
KIND = sys.argv[5] if len(sys.argv) > 5 else None  # overrides the kind from the file name
for f in sorted(glob.glob(os.path.join(sys.argv[1], "*.out"))):
    n = os.path.basename(f)[:-4]
    if n == "smoke":
        continue
    pol, kind, seed = n.rsplit("_", 2)
    r = json.loads([l for l in open(f) if l.strip().startswith("{")][-1])
    fell = r["fell_at"]
    end = min(WALK_AT + WALK_S, fell) if fell is not None else WALK_AT + WALK_S
    rows = [json.loads(l) for l in open(os.path.join(sys.argv[2], n + ".jsonl"))]
    w = [x for x in rows if WALK_AT <= x["t"] < end and x.get("gb") and x.get("action") is not None]
    if not w:  # fell before the walk command: no walk ticks to measure
        w = [dict(gb=[0, 0, -1], action=[0] * 14, dq=[np.nan] * 14)] * 2
    gb = np.array([x["gb"] for x in w]); act = np.array([x["action"] for x in w]); dq = np.array([x["dq"][:10] for x in w])
    pitch = np.degrees(np.arctan2(gb[:, 0], -gb[:, 2])); roll = np.degrees(np.arctan2(gb[:, 1], -gb[:, 2]))
    jumps = int((np.abs(np.diff(act, axis=0)).max(axis=1) > 0.5).sum())
    dur = max(end - WALK_AT, 1e-6)
    d = r["dist_x"]  # a fallen run: the tool's end-of-run trunk x (after the fall), so speed is over the upright time
    print(json.dumps(dict(policy=pol, seed=int(seed[1:]), kind=KIND or kind, fell=fell is not None,
                          fall_time_s=None if fell is None else round(fell - WALK_AT, 2), fall_dir=r["fall_dir"],
                          distance_m=d, speed_mps=None if d is None else round(d / (WALK_S if fell is None else dur), 3),
                          max_tilt_deg=r["max_tilt"], pitch_sd_deg=round(float(pitch.std()), 2), roll_sd_deg=round(float(roll.std()), 2),
                          pitch_mean_deg=round(float(pitch.mean()), 2),
                          pitch_drift_deg=round(float(pitch[-50:].mean() - pitch[:50].mean()), 2),
                          action_jumps_per_s=round(jumps / dur, 2), leg_rms_speed_rad_s=round(float(np.sqrt((dq ** 2).mean())), 3),
                          yaw_walk_deg=r["yaw_walk_deg"], policies_seen=sorted({x.get("policy", "?") for x in w}),
                          first_policy_tick_s=r["first_policy_tick_s"], volt=r["volt"], variant=r["model"]["variant"])))
