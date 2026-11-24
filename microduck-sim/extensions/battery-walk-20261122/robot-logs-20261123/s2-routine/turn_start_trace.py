"""Tick trace of a turn's first second. Usage: python3 turn_start_trace.py SLICE.jsonl [SLICE2 ...]
Prints, every 0.1 s from 0.3 s before the brain's turn input leaves zero: turn input, trunk pitch and roll from
gravity (deg), yaw rate (deg/s), and the policy action for the leg joints (policy order: left leg 0-4, right 9-13)."""
import json, math, sys
for path in sys.argv[1:]:
    rows = [json.loads(l) for l in open(path) if l.strip().startswith("{")]
    rows = [r for r in rows if "action" in r]
    i0 = next((i for i, r in enumerate(rows) if abs(r.get("turn", 0)) > 0.05), None)
    print(f"== {path.split('/')[-1]}  rows {len(rows)}  first turn tick {i0}")
    if i0 is None: continue
    t0 = rows[i0]["t"]
    for i in range(max(0, i0 - 15), min(len(rows), i0 + 80), 5):
        r = rows[i]; g = r["gb"]; a = r["action"]
        pitch = math.degrees(math.atan2(g[0], -g[2])); roll = math.degrees(math.atan2(g[1], -g[2]))
        gz = math.degrees(r.get("gyro_body", [0, 0, 0])[2])
        print(f"{r['t'] - t0:+.2f}s turn {r.get('turn', 0):+.2f} pitch {pitch:+5.1f} roll {roll:+5.1f} yawrate {gz:+6.1f} "
              f"L[{' '.join(f'{x:+.2f}' for x in a[0:5])}] R[{' '.join(f'{x:+.2f}' for x in a[9:14])}]")
