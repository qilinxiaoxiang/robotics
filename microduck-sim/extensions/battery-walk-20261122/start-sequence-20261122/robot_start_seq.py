"""Robot start sequence from a walk_wired log: mode/command transitions, kp, gravity, legs, and the zero-command
stand61 pause before each walk command. Usage: python3 start_seq.py LOG.jsonl"""
import json, sys, math

NAMES = None
rows = []
with open(sys.argv[1]) as f:
    for line in f:
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if "t" not in r:
            continue
        rows.append(r)
t0 = rows[0]["t"]
print(f"{len(rows)} rows, {rows[-1]['t'] - t0:.1f} s")


def key(r):
    c = r.get("cmd") or {}
    mv = c.get("mode")
    v = (round(float(c.get("vx", 0) or 0), 2), round(float(c.get("vtheta", 0) or 0), 2)) if mv == "walk" else None
    return (r.get("mode"), mv, v, r.get("kp") if not isinstance(r.get("kp"), list) else tuple(r.get("kp"))[:1])


def pitch_roll(gb):
    x, y, z = gb
    return math.degrees(math.atan2(x, -z)), math.degrees(math.atan2(y, -z))


prev, seg_t = None, None
segs = []
for r in rows:
    k = key(r)
    if k != prev:
        segs.append([r["t"] - t0, k, r])
        prev = k
for i, (t, k, r) in enumerate(segs):
    end = segs[i + 1][0] if i + 1 < len(segs) else rows[-1]["t"] - t0
    p, ro = pitch_roll(r.get("gb") or [0, 0, -1])
    q = r.get("q")
    print(f"{t:8.2f} +{end - t:6.2f}s mode={k[0]} cmd={k[1]} v={k[2]} kp={k[3]} pitch {p:+.1f} roll {ro:+.1f} "
          f"q={[round(x, 2) for x in q] if q else None}")
