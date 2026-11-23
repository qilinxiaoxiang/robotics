"""Stream the full brain log once (never loaded whole) and keep a 10 Hz trace of t, IMU pitch/roll (deg, from gb),
mode, cmd mode and the 10 leg joint angles (deg) for the whole tip-test session. Usage: stream_history.py log out.jsonl"""
import json, math, sys
src, dst = sys.argv[1:3]
last = -1e9; n = 0
with open(src) as f, open(dst, "w") as o:
    for line in f:
        i = line.find('"t":')
        if i < 0:
            continue
        try:
            t = float(line[i + 4:].split(",", 1)[0])
        except ValueError:
            continue
        if t - last < 0.1:
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        gb = r.get("gb"); q = r.get("q")
        if not gb or not q:
            continue
        last = t; n += 1
        cmd = r.get("cmd") or {}
        o.write(json.dumps({"t": t, "p": round(math.degrees(math.atan2(gb[0], -gb[2])), 3),
                            "rl": round(math.degrees(math.atan2(-gb[1], -gb[2])), 3), "gz": gb[2], "mode": r.get("mode"),
                            "cm": cmd.get("mode") if isinstance(cmd, dict) else None,
                            "q": [round(math.degrees(x), 2) for x in q[:10]]}) + "\n")
print(n, "rows")
