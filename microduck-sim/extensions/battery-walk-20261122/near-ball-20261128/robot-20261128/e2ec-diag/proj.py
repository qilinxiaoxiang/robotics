"""proj.py T DT u,v ... : floor point of pixels with the brain state at T+DT (several DT)."""
import sys, json, bisect
sys.path.insert(0, "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac")
import approach as ap
from duck_kin import DuckKin
D = __file__.rsplit("/", 1)[0]
T = float(sys.argv[1]); dts = [float(x) for x in sys.argv[2].split(",")]
pix = [tuple(float(a) for a in s.split(",")) for s in sys.argv[3:]]
rows = []
for x in open(D + "/brain.jsonl"):
    try: r = json.loads(x)
    except ValueError: continue
    if "q" in r and T - 1 <= r["t"] <= T + 1: rows.append(r)
ts = [r["t"] for r in rows]; kin = DuckKin()
for dt in dts:
    i = min(bisect.bisect_left(ts, T + dt), len(rows) - 1); st = ap.parse_state(rows[i]); q = st["q"]
    out = []
    for u, v in pix:
        p = kin.pixel_to_ground(u, v, q, st["gb"], 640, 360)
        out.append(None if p is None else (round(p[0], 3), round(p[1], 3)))
    print(f"dt {dt:+.2f} n{q['neck_pitch']:.2f} p{q['head_pitch']:.2f} y{q['head_yaw']:.2f}", out)
