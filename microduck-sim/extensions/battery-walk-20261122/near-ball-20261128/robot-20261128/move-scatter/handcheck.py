import json, math, sys
sys.path.insert(0, ".")
from walk_brain import body_quat, yaw_of
S = "/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-9P1PwN/7837414e-450a-41b8-a0ff-e1697769b9a1/scratchpad/"
mv = {m["k"]: m for m in json.load(open(S + "move-scatter/moves.json"))}
for k, src in ((2, "back_t2.jsonl"), (20, "bite-skew/fresh_tail.jsonl"), (5, "e2e/brain.jsonl")):
    m = mv[k]; t0 = m["t0"]; t1 = t0 + m["dur"]; ts = t1 + m["settle"]
    want = [t0 - 0.15, t1, ts - 0.1]
    got = {}
    for l in open(S + src):
        if '"t": 17958' not in l:
            continue
        d = json.loads(l); t = d["t"]
        for w in want:
            if abs(t - w) < 0.011 and w not in got:
                got[w] = (t, d["quat"], d["cmd"].get("vx"), d["cmd"].get("vtheta"))
        if t > ts + 1:
            break
    ys = []
    for w in want:
        t, q, vx, vth = got[w]
        y = math.degrees(yaw_of(body_quat(q))); ys.append(y)
        print(f"k{k} raw row t {t:.3f} quat {[round(v, 4) for v in q]} -> body yaw {y:+.2f} deg (cmd vx {vx} vth {vth})")
    dd = (ys[2] - ys[0] + 180) % 360 - 180
    print(f"   start->settle {dd:+.2f} (table {m['dyaw']:+.2f}); cmd end->settle {((ys[2]-ys[1]+180)%360-180):+.2f} (table {m['over']:+.2f})")
    l = m["lm"]
    print(f"   ball before {l['b0']} after {l['b1']}")
