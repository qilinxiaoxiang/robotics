import json, sys
fk = json.load(open(sys.argv[1])); res = [json.loads(l) for l in open(sys.argv[2]) if l.strip()]
L, R = "left_foot_collision", "right_foot_collision"
def mm(s): return (s[L]["cx"] + s[R]["cx"]) / 2, (s[L]["pitch"] + s[R]["pitch"]) / 2, (s[L]["cx"] - s[R]["cx"]) / 2, s[L]["cz"]
for ln in map(int, sys.argv[3].split(",")):
    s = res[ln - 1]; rows = fk["rows"][str(ln)]; t0 = s["t0"]
    if not rows: continue
    ton = s["onset"]["row_t"] if s.get("onset") else 1e18
    pre = [r for r in rows if t0 - 1.0 <= r["t"] < t0]
    r0 = sum(r["imu"] - mm(r["s"])[1] for r in pre) / len(pre)
    c0 = mm(pre[-1]["s"])
    print(f"\nline {ln} {s['sweep']} {s['dir']} pose {s.get('pose')} pitch0 {s['pitch0']:+.2f}: start enc pitch {c0[1]:+.2f} r0 {r0:+.2f} cx {c0[0]:.2f} cz {c0[3]:.1f} end {s['end'][:30]}")
    for i, st in enumerate(s["steps"]):
        te = t0 + (i + 1) * s["period"] - 0.03
        c = [r for r in rows if r["t"] <= te]
        if not c or c[-1]["t"] < te - 0.5: continue
        cx, mp, half, cz = mm(c[-1]["s"]); dr = c[-1]["imu"] - mp - r0
        print(f"  d {st['d']:+6.2f} cx {cx:6.2f} half {half:+.2f} imu {c[-1]['imu']:+6.2f} enc {mp:+6.2f} resid {dr + r0:+5.2f} change {dr:+5.2f}")
    if s.get("onset"):
        r = min(rows, key=lambda r: abs(r["t"] - ton)); cx, mp, half, cz = mm(r["s"])
        print(f"  onset row: cx {cx:.2f} imu {r['imu']:+.2f} enc {mp:+.2f}")
