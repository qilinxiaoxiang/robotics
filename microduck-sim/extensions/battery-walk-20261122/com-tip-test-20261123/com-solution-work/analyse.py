import json, math, sys
fk = json.load(open(sys.argv[1])); res = [json.loads(l) for l in open(sys.argv[2]) if l.strip()]; ffk = json.load(open(sys.argv[3]))
L, R = "left_foot_collision", "right_foot_collision"
E = fk["edges_mm"]
def mm(s): return (s[L]["cx"] + s[R]["cx"]) / 2, (s[L]["pitch"] + s[R]["pitch"]) / 2, (s[L]["cx"] - s[R]["cx"]) / 2, s[L]["cz"]
print("model edges (x from heel, mm): rear", {h: round(v[0], 2) for h, v in E.items()}, "front", {h: round(v[1], 2) for h, v in E.items()})
print("stand cx %.2f cz %.2f" % mm(fk["stand"])[0::3])
summary = {}
for ln in (1, 2, 4, 5):
    s = res[ln - 1]; rows = fk["rows"][str(ln)]; ton = s["onset"]["row_t"]; t0 = s["t0"]
    pre = [r for r in rows if t0 - 1.0 <= r["t"] < t0]
    r0 = sum(r["imu"] - mm(r["s"])[1] for r in pre) / len(pre)
    def info(r):
        cx, mp, half, cz = mm(r["s"])
        return cx, half, r["imu"] - mp - r0, r["imu"], mp, cz
    print(f"\nline {ln} {s['sweep']} back: pitch0 {s['pitch0']:+.2f}, start residual IMU-encoder r0 {r0:+.2f} deg, start cx {info(pre[-1])[0]:.2f}")
    # step-level, brief criterion with full-joint encoder-explained pitch
    H = T = None
    for i, st in enumerate(s["steps"]):
        te = t0 + (i + 1) * s["period"] - 0.03
        c = [r for r in rows if r["t"] <= min(te, ton)]
        if not c: continue
        cx, half, dr, imu, mp, cz = info(c[-1])
        ok = abs(dr) <= 2.0
        res_ok = abs(st["pitch"] - st["expect"]) <= 2.0
        print(f"  step d {st['d']:+5.2f}: cx {cx:5.2f} (L-R half {half:+.2f}) imu {imu:+6.2f} enc {mp:+6.2f} resid-change {dr:+5.2f}  full-joint {'held' if ok else 'DEPARTED'}  swept-pair {'held' if res_ok else 'DEPARTED'}")
        if ok and T is None: H = (st["d"], cx, dr)
        elif T is None: T = (st["d"], cx, dr)
    # row-level
    pre_on = [r for r in rows if r["t"] <= ton + 0.4]
    last_ok = max((r for r in pre_on if abs(info(r)[2]) <= 2.0), key=lambda r: r["t"])
    first_bad = min((r for r in pre_on if r["t"] > last_ok["t"]), key=lambda r: r["t"], default=None)
    # fall onset: first row from which IMU falls faster than 10 deg/s over 0.1 s and keeps falling to the onset
    fall = None
    for i, r in enumerate(pre_on):
        j = [x for x in pre_on if r["t"] - 0.1 <= x["t"] <= r["t"]]
        rate = (r["imu"] - j[0]["imu"]) / max(1e-3, r["t"] - j[0]["t"])
        if rate < -10 and all(x["imu"] <= r["imu"] + 0.06 for x in pre_on[i:]) and r["imu"] - pre_on[-1]["imu"] > 5:
            fall = r; break
    pf = [r for r in pre_on if r["t"] < fall["t"]][-1]
    a, b = info(last_ok), info(first_bad) if first_bad else None
    print(f"  rows: last |resid-change|<=2 at t-onset {last_ok['t']-ton:+.2f}: cx {a[0]:.2f}; first beyond {first_bad['t']-ton:+.2f}: cx {b[0]:.2f} (resid {b[2]:+.2f})")
    f, g = info(pf), info(fall)
    print(f"  fall start (IMU rate < -10 deg/s, monotone to onset) at t-onset {fall['t']-ton:+.2f}: cx {g[0]:.2f} resid-change {g[2]:+.2f}; row before cx {f[0]:.2f}")
    summary[ln] = {"H": H, "T": T, "row_last_ok": a[0], "row_first_bad": b[0], "fall_cx": g[0], "fall_prev_cx": f[0],
                   "fall_resid": g[2], "fall_pitch_sole": g[4], "fall_half": g[1], "cz": g[5]}
json.dump(summary, open(sys.argv[4], "w"))
print("\nforward tips (model FK: non-swept joints from line 6 pre-sweep log, swept pair from results)")
for ln in (6, 7, 8):
    s = res[ln - 1]
    st0 = mm(ffk[f"{ln}_start"])
    print(f" line {ln} {s['sweep']} fwd: pitch0 {s['pitch0']:+.2f} enc-model {st0[1]:+.2f} start residual {s['pitch0']-st0[1]:+.2f} start cx {st0[0]:.2f}")
    r0 = s["pitch0"] - st0[1]
    for st in s["steps"]:
        k = f"{ln}_d{st['d']:+.2f}"; cx, mp, half, cz = mm(ffk[k])
        dr = st["pitch"] - mp - r0
        print(f"   d {st['d']:+5.2f} cx {cx:6.2f} (L-R half {half:+.2f}) imu {st['pitch']:+6.2f} enc {mp:+6.2f} resid-change {dr:+5.2f} swept-pair diff {st['pitch']-st['expect']:+5.2f}")
    cx, mp, half, cz = mm(ffk[f"{ln}_onset"])
    print(f"   onset q: cx {cx:.2f} enc pitch {mp:+.2f}")
