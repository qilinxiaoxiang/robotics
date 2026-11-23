"""Per tipped line: model COM x (mm from heel, foot frame, all 14 logged joints) at the last statically held row before
the fall, the fall-start row, the neck/head subtree levers, start servo errors, and head-mass inference per same-sweep
pair across head poses. Usage: analyse4.py fk3.json results.jsonl windows3.json out.json
Static row: over the next 0.25 s the IMU pitch changes < 0.2 deg and cx changes < 0.15 mm.
Fall start: as analyse3.py (IMU rate beyond 10 deg/s in the sweep's direction, monotone to the onset, > 5 deg)."""
import json, math, sys
fk = json.load(open(sys.argv[1])); res = [json.loads(l) for l in open(sys.argv[2]) if l.strip()]; wn = json.load(open(sys.argv[3]))
L, R = "left_foot_collision", "right_foot_collision"
M = fk["mass_g"]; MN = fk["neck_mass_g"]; MH = fk["head_mass_g"]
def a(s, k): return (s[L][k] + s[R][k]) / 2
out = {}
for ln, s in enumerate(res, 1):
    if not s.get("onset"): continue
    rows = fk["rows"][str(ln)]
    for r, w in zip(rows, wn[str(ln)]):
        assert abs(r["t"] - w["t"]) < 1e-6; r["w"] = w
    sgn = -1 if s["dir"] == "back" else 1; t0, ton = s["t0"], s["onset"]["row_t"]
    pre = [r for r in rows if t0 - 1.0 <= r["t"] < t0]
    r0 = sum(r["imu"] - a(r["s"], "pitch") for r in pre) / len(pre)
    w0 = pre[-1]["w"]; gt = w0["goal_tick"]; pt = w0["pos_tick"]
    errs = [(pt[i] - gt[str(i + 1)]) * 360 / 4096 for i in range(10)]
    pre_on = [r for r in rows if r["t"] <= ton + 0.4]
    fall = None
    for i, r in enumerate(pre_on):
        j = [x for x in pre_on if r["t"] - 0.1 <= x["t"] <= r["t"]]
        rate = sgn * (r["imu"] - j[0]["imu"]) / max(1e-3, r["t"] - j[0]["t"])
        if rate > 10 and all(sgn * x["imu"] >= sgn * r["imu"] - 0.06 for x in pre_on[i:]) and sgn * (pre_on[-1]["imu"] - r["imu"]) > 5:
            fall = r; break
    before = [r for r in pre_on if r["t"] < fall["t"]]
    held = None
    for i in range(len(before) - 1, -1, -1):
        r = before[i]; nxt = [x for x in rows if r["t"] < x["t"] <= r["t"] + 0.25]
        if nxt and max(abs(x["imu"] - r["imu"]) for x in nxt) < 0.2 and max(abs(a(x["s"], "cx") - a(r["s"], "cx")) for x in nxt) < 0.15:
            held = r; break
    def rec(r):
        return {"t_rel_fall": round(r["t"] - fall["t"], 2), "cx": round(a(r["s"], "cx"), 2), "cz": round(a(r["s"], "cz"), 1),
                "imu": round(r["imu"], 2), "enc": round(a(r["s"], "pitch"), 2), "resid": round(r["imu"] - a(r["s"], "pitch"), 2),
                "neck_lever": round(a(r["s"], "neck_cx") - a(r["s"], "cx"), 2), "head_lever": round(a(r["s"], "head_cx") - a(r["s"], "cx"), 2),
                "neck_deg": round(math.degrees(r["w"]["q"][11]), 1), "head_deg": round(math.degrees(r["w"]["q"][10]), 1)}
    out[ln] = {"pose": s.get("pose"), "sweep": s["sweep"], "dir": s["dir"], "r0": round(r0, 2),
               "start_leg_err_max_deg": round(max(errs, key=abs), 2), "start_cx": round(a(pre[-1]["s"], "cx"), 2),
               "steps": len(s["steps"]), "held": rec(held) if held else None, "fall": rec(fall)}
    h = out[ln]["held"]; f = out[ln]["fall"]
    print(f"line {ln:2d} {s['sweep']:9s} {s['dir']:4s} pose {str(s.get('pose')):55s} steps {len(s['steps']):2d} r0 {r0:+.2f} "
          f"start leg err max {out[ln]['start_leg_err_max_deg']:+.2f}")
    print(f"     held {h and h['t_rel_fall']} s cx {h and h['cx']} resid {h and h['resid']} neck_lever {h and h['neck_lever']}"
          f" | fall cx {f['cx']} resid {f['resid']} neck_lever {f['neck_lever']} head_lever {f['head_lever']} neck {f['neck_deg']} head {f['head_deg']}")
json.dump({"mass_g": M, "neck_mass_g": MN, "head_mass_g": MH, "lines": out}, open(sys.argv[4], "w"), indent=1)
