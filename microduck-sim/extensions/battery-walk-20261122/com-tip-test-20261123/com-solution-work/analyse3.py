"""All tipped lines, logged rows (fk3.json from fk_rows2.py). Same definitions as analyse.py: cx = mean of the two foot
frames' model COM x from heel (mm); r0 = mean IMU-minus-encoder pitch over the second before t0; resid change =
IMU - encoder pitch - r0. Fall start = first row with IMU rate beyond 10 deg/s (sign of the sweep) over 0.1 s that
keeps going to the onset (argv: fk3.json results.jsonl lines|all summary.json windows3.json) and falls more than 5 deg. Also: start checks (joint drift, IMU drift, mode) and the
largest swept-joint jump in any 0.5 s inside the last 3 s before the fall."""
import json, math, sys
fk = json.load(open(sys.argv[1])); wn = json.load(open(sys.argv[5])); res = [json.loads(l) for l in open(sys.argv[2]) if l.strip()]
L, R = "left_foot_collision", "right_foot_collision"
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
SW = {"ankle": ("left_ankle", "right_ankle"), "knee": ("left_knee", "right_knee"), "hip_pitch": ("left_hip_pitch", "right_hip_pitch")}
def avg(s, k): return (s[L][k] + s[R][k]) / 2
def deg(r, n): return math.degrees(r["q"][NAMES.index(n)])
lines = [int(x) for x in sys.argv[3].split(",")] if sys.argv[3] != "all" else [i + 1 for i, s in enumerate(res) if s.get("onset")]
summary = {}
for ln in lines:
    s = res[ln - 1]; rows = fk["rows"].get(str(ln))
    if not rows or not s.get("onset"): continue
    for r, w in zip(rows, wn[str(ln)]):
        assert abs(r["t"] - w["t"]) < 1e-6; r["q"] = w["q"]
    sgn = -1 if s["dir"] == "back" else 1
    t0, ton = s["t0"], s["onset"]["row_t"]
    pre = [r for r in rows if t0 - 1.0 <= r["t"] < t0]; pre2 = [r for r in rows if t0 - 3.0 <= r["t"] < t0 - 2.0]
    res_of = lambda r: r["imu"] - avg(r["s"], "pitch")
    r0 = sum(res_of(r) for r in pre) / len(pre)
    leg = NAMES[:10]
    drift = max(abs(sum(deg(r, n) for r in pre) / len(pre) - sum(deg(r, n) for r in pre2) / len(pre2)) for n in leg) if pre2 else float("nan")
    imu_span = max(r["imu"] for r in pre) - min(r["imu"] for r in pre)
    modes = sorted({str(r.get("mode")) for r in rows if r["t"] < ton})
    p0 = pre[-1]
    print(f"\n=== line {ln} {s['sweep']} {s['dir']} pose {s.get('pose')} t0 {t0:.2f}")
    print(f"  start: imu {p0['imu']:+.2f} enc {avg(p0['s'],'pitch'):+.2f} r0 {r0:+.2f} cx {avg(p0['s'],'cx'):.2f} head_cx {avg(p0['s'],'head_cx'):.2f} neck_cx {avg(p0['s'],'neck_cx'):.2f}"
          f" neck {deg(p0,'neck_pitch'):+.1f} head {deg(p0,'head_pitch'):+.1f} | leg drift (t0-3..-2 vs t0-1..0) max {drift:.2f} deg, imu span last 1 s {imu_span:.2f}, modes {modes}")
    pre_on = [r for r in rows if r["t"] <= ton + 0.4]
    fall = None
    for i, r in enumerate(pre_on):
        j = [x for x in pre_on if r["t"] - 0.1 <= x["t"] <= r["t"]]
        rate = sgn * (r["imu"] - j[0]["imu"]) / max(1e-3, r["t"] - j[0]["t"])
        if rate > 10 and all(sgn * x["imu"] >= sgn * r["imu"] - 0.06 for x in pre_on[i:]) and sgn * (pre_on[-1]["imu"] - r["imu"]) > 5:
            fall = r; break
    if fall is None: print("  no fall start found"); continue
    before = [r for r in pre_on if r["t"] < fall["t"]]
    ok = [r for r in before if abs(res_of(r) - r0) <= 2.0]
    last_ok = ok[-1] if ok else None
    first_bad = next((r for r in before if abs(res_of(r) - r0) > 2.0), None)
    # stick-slip: largest change of the swept pair mean (sign-applied) in any 0.5 s window inside the last 3 s before fall
    a, b = SW[s["sweep"]]
    def sw(r): return (deg(r, a) - deg(r, b)) / 2
    win = [r for r in before if r["t"] >= fall["t"] - 3.0]
    jump = 0.0; jt = None
    for i, r in enumerate(win):
        for x in win[i:]:
            if x["t"] - r["t"] > 0.5: break
            if abs(sw(x) - sw(r)) > jump: jump, jt = abs(sw(x) - sw(r)), x["t"] - fall["t"]
    print(f"  fall start at t-onset {fall['t']-ton:+.2f}: cx {avg(fall['s'],'cx'):.2f} resid change {res_of(fall)-r0:+.2f}; row before cx {avg(before[-1]['s'],'cx'):.2f}")
    if first_bad: print(f"  first |resid change|>2 at t-fall {first_bad['t']-fall['t']:+.2f}: cx {avg(first_bad['s'],'cx'):.2f}")
    print(f"  swept-pair largest 0.5 s change in last 3 s: {jump:.2f} deg at t-fall {jt if jt is None else round(jt,2)}")
    print("  t-fall   imu    enc   rchg   cx     head_cx neck_cx  neck  head  swept  Lknee  Rknee  Lank   Rank")
    # print every 0.25 s for 3 s before fall and to +0.3
    last = -9
    for r in rows:
        tr = r["t"] - fall["t"]
        if -3.0 <= tr <= 0.3 and (tr - last >= 0.24 or abs(tr) < 0.03):
            last = tr
            print(f"  {tr:+6.2f} {r['imu']:+6.2f} {avg(r['s'],'pitch'):+6.2f} {res_of(r)-r0:+5.2f} {avg(r['s'],'cx'):6.2f} {avg(r['s'],'head_cx'):7.2f} {avg(r['s'],'neck_cx'):7.2f}"
                  f" {deg(r,'neck_pitch'):+5.1f} {deg(r,'head_pitch'):+5.1f} {sw(r):+6.2f} {deg(r,'left_knee'):+6.1f} {deg(r,'right_knee'):+6.1f} {deg(r,'left_ankle'):+6.1f} {deg(r,'right_ankle'):+6.1f}")
    summary[ln] = {"pose": s.get("pose"), "sweep": s["sweep"], "dir": s["dir"], "r0": r0, "drift": drift, "imu_span": imu_span,
                   "fall_t": fall["t"], "fall_cx": avg(fall["s"], "cx"), "prev_cx": avg(before[-1]["s"], "cx"),
                   "last_ok_cx": avg(last_ok["s"], "cx") if last_ok else None, "jump": jump,
                   "head_cx_fall": avg(fall["s"], "head_cx"), "neck_cx_fall": avg(fall["s"], "neck_cx"),
                   "neck_deg": deg(fall, "neck_pitch"), "head_deg": deg(fall, "head_pitch")}
json.dump(summary, open(sys.argv[4], "w"))
