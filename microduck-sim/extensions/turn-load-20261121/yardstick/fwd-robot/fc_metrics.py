"""fc_metrics.py DIR: per-segment leg-odometry metrics (trunk-frame forward sum as metrics.py, heading from the gyro-integrated
odo2 yaw) -> DIR/segmetrics.jsonl, and the four answers printed."""
import glob, json, math, os, sys, statistics as st

D = sys.argv[1]
segs = []
for p in sorted(glob.glob(os.path.join(D, "segs", "*.jsonl"))):
    segs += [json.loads(l) for l in open(p)]
out = open(os.path.join(D, "segmetrics.jsonl"), "w")
M = []
for s in segs:
    p = os.path.join(D, "o2", s["tag"] + ".json")
    if not os.path.exists(p) or os.path.getsize(p) == 0:
        s["odo"] = "missing"
        M.append(s); out.write(json.dumps(s) + "\n")
        continue
    o = json.load(open(p))
    k = [i for i, r in enumerate(o) if s["t0"] <= r["t"] <= s["t1"]]
    if len(k) < 20:
        s["odo"] = "short"
        M.append(s); out.write(json.dumps(s) + "\n")
        continue
    i0, i1 = k[0], k[-1]
    bf = bl = 0.0
    gaps = 0
    for j in range(i0 + 1, i1 + 1):
        dx, dy = o[j]["x"] - o[j - 1]["x"], o[j]["y"] - o[j - 1]["y"]
        yy = o[j - 1]["yaw"]
        bf += math.cos(yy) * dx + math.sin(yy) * dy
        bl += -math.sin(yy) * dx + math.cos(yy) * dy
        if not (0 < o[j]["t"] - o[j - 1]["t"] < 0.1):
            gaps += 1
    T = o[i1]["t"] - o[i0]["t"]
    s.update(odo="ok", Todo=round(T, 2), bf=bf, bl=bl, v_cms=100 * bf / T if T > 0 else None,
             hd=math.degrees(o[i1]["yaw"] - o[i0]["yaw"]), steps=sum(1 for j in range(i0 + 1, i1 + 1) if o[j]["st"] != o[j - 1]["st"]),
             gaps=gaps)
    s["hd6"] = abs(s["hd"]) * 6 / T if T > 0 else None
    s["steps_ps"] = s["steps"] / T if T > 0 else None
    M.append(s); out.write(json.dumps(s) + "\n")


def md(v):
    v = [x for x in v if x is not None]
    return (round(st.median(v), 2), len(v)) if v else (None, 0)


ok = [s for s in M if s.get("odo") == "ok"]
bat = lambda s: "11-04" <= s["day"] <= "11-20"
d21 = lambda s: s["day"] == "11-21"
print("segments", len(M), "odometry ok", len(ok), "missing/short", len(M) - len(ok))
print("\nQ1 turns in place 11-21 (start, dir, T s, heading deg, fwd m, cm/s, steps, trim_seg, gbpitch_pre, rawpitch_pre, akcur_pre)")
t21 = sorted([s for s in ok if s["cl"] == "turn" and d21(s)], key=lambda s: s["t0"])
for s in t21:
    print(f"{s['when']} {s['log']:18s} {'L' if s['vth'] > 0 else 'R'} vth {s['vth']:+.2f} T {s['T']:4.1f} hd {s['hd']:+6.0f} "
          f"(/6s {s['hd6']:4.0f}) fwd {s['bf']:+.3f} m {s['v_cms']:+5.1f} cm/s steps {s['steps']} gaps {s['gaps']} trim {s['trim_seg']} "
          f"gbP {s['gbpitch_pre']} rawP {s['rawpitch_pre']} ak {s['akcur_pre']} {s['extra']}")
for lab, f in (("through >80", lambda h: h > 80), ("partly 20-80", lambda h: 20 <= h <= 80), ("stuck <20", lambda h: h < 20)):
    g = [s for s in t21 if f(s["hd6"])]
    print(f"  11-21 {lab}: median {md([s['v_cms'] for s in g])} cm/s (value, n); per dir L {md([s['v_cms'] for s in g if s['vth'] > 0])} R {md([s['v_cms'] for s in g if s['vth'] < 0])}")
tb = [s for s in ok if s["cl"] == "turn" and bat(s)]
for lab, f in (("through >80", lambda h: h > 80), ("partly 20-80", lambda h: 20 <= h <= 80), ("stuck <20", lambda h: h < 20)):
    g = [s for s in tb if f(s["hd6"])]
    print(f"  battery {lab}: median {md([s['v_cms'] for s in g])} cm/s")
if len(t21) > 3:
    xs, ys = [s["hd6"] for s in t21], [s["v_cms"] for s in t21]
    print("  11-21 Pearson r(heading per 6 s, fwd cm/s) =", round(st.correlation(xs, ys), 2))

print("\nQ2 trim per log (rawpitch - gbpitch, per-minute medians over the log)")
for p in sorted(glob.glob(os.path.join(D, "trim", "*1121*.json"))):
    tr = json.load(open(p))
    v = sorted({m["med"] for m in tr["per_min"] if m["n"] > 100})
    if tr["per_min"]:
        print(f"  {tr['log']:20s} {tr['per_min'][0]['when']}..{tr['per_min'][-1]['when']} trim values {v}")
for p in sorted(glob.glob(os.path.join(D, "trim", "*.json"))):
    tr = json.load(open(p))
    if "1121" not in tr["log"]:
        v = sorted({m["med"] for m in tr["per_min"] if m["n"] > 100})
        if v and (v[0] < 3.8 or v[-1] > 4.2):
            print(f"  non-4.0 trim on another day: {tr['log']} {v}")
for lab, f in (("trim~4", lambda s: s["trim_seg"] is not None and abs(s["trim_seg"] - 4) < 0.3),
               ("trim other", lambda s: s["trim_seg"] is not None and abs(s["trim_seg"] - 4) >= 0.3)):
    g = [s for s in t21 if f(s)]
    print(f"  11-21 turns {lab}: n {len(g)} trims {sorted({s['trim_seg'] for s in g})} fwd {md([s['v_cms'] for s in g])} cm/s "
          f"gbpitch_pre {md([s['gbpitch_pre'] for s in g])} rawpitch_pre {md([s['rawpitch_pre'] for s in g])}")
print(f"  battery-day turns: gbpitch_pre {md([s['gbpitch_pre'] for s in tb])} rawpitch_pre {md([s['rawpitch_pre'] for s in tb])} fwd {md([s['v_cms'] for s in tb])}")

print("\nQ3 zero-command walk >= 3 s, and vx 0.25 straight >= 3 s")
for cl in ("zero", "straight25"):
    for lab, f in (("11-21", d21), ("battery 11-04..11-20", bat)):
        g = [s for s in ok if s["cl"] == cl and f(s)]
        print(f"  {cl} {lab}: fwd {md([s['v_cms'] for s in g])} cm/s, steps/s {md([s['steps_ps'] for s in g])}, "
              f"T median {md([s['T'] for s in g])}")
    g = [s for s in ok if s["cl"] == cl and d21(s)]
    for s in sorted(g, key=lambda s: s["t0"]):
        print(f"    {s['when']} {s['log']} T {s['T']} fwd {s['v_cms']:+.1f} cm/s steps/s {s['steps_ps']:.2f} hd {s['hd']:+.0f}")

print("\nQ4 summed |cur_ma| of both ankles + knees, walk zero command 2 s before each turn; also legs_ma")
for lab, f in (("11-21", d21), ("battery", bat)):
    g = [s for s in ok if s["cl"] == "turn" and f(s)]
    print(f"  {lab}: akcur {md([s['akcur_pre'] for s in g])} mA, legs_ma {md([s['legsma_pre'] for s in g])}")
