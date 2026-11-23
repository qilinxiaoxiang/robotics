"""Joint play / foot rock in the 2026-11-23 tip sweeps (read-only). Inputs: fk_play.json (fk_play.py on the Mac mini),
windows3_rows_used.json, results.jsonl, history_10hz.jsonl (stream_history.py over the full log), profile.json.
r = IMU trunk pitch - flat-foot encoder trunk pitch (deg, + = trunk further forward than the encoders say).
Part 1: r against COM, lean, joint load direction, head pose and start history. Part 2: tip limits with the IMU as the
truth for trunk attitude, case A (all of r at the foot/ankle) and case B (all of r at the hip).
Usage: analyse_play.py out.json  (run with a numpy python, e.g. ~/.venvs/microduck-walk/bin/python)"""
import json, math, sys
import numpy as np
from play_common import W, FK, RES, M, lines, fall_row, static, held_row, rot

L = lines()
H = [json.loads(l) for l in open(W / "history_10hz.jsonl")]
PROF = json.load(open(W / "profile.json"))
POSE = {}
for ln, s in enumerate(RES, 1):
    p = s.get("pose") or {}
    POSE[ln] = "one" if p.get("neck_pitch", 0) < 0 else ("two" if p.get("neck_pitch", 0) > 0 else "base")
OUT = {}
P = print

# ---------------------------------------------------------------- start history
def history(ln):
    s = RES[ln - 1]; t0 = s["t0"]
    if ln == 1: return "after walking (not handled)"
    pv = RES[ln - 2]
    a = pv["onset"]["row_t"] if pv.get("onset") else pv["t0"] + len(pv["steps"]) * pv["period"]
    seg = [h for h in H if a <= h["t"] < t0]
    lo = min(h["p"] for h in seg); hi = max(h["p"] for h in seg); rl = max(abs(h["rl"]) for h in seg)
    if max(-lo, hi, rl) < 20: return "no fall since last sweep (not handled)"
    return "set down after a backward fall" if -lo > hi else "set down after a forward fall"

# ---------------------------------------------------------------- static rows
stat = []  # (ln, row, phase) phase: start | sweep
for ln, rows in L.items():
    s = RES[ln - 1]; t0 = s["t0"]; fall = fall_row(s, rows)
    tend = (fall["t"] - 0.3) if fall else rows[-1]["t"]
    seen = set()
    for i, r in enumerate(rows):
        if r["t"] < t0 - 1 or r["t"] >= tend or not static(rows, i): continue
        k = round(r["cx"] * 2)
        if k in seen: continue
        seen.add(k); stat.append((ln, r, "start" if r["t"] < t0 else "sweep"))

P("PART 1. RESIDUAL r = IMU pitch - flat-foot encoder pitch (deg), static rows (IMU < 0.2 deg and cx < 0.15 mm change over 0.25 s)")
P(f"  static rows used: {len(stat)} (one per 0.5 mm cx bin per line, t0-1 s to fall-0.3 s), lines {sorted({x[0] for x in stat})}")

# 1a start states
P("\n1a. Start states (mean of the second before t0), with what happened before")
starts = {}
for ln, rows in L.items():
    s = RES[ln - 1]; t0 = s["t0"]
    pre = [r for r in rows if t0 - 1 <= r["t"] < t0]
    st = {k: float(np.mean([r[k] for r in pre])) for k in ("cx", "r", "enc", "imu", "lr_enc")}
    st["ankle_load"] = float(np.mean([r["ankle"]["load"] for r in pre])); st["hip_load"] = float(np.mean([r["hip_pitch"]["load"] for r in pre]))
    st["hist"] = history(ln); st["pose"] = POSE[ln]; starts[ln] = st
# r(cx) per pose from sweep rows only, to take the COM part out of the start residuals
sw = [(ln, r) for ln, r, ph in stat if ph == "sweep" and 10 <= r["cx"] <= 24]
def fitpose(pose):
    x = np.array([r["cx"] for ln, r in sw if POSE[ln] == pose]); y = np.array([r["r"] for ln, r in sw if POSE[ln] == pose])
    A = np.c_[np.ones_like(x), x]; c, *_ = np.linalg.lstsq(A, y, rcond=None); return c, float(np.std(y - A @ c)), len(x)
PF = {p: fitpose(p) for p in ("base", "one", "two")}
for p, (c, sd, n) in PF.items():
    P(f"  sweep-row fit, pose {p}: r = {c[0]:+.2f} + {c[1]:.3f} * cx (cx 10..24 mm, n {n}, rms {sd:.2f})")
for ln, st in starts.items():
    c = PF[st["pose"]][0]; st["r_minus_fit"] = st["r"] - (c[0] + c[1] * st["cx"])
    P(f"  line {ln:2d} {RES[ln-1]['sweep']:9s} {RES[ln-1]['dir']:4s} pose {st['pose']:4s} cx {st['cx']:5.2f} r {st['r']:+5.2f} "
      f"(minus pose fit {st['r_minus_fit']:+5.2f}) L-R enc {st['lr_enc']:+5.2f} ankle load {st['ankle_load']:+5.1f} | {st['hist']}")
groups = {}
for ln, st in starts.items():
    groups.setdefault(st["hist"], []).append(st["r_minus_fit"])
P("  start r minus the pose's r(cx) fit, by history:")
for g, v in groups.items():
    P(f"    {g:42s} n {len(v):2d} mean {np.mean(v):+.2f} range {min(v):+.2f}..{max(v):+.2f}")
OUT["starts"] = {str(k): v for k, v in starts.items()}; OUT["pose_fit"] = {p: [list(map(float, c)), sd, n] for p, (c, sd, n) in PF.items()}

# 1b regressions: what r follows
P("\n1b. What r follows (static sweep and start rows, cx 10..25 mm, n rows; coefficients deg per mm of offset)")
rows_reg = [(ln, r) for ln, r, ph in stat if 10 <= r["cx"] <= 25]
y = np.array([r["r"] for ln, r in rows_reg])
cols = {"cx": [r["cx"] for ln, r in rows_reg], "enc": [r["enc"] for ln, r in rows_reg],
        "knee_load": [r["knee"]["load"] for ln, r in rows_reg], "hip_load": [r["hip_pitch"]["load"] for ln, r in rows_reg],
        "pose_one": [1.0 * (POSE[ln] == "one") for ln, r in rows_reg], "pose_two": [1.0 * (POSE[ln] == "two") for ln, r in rows_reg]}
lines_ids = sorted({ln for ln, r in rows_reg})
def reg(names, per_line=False):
    X = [np.ones(len(y))] if not per_line else [np.array([1.0 * (ln == k) for ln, r in rows_reg]) for k in lines_ids]
    X = np.c_[tuple(X + [np.array(cols[n]) for n in names])]
    c, *_ = np.linalg.lstsq(X, y, rcond=None); e = y - X @ c
    coef = dict(zip(names, c[-len(names):])) if names else {}
    return coef, float(np.sqrt(np.mean(e ** 2)))
regs = [("cx", ["cx"], False), ("cx + lean (encoder pitch)", ["cx", "enc"], False), ("cx + head pose", ["cx", "pose_one", "pose_two"], False),
        ("cx + knee load + hip load", ["cx", "knee_load", "hip_load"], False), ("knee load + hip load (no cx)", ["knee_load", "hip_load"], False),
        ("per-line offset + cx", ["cx"], True), ("per-line offset + cx + lean", ["cx", "enc"], True),
        ("per-line offset + cx + knee + hip load", ["cx", "knee_load", "hip_load"], True)]
P(f"  n {len(y)}, r spread (sd) {np.std(y):.2f}")
OUT["regressions"] = {}
for name, f, pl in regs:
    c, rms = reg(f, pl); OUT["regressions"][name] = {"coef": {k: float(v) for k, v in c.items()}, "rms": rms}
    P(f"  {name:42s} rms {rms:.2f}  " + "  ".join(f"{k} {v:+.3f}" for k, v in c.items()))

# 1c load-reversal steps
P("\n1c. Steps in r where a joint's load reverses (trunk-side COM crosses the joint axis). Knee load is + (forward) and hip")
P("    load - (backward) on every static row except where listed, so the ankle is the only joint that reverses mid-sweep.")
def side_fit(pts):
    x = np.array([p[0] for p in pts]); yy = np.array([p[1] for p in pts]); A = np.c_[np.ones_like(x), x]
    c, *_ = np.linalg.lstsq(A, yy, rcond=None); return c
steps = {}
for jn in ("ankle", "hip_pitch"):
    for ln in sorted(L):
        pts = [(r[jn]["load"], r["r"], r["cx"]) for l2, r, ph in stat if l2 == ln]
        neg = [p for p in pts if -4 <= p[0] < -0.3]; pos = [p for p in pts if 0.3 < p[0] <= 4]
        if len(neg) < 2 or len(pos) < 2: continue
        cn = side_fit([(p[0], p[1]) for p in neg]); cp = side_fit([(p[0], p[1]) for p in pos])
        step = cp[0] - cn[0]
        # same with one common slope (less noise): fit r = a + b*load + s*[load>0]
        x = np.array([p[0] for p in neg + pos]); yy = np.array([p[1] for p in neg + pos]); s_ = 1.0 * (x > 0)
        c, *_ = np.linalg.lstsq(np.c_[np.ones_like(x), x, s_], yy, rcond=None)
        steps[f"{jn}:{ln}"] = {"step_two_slopes": float(step), "step_common_slope": float(c[2]), "slope_per_mm": float(c[1]),
                               "n": len(x), "cx_range": [min(p[2] for p in neg + pos), max(p[2] for p in neg + pos)]}
        P(f"  {jn:9s} line {ln:2d} {RES[ln-1]['sweep']:9s} {RES[ln-1]['dir']:4s} pose {POSE[ln]:4s} rows {len(x):2d} cx "
          f"{steps[f'{jn}:{ln}']['cx_range'][0]:.1f}..{steps[f'{jn}:{ln}']['cx_range'][1]:.1f}: step at reversal {c[2]:+.2f} deg "
          f"(two-slope fit {step:+.2f}), slope {c[1]:+.3f} deg/mm")
OUT["reversal_steps"] = steps

# 1d rear approach and front approach: r against cx near the edges
P("\n1d. r near the support edges (held row = last static row before the fall; start = line start)")
edge = {}
for ln, rows in L.items():
    s = RES[ln - 1]; fall = fall_row(s, rows)
    if not fall: continue
    h = held_row(rows, fall); st = starts[ln]
    edge[ln] = {"start_cx": st["cx"], "start_r": st["r"], "held_cx": h["cx"], "held_r": h["r"], "fall_cx": fall["cx"], "fall_r": fall["r"],
                "dr_held": h["r"] - st["r"], "dcx_held": h["cx"] - st["cx"], "held_lr": h["lr_enc"], "start_lr": st["lr_enc"]}
    P(f"  line {ln:2d} {s['sweep']:9s} {s['dir']:4s} pose {POSE[ln]:4s} start cx {st['cx']:5.2f} r {st['r']:+5.2f} -> held cx {h['cx']:5.2f} "
      f"r {h['r']:+5.2f} (dr {h['r']-st['r']:+5.2f}) -> fall row cx {fall['cx']:5.2f} r {fall['r']:+5.2f}; L-R enc start {st['lr_enc']:+.2f} held {h['lr_enc']:+.2f}")
OUT["edges"] = {str(k): v for k, v in edge.items()}
lr_all = [r["lr_enc"] for ln, r, ph in stat]
P(f"  left-minus-right encoder trunk pitch on static rows: {min(lr_all):+.2f}..{max(lr_all):+.2f} deg (mean {np.mean(lr_all):+.2f}): "
  "both feet cannot be flat on a rigid robot unless this is constant")

# ---------------------------------------------------------------- Part 2
P("\nPART 2. Tip limits with the IMU as the truth for trunk attitude")
# profile relative to the ankle axis (stand pose, both feet averaged; ankle anchor fixed in the foot frame)
st0 = FK["stand"]; ax0 = (st0["left"]["ankle"]["a"][0] + st0["right"]["ankle"]["a"][0]) / 2; az0 = (st0["left"]["ankle"]["a"][1] + st0["right"]["ankle"]["a"][1]) / 2
prof = {}
for name, pr in PROF.items():
    for x, z in pr:
        prof[x] = max(prof.get(x, -1e9), z)  # conservative envelope of the two feet (higher of the two lows)
prof = sorted(prof.items())
def contact(phi):
    """Lowest sole point (rel. ankle axis, x horizontal) after pitching the rigid model foot by phi (+ toe down)."""
    pts = [rot(x - ax0, z - az0, phi) for x, z in prof]
    zmin = min(p[1] for p in pts); low = [p for p in pts if p[1] < zmin + 0.2]
    return min(p[0] for p in low), max(p[0] for p in low), zmin
E_REAR = (6.24 - ax0, 8.0 - ax0); E_TOE = 47.5 - ax0
P(f"  ankle axis {ax0:.2f} mm ahead of the heel, {az0:.2f} mm above the sole frame; flat-foot rear edge {E_REAR[0]:+.2f}..{E_REAR[1]:+.2f}, "
  f"flat-face toe end {E_TOE:+.2f} mm from the ankle axis")
def cases(r):
    a = r["ankle"]; hp = r["hip_pitch"]; ax, az = a["ax"], a["az"]
    flat = r["cx"] - ax
    # A1: everything rotates by r (foot rocks on the floor; the pivot point does not change horizontal distances)
    xA, _ = rot(r["cx"] - ax, r["cz"] - az, r["r"])
    # A2: play at the ankle, foot stays flat: only the trunk side of the ankle rotates
    xu, _ = rot(a["ux"] - ax, a["uz"] - az, r["r"])
    xA2 = (a["m"] * xu + (M - a["m"]) * (r["foot_x"] - ax)) / M
    # B: play at the hip, legs and feet as the encoders say
    hx, hz = hp["ax"], hp["az"]; ux, uz = rot(hp["ux"] - hx, hp["uz"] - hz, r["r"])
    xB = (r["cx"] * M + hp["m"] * ((hx + ux) - hp["ux"])) / M - ax
    return {"flat": flat, "A": xA, "A_anklejoint": xA2, "B": xB, "phi_A": r["r"]}
def margins(c, d):
    """COM minus support point, mm (+ = model COM ahead of the support point). Rear tips: heel side; front tips: toe side."""
    if d == "back":
        lo, hi, _ = contact(c["phi_A"])
        return {"flat": (c["flat"] - E_REAR[1], c["flat"] - E_REAR[0]), "A": (c["A"] - hi, c["A"] - lo),
                "A_anklejoint": (c["A_anklejoint"] - E_REAR[1], c["A_anklejoint"] - E_REAR[0]), "B": (c["B"] - E_REAR[1], c["B"] - E_REAR[0])}
    zt = dict(prof)[47.5] - az0; xt, _ = rot(E_TOE, zt, c["phi_A"])
    return {"flat": (c["flat"] - E_TOE,) * 2, "A": (c["A"] - xt,) * 2, "A_anklejoint": (c["A_anklejoint"] - E_TOE,) * 2, "B": (c["B"] - E_TOE,) * 2}
USED = {"back": {"base": [2, 5], "two": [19], "one": []}, "fwd": {"base": [6, 7, 8], "one": [14, 15, 16], "two": [21, 22]}}
SLIP = {"back": {"one": [13], "base": [], "two": []}, "fwd": {"two": [20], "base": [], "one": []}}
tips = {}
for ln, rows in L.items():
    s = RES[ln - 1]; fall = fall_row(s, rows)
    if not fall: continue
    h = held_row(rows, fall)
    ch, cf = cases(h), cases(fall)
    tips[ln] = {"held": ch, "fall": cf, "held_r": h["r"], "fall_r": fall["r"], "held_cx": h["cx"], "fall_cx": fall["cx"],
                "m_held": margins(ch, s["dir"]), "m_fall": margins(cf, s["dir"])}
P("  per line, COM ahead of the ankle axis (world, mm) at [held, fall row]; foot pitch in case A = r")
for ln, t in tips.items():
    s = RES[ln - 1]
    P(f"  line {ln:2d} {s['sweep']:9s} {s['dir']:4s} pose {POSE[ln]:4s} r [{t['held_r']:+.2f}, {t['fall_r']:+.2f}] "
      + " ".join(f"{k} [{t['held'][k]:+6.2f}, {t['fall'][k]:+6.2f}]" for k in ("flat", "A", "A_anklejoint", "B")))
OUT["tips"] = {str(k): v for k, v in tips.items()}
def bracket(lns, key, d):
    lo = [min(tips[l]["held"][key], tips[l]["fall"][key]) for l in lns]; hi = [max(tips[l]["held"][key], tips[l]["fall"][key]) for l in lns]
    ov = (max(lo), min(hi)); return ov if ov[0] <= ov[1] else ("no overlap", min(lo), max(hi))
P("\n  LIMITS per head pose: overlap of the used [held, fall] brackets (or the spread when they do not overlap), mm ahead of the ankle axis")
LIM = {}
for d in ("back", "fwd"):
    for pose in ("base", "one", "two"):
        lns = USED[d][pose] or SLIP[d][pose]
        if not lns: continue
        tag = "used" if USED[d][pose] else "slip line only"
        row = {k: bracket(lns, k, d) for k in ("flat", "A", "A_anklejoint", "B")}
        rr = [tips[l]["held_r"] for l in lns] + [tips[l]["fall_r"] for l in lns]
        LIM[f"{d}:{pose}"] = {"lines": lns, "tag": tag, **row, "r_range": [min(rr), max(rr)]}
        fmt = lambda v: f"[{v[0]:+.2f}, {v[1]:+.2f}]" if v[0] != "no overlap" else f"no overlap, spread [{v[1]:+.2f}, {v[2]:+.2f}]"
        P(f"  {d:4s} pose {pose:4s} lines {lns} ({tag}) r {min(rr):+.2f}..{max(rr):+.2f} deg | flat {fmt(row['flat'])} (= {fmt(tuple(v + ax0 if isinstance(v, float) else v for v in row['flat']))} from heel)"
          f" | A {fmt(row['A'])} | A(ankle joint, foot flat) {fmt(row['A_anklejoint'])} | B {fmt(row['B'])}")
OUT["limits"] = LIM
P("\n  REAL MINUS MODEL at the support point (+ = real COM further back; model COM minus support point at the tip, rear tips)")
RMM = {}
for pose in ("base", "two", "one"):
    lns = USED["back"][pose] or SLIP["back"][pose]
    for k in ("flat", "A", "A_anklejoint", "B"):
        vals = []
        for l in lns:
            vals += [tips[l]["m_held"][k][0], tips[l]["m_held"][k][1], tips[l]["m_fall"][k][0], tips[l]["m_fall"][k][1]]
        # central: overlap of held/fall brackets at the mid edge
        mids = [((tips[l]["m_held"][k][0] + tips[l]["m_held"][k][1]) / 2, (tips[l]["m_fall"][k][0] + tips[l]["m_fall"][k][1]) / 2) for l in lns]
        lo = max(min(a, b) for a, b in mids); hi = min(max(a, b) for a, b in mids)
        RMM[f"{pose}:{k}"] = {"range": [min(vals), max(vals)], "mid_overlap": [lo, hi]}
        P(f"  pose {pose:4s} lines {lns} {k:13s} range {min(vals):+.2f}..{max(vals):+.2f}  (mid-edge overlap {lo:+.2f}..{hi:+.2f})")
P("  front tips, model COM minus the toe support point (- = model COM behind the toe):")
for pose in ("base", "one", "two"):
    lns = USED["fwd"][pose]
    for k in ("flat", "A", "B"):
        v = [tips[l]["m_held"][k][0] for l in lns] + [tips[l]["m_fall"][k][0] for l in lns]
        RMM[f"front:{pose}:{k}"] = [min(v), max(v)]
    P(f"  pose {pose:4s} lines {lns} flat {RMM[f'front:{pose}:flat'][0]:+.1f}..{RMM[f'front:{pose}:flat'][1]:+.1f}  A {RMM[f'front:{pose}:A'][0]:+.1f}..{RMM[f'front:{pose}:A'][1]:+.1f}  "
      f"B {RMM[f'front:{pose}:B'][0]:+.1f}..{RMM[f'front:{pose}:B'][1]:+.1f}")
P("  HELD rows only (robot at rest >= 0.25 s), rear tips, model COM minus heel support point (range over the edge band):")
for ln in (2, 5, 19, 13):
    t = tips[ln]; mh = t["m_held"]; lo, hi, _ = contact(t["held"]["phi_A"])
    RMM[f"held:{ln}"] = {k: list(mh[k]) for k in mh}
    P(f"  line {ln:2d} pose {POSE[ln]:4s} r {t['held_r']:+.2f}: flat {mh['flat'][0]:+.2f}..{mh['flat'][1]:+.2f}  A {mh['A'][0]:+.2f}..{mh['A'][1]:+.2f} "
      f"(rigid heel contact at {lo + ax0:.1f}..{hi + ax0:.1f} mm from heel)  A(ankle joint) {mh['A_anklejoint'][0]:+.2f}..{mh['A_anklejoint'][1]:+.2f}  B {mh['B'][0]:+.2f}..{mh['B'][1]:+.2f}")
    # IMU zero offset that would make case A balance on the rigid heel at this held row (rearmost point of the 0.2 mm band)
    hrow = next(rr for rr in L[ln] if abs(rr["cx"] - t["held_cx"]) < 1e-9 and abs(rr["r"] - t["held_r"]) < 1e-9)
    for dd in np.arange(0, 8.01, 0.05):
        c2 = cases({**hrow, "r": t["held_r"] + dd}); lo2, hi2, _ = contact(c2["phi_A"])
        if c2["A"] - lo2 >= 0:
            RMM[f"held:{ln}"]["A_needs_imu_offset_deg"] = float(dd); P(f"        case A balances on the rigid model heel only if the true r is {dd:+.2f} deg above the logged r"); break
    # how far behind the model heel end (x 0) the support must reach for case A to balance as logged
    P(f"        case A as logged needs support at {t['held']['A'] + ax0:+.2f} mm from the heel reference in the foot's flat frame")
for ln in (6, 7, 8, 14, 15, 16, 21, 22):
    t = tips[ln]; mh = t["m_held"]
    P(f"  front line {ln:2d} pose {POSE[ln]:4s} held r {t['held_r']:+.2f}: model COM minus toe flat {mh['flat'][0]:+.1f} A {mh['A'][0]:+.1f} B {mh['B'][0]:+.1f}")
sr = [st["r_minus_fit"] for ln, st in starts.items()]
P(f"\n  start residual minus pose fit, all 22 starts: sd {np.std(sr):.2f}, range {min(sr):+.2f}..{max(sr):+.2f} deg")
OUT["real_minus_model"] = RMM
# sensitivity
s_ = cases({**L[5][0], "r": L[5][0]["r"] + 1.0}); s0 = cases(L[5][0])
P(f"\n  sensitivity at a stand row: 1 deg of r moves the COM {s_['A']-s0['A']:+.2f} mm (case A), {s_['B']-s0['B']:+.2f} mm (case B); "
  "IMU pitch trim uncertainty about 1 deg (CURRENT-STATE imu_mount_trim) enters the same way")
OUT["sens_mm_per_deg"] = {"A": s_["A"] - s0["A"], "B": s_["B"] - s0["B"]}
json.dump(OUT, open(sys.argv[1], "w"), indent=1, default=float)
