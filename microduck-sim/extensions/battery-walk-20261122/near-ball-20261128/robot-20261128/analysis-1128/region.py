"""Pick region of 2026-11-28 18:46 to 19:26 (hand-placed ball, camera-measured, straight or sideways bite).

1. one list of every trial that bit (pick-map/ t01, t02b, r01..r10 traces and pickrun/<stamp>/), no duplicates
2. hold rate by place (toe-relative cm), the hold envelope and the nearest misses on each side
3. per bite with a 50 Hz brain slice: the mouth_tip site (DuckKin FK on the logged joints and gb) at the moment the
   beaks meet, relative to the measured ball, both expressed against the feet (mid-sole point and sole heading,
   feet assumed not to slide between measurement and meet, as in bite_skew.py)

usage: python region.py   (writes region.json beside this file)"""
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
MAC = "/Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac"
sys.path.insert(0, MAC)
import duck_kin as dk  # noqa: E402
import pick_map  # noqa: E402
import seepick as sp  # noqa: E402

NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
K = dk.DuckKin()
PICK_FILES = "/Users/xiangzheng/duck-logs/a7z-20261128/pick-files"


def jl(fn):
    out = []
    for line in open(fn):
        try:
            out.append(json.loads(line))
        except Exception:
            pass
    return out


def hms(t):
    import datetime
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S")


# --- feet frame (bite_skew.py) ----------------------------------------------------------------------------------
def feet_frame(q, gb):
    Rs, ps = K.place(q, gb)
    cs, hd = [], []
    for g in K.feet:
        v = (g["v"] @ g["R"].T + g["p"]) @ Rs[g["body"]].T + ps[g["body"]]
        cs.append(v.mean(0)[:2])
        xy = v[:, :2] - v[:, :2].mean(0)
        a = np.linalg.eigh(xy.T @ xy)[1][:, -1]
        a = -a if a[0] < 0 else a
        hd.append(math.atan2(a[1], a[0]))
    return (cs[0] + cs[1]) / 2, float(np.mean(hd))


def to_feet(p, c, h):
    d = np.asarray(p[:2], float) - c
    return np.array([math.cos(h) * d[0] + math.sin(h) * d[1], -math.sin(h) * d[0] + math.cos(h) * d[1]])


# --- trials from a pick_map tick trace ---------------------------------------------------------------------------
def from_trace(fn, stamp):
    rows = jl(fn)
    if not rows:
        return None
    start = next((r for r in rows if str(r.get("why", "")).startswith("pick map:")), None)
    if start is None:
        return dict(stamp=stamp, bit=False, why="no pick started in the trace", source=fn)
    t_pick = start["t"]
    aims = [r["meas"] for r in rows if r.get("phase") == "aim" and "meas" in r and r["t"] <= t_pick]
    last = aims[-pick_map.rsm.MEASURE_N:]
    sent = next(r["sent"]["object"] for r in rows if isinstance(r.get("sent"), dict) and r["sent"].get("mode") == "seepick")
    headq = [r["head_q"] for r in rows if "head_q" in r and r["t"] <= t_pick]
    samples = [(r["t"], r["jaw_deg"]) for r in rows if "jaw_deg" in r]
    jr = pick_map.jaw_reading(samples, t_pick)
    return dict(stamp=stamp, bit=True, source=fn, t_pick=t_pick, x=float(np.median([m["x"] for m in last])),
                y=float(np.median([m["y"] for m in last])), meas_v_px=last[-1].get("v"), n_meas=len(last),
                sent=dict(x=sent["x"], y=sent["y"]), head_q_meas=headq[-1] if headq else None,
                jaw_trace=jr, jaw_last=samples[-1][1] if samples else None,
                t_last_pick_row=samples[-1][0] - t_pick if samples else None)


# --- brain slice analysis ----------------------------------------------------------------------------------------
def brain_bite(bfn, ball, t_meas, t_pick, t_meet_rel):
    R = [r for r in jl(bfn) if r.get("q") and r.get("gb")]
    tt = np.array([r["t"] for r in R])
    q_of = lambda r: dict(zip(NAMES, r["q"]))
    i0 = int(np.argmin(abs(tt - t_meas)))
    c0, h0 = feet_frame(q_of(R[i0]), R[i0]["gb"])
    toe = max(K.toe_front(q_of(R[i0]), R[i0]["gb"]))
    ball_f = to_feet(ball, c0, h0)
    sp_rows = [i for i, r in enumerate(R) if r.get("mode") == "seepick"]
    if t_meet_rel is None:   # no record: pick_map.jaw_reading on the brain's own jaw samples
        jr = pick_map.jaw_reading([(r["t"], r.get("jaw_deg")) for r in R], t_pick)
        t_meet_rel = jr["t_meet"] if jr else None
        how = "brain jaw samples (pick_map.jaw_reading)"
    else:
        how = "pick_map record t_meet"
    out = dict(toe_x_meas=toe, ball_feet=ball_f.round(4).tolist(), meet_from=how)
    if t_meet_rel is None:
        out["meet"] = None
        return out

    def tip_rel(i):
        r = R[i]
        p = K.mouth_tip(q_of(r), r["gb"])
        c, h = feet_frame(q_of(r), r["gb"])
        f = to_feet(p, c, h)
        return f - ball_f, float(p[2]), math.degrees(h - h0)

    im = int(np.argmin(abs(tt - (t_pick + t_meet_rel))))
    d, z, dh = tip_rel(im)
    # path from the pick start to 0.2 s after the meet: nearest xy approach and the deepest (lowest) tip
    path = []
    for i in range(sp_rows[0] if sp_rows else i0, min(len(R), im + 11)):
        di, zi, _ = tip_rel(i)
        path.append((tt[i] - t_pick, di, zi))
    # close start: pick_map.jaw_reading's rule (opening peak within PEAK_WIN_S, first sample FALL_DEG below its plateau
    # after FALL_AFTER_S) on the brain's own jaw samples
    jt = [(tt[i], R[i].get("jaw_deg")) for i in range(len(R)) if R[i].get("jaw_deg") is not None]
    ja, jd = np.array([a for a, _ in jt]), np.array([b for _, b in jt], float)
    m = (ja > t_pick) & (ja < t_pick + pick_map.PEAK_WIN_S)
    ipk = int(np.argmax(np.where(m, jd, -99.0)))
    plateau = float(np.max(jd[(ja >= ja[ipk]) & (ja <= ja[ipk] + pick_map.PLATEAU_S)]))
    jf = next((k for k in range(ipk, len(jd)) if jd[k] < plateau - pick_map.FALL_DEG
               and ja[k] > t_pick + pick_map.FALL_AFTER_S), None)
    if jf is not None:
        ic = int(np.argmin(abs(tt - ja[jf])))
        dcl, zcl, _ = tip_rel(ic)
        rc = R[ic]
        f_c = dcl + ball_f   # tip relative to the feet, then placed in the measurement-time foot frame
        tip_meas = c0 + np.array([math.cos(h0) * f_c[0] - math.sin(h0) * f_c[1],
                                  math.sin(h0) * f_c[0] + math.cos(h0) * f_c[1]])
        # deepest bow before the close: lowest neck reading between the pick start and the close start
        ib = min(range(sp_rows[0] if sp_rows else i0, ic + 1), key=lambda i: R[i]["q"][11])
        out["close_start"] = dict(t_rel=round(float(tt[ic] - t_pick), 3), jaw_deg=rc.get("jaw_deg"),
                                  tip_minus_ball_cm=(dcl * 100).round(1).tolist(), tip_z_cm=round(zcl * 100, 1),
                                  tip_foot_m=tip_meas.round(4).tolist(),
                                  joints=dict(neck=round(rc["q"][11], 3), head_pitch=round(rc["q"][10], 3),
                                              hip_pitch_L=round(rc["q"][7], 3), hip_pitch_R=round(rc["q"][2], 3),
                                              knee_L=round(rc["q"][6], 3), knee_R=round(rc["q"][1], 3),
                                              gb=rc["gb"]),
                                  deepest_bow=dict(t_rel=round(float(tt[ib] - t_pick), 3), neck=round(R[ib]["q"][11], 3),
                                                   hip_pitch_L=round(R[ib]["q"][7], 3),
                                                   hip_pitch_R=round(R[ib]["q"][2], 3), gb=R[ib]["gb"]))
        # the furthest forward the tip got (measurement foot frame) from the pick start to the close start
        best = None
        for i in range(sp_rows[0] if sp_rows else i0, ic + 1):
            di, _, _ = tip_rel(i)
            fi = di + ball_f
            xi = c0[0] + math.cos(h0) * fi[0] - math.sin(h0) * fi[1]
            if best is None or xi > best[0]:
                best = (xi, float(tt[i] - t_pick))
        out["close_start"]["max_tip_x_before_close_m"] = round(best[0], 4)
    near = min(path, key=lambda p: float(np.hypot(*p[1])))
    low = min(path, key=lambda p: p[2])
    maxx = max(path, key=lambda p: p[1][0])
    r_m = R[im]
    out.update(meet=dict(t_rel=round(t_meet_rel, 3), tip_minus_ball_cm=(d * 100).round(1).tolist(),
                         tip_z_cm=round(z * 100, 1), feet_heading_change_deg=round(dh, 1),
                         neck=round(r_m["q"][11], 3), hip_pitch_LR=[round(r_m["q"][7], 3), round(r_m["q"][2], 3)],
                         gb=r_m["gb"]),
               nearest=dict(t_rel=round(near[0], 3), tip_minus_ball_cm=(near[1] * 100).round(1).tolist(),
                            tip_z_cm=round(near[2] * 100, 1)),
               lowest=dict(t_rel=round(low[0], 3), tip_minus_ball_cm=(low[1] * 100).round(1).tolist(),
                           tip_z_cm=round(low[2] * 100, 1)),
               furthest_fwd=dict(t_rel=round(maxx[0], 3), tip_minus_ball_cm=(maxx[1] * 100).round(1).tolist(),
                                 tip_z_cm=round(maxx[2] * 100, 1)))
    return out


def main():
    res = {json.loads(l)["stamp"]: json.loads(l) for l in open(os.path.join(ROOT, "pickrun/results.jsonl"))}
    trials = []
    # pick-map traces: t01, t02b, r01..r10
    # the robot's own copies (they include t01, t02, t03, t03b json); brain slices cut by cut_slices.py
    for fn in sorted(glob.glob(os.path.join(PICK_FILES, "pick_map_1128_*.jsonl"))):
        tag = os.path.basename(fn)[len("pick_map_1128_"):-len(".jsonl")]
        tr = from_trace(fn, "1128-" + tag)
        if tr is None:
            trials.append(dict(stamp="1128-" + tag, bit=False, why="empty trace", source=fn))
            continue
        js = fn[:-1]   # .json beside it
        rec = None
        if os.path.exists(js):
            d = json.load(open(js))
            rec = d["records"][0] if d["records"] else None
            tr["aborted"] = d.get("aborted")
        tr["record"] = rec
        tr["result_row"] = res.get(tr["stamp"])
        sl = os.path.join(HERE, "slices", tr["stamp"] + ".jsonl")
        if tr.get("bit") and os.path.exists(sl):
            t_meas = (rec or {}).get("times", {}).get("measured", tr["t_pick"])
            tr["brain"] = brain_bite(sl, (tr["x"], tr["y"]), t_meas, tr["t_pick"], (rec or {}).get("t_meet"))
        trials.append(tr)
    # pickrun runs
    for d in sorted(glob.glob(os.path.join(ROOT, "pickrun/1128-*"))):
        stamp = os.path.basename(d)
        pj, tj, bj = (os.path.join(d, n) for n in ("pick_map.json", "pick_map.jsonl", "brain_slice.jsonl"))
        tr = from_trace(tj, stamp) if os.path.exists(tj) else dict(stamp=stamp, bit=False, why="no trace")
        if tr is None:
            tr = dict(stamp=stamp, bit=False, why="empty trace")
        tr["source"] = d
        rec = None
        if os.path.exists(pj):
            dd = json.load(open(pj))
            rec = dd["records"][0] if dd["records"] else None
            tr["aborted"] = dd.get("aborted")
        tr["record"] = rec
        tr["result_row"] = res.get(stamp)
        if tr.get("bit") and os.path.exists(bj):
            t_meas = (rec or {}).get("times", {}).get("measured", tr["t_pick"])
            tm = (rec or {}).get("t_meet")
            tr["brain"] = brain_bite(bj, (tr["x"], tr["y"]), t_meas, tr["t_pick"], tm)
        trials.append(tr)

    # outcome per bite
    toe_known = [t["record"]["toe_x"] for t in trials if t.get("bit") and t.get("record")]
    toe_med = float(np.median(toe_known))
    bites = []
    for t in trials:
        if not t.get("bit"):
            continue
        rec, row = t.get("record"), t.get("result_row") or {}
        jaw = rec.get("jaw_deg") if rec else None
        jaw_src = "pick_map record" if jaw is not None else None
        if jaw is None and t.get("jaw_trace"):
            jaw, jaw_src = t["jaw_trace"]["jaw_deg"], "trace jaw samples (pick_map.jaw_reading)"
        if jaw is None and t.get("brain") is not None and t["brain"].get("meet"):
            pass
        fell = row.get("result") == "摔倒" or (t.get("aborted") and ("倾斜" in t["aborted"] or "离开" in t["aborted"]))
        if fell:
            outcome = "fell"
        elif jaw is None:
            outcome = "aborted"
        else:
            outcome = "held" if jaw > pick_map.HOLD_JAW_DEG else "miss"
        if rec:
            toe, toe_src = rec["toe_x"], "pick_map record (toe_front)"
        elif t.get("brain"):
            toe, toe_src = t["brain"]["toe_x_meas"], "brain slice toe_front at measurement"
        else:
            toe, toe_src = toe_med, "INFERRED: median toe_x of the recorded trials"
        b = dict(stamp=t["stamp"], time=hms(t["t_pick"]), x=round(t["x"], 4), y=round(t["y"], 4),
                 ahead_cm=round((t["x"] - toe) * 100, 1), left_cm=round(t["y"] * 100, 1), toe_x=round(toe, 4),
                 toe_src=toe_src, sent=t["sent"], straight=t["sent"]["y"] == 0.0, outcome=outcome,
                 jaw_deg=None if jaw is None else round(jaw, 1), jaw_src=jaw_src, measured_by="camera (seepick.measure, "
                 f"median of {t['n_meas']} standing sightings)", meas_v_px=t.get("meas_v_px"),
                 head_q_meas=t.get("head_q_meas"), aborted=t.get("aborted"), brain=t.get("brain"),
                 why=row.get("why"))
        if outcome == "fell" and jaw is not None:
            b["jaw_before_fall"] = round(jaw, 1)
        bites.append(b)
    bites.sort(key=lambda b: b["time"])
    nobite = [dict(stamp=t["stamp"], why=t.get("why") or (t.get("result_row") or {}).get("why")
                   or ((t.get("record") or {}).get("skipped")) or t.get("aborted")) for t in trials if not t.get("bit")]
    for t in trials:   # skipped tries (measured, not bitten) carry a place too
        rec = t.get("record")
        if rec and rec.get("skipped"):
            for n in nobite:
                if n["stamp"] == t["stamp"]:
                    n.update(ahead_cm=round(rec["ahead_cm"], 1), left_cm=round(rec["left_cm"], 1), why=rec["skipped"])

    # refusals: every skipped try with its measured place, the code's accepted region at that time (git log of
    # pick_map.py: 7471c28b 19:21:29 FAR_X_M 0.135 -> 0.10; a88e0987 19:23:35 beak-width skip) and the printed sheet
    # (bite_grid.py made at FAR_X_M 0.135, SIDE_Y_M 0.06: green 3 to 10.5 cm ahead, |left| <= 6 cm, yellow to 11.5)
    refusals = []
    for t in trials:
        rec = t.get("record") or {}
        d = json.load(open(os.path.join(t["source"], "pick_map.json"))) if os.path.isdir(t["source"]) and \
            os.path.exists(os.path.join(t["source"], "pick_map.json")) else None
        for r in (d or {}).get("records", []):
            if not r.get("skipped"):
                continue
            tt_ = r["times"]["measured"]
            hm = hms(tt_)
            far = 0.10 if hm >= "19:21:29" else 0.135
            beak = hm >= "19:23:35"
            refusals.append(dict(stamp=t["stamp"], time=hm, ahead_cm=round(r["ahead_cm"], 1), left_cm=round(r["left_cm"], 1),
                                 x=round(r["x"], 4), y=round(r["y"], 4), size=round(r["size"], 4), rule=r["skipped"],
                                 code_accepts=dict(ahead_cm=[3.0, round((far - r["toe_x"]) * 100, 1)],
                                                   left_cm=[-1.0, 6.0] if beak else [-6.0, 6.0]),
                                 paper_green=dict(ahead_cm=[3.0, 10.5], left_cm=[-6.0, 6.0]),
                                 on_paper_green=3.0 <= r["ahead_cm"] <= 10.5 and abs(r["left_cm"]) <= 6.0))
    counts = {}
    for b in bites:
        counts[b["outcome"]] = counts.get(b["outcome"], 0) + 1

    # bins: 2 cm x 2 cm, then coarse
    def binned(step_a, step_l, a0=0.0, l0=0.0):
        cells = {}
        for b in bites:
            ka = math.floor((b["ahead_cm"] - a0) / step_a) * step_a + a0
            kl = math.floor((b["left_cm"] - l0) / step_l) * step_l + l0
            k = f"ahead {ka:.0f}..{ka + step_a:.0f} cm, left {kl:+.0f}..{kl + step_l:+.0f} cm"
            c = cells.setdefault(k, dict(n=0, held=0, miss=0, fell=0, stamps=[]))
            c["n"] += 1
            c[b["outcome"]] = c.get(b["outcome"], 0) + 1
            c["stamps"].append(b["stamp"])
        return dict(sorted(cells.items()))

    holds = [b for b in bites if b["outcome"] == "held"]
    env = dict(ahead_cm=[min(b["ahead_cm"] for b in holds), max(b["ahead_cm"] for b in holds)],
               left_cm=[min(b["left_cm"] for b in holds), max(b["left_cm"] for b in holds)],
               x=[min(b["x"] for b in holds), max(b["x"] for b in holds)])
    for r in refusals:
        print("refused", r)
    out = dict(window="2026-11-28 18:46 to 19:26", counts=counts, n_bites=len(bites), bites=bites, not_bitten=nobite,
               refusals=refusals,
               bins_2x2=binned(2, 2), bins_coarse=binned(3, 4, a0=2, l0=-6), hold_envelope=env,
               constants=dict(BITE_Y=sp.BITE_Y, BEAK_HALF_M=sp.BEAK_HALF_M, HOLD_JAW_DEG=pick_map.HOLD_JAW_DEG))
    json.dump(out, open(os.path.join(HERE, "region.json"), "w"), indent=1, ensure_ascii=False, default=float)
    for b in bites:
        m = (b.get("brain") or {}).get("meet")
        mt = f" tip-ball {m['tip_minus_ball_cm']} z {m['tip_z_cm']}" if m else ""
        nr = (b.get("brain") or {}).get("close_start")
        nt = (f" CLOSE {nr['tip_minus_ball_cm']} z {nr['tip_z_cm']} @{nr['t_rel']} tipx {nr['tip_foot_m'][0]:.4f} "
              f"maxx {nr['max_tip_x_before_close_m']:.4f} J {nr['joints']['neck']},{nr['joints']['head_pitch']},"
              f"{nr['joints']['hip_pitch_L']},{nr['joints']['hip_pitch_R']} gbx {nr['joints']['gb'][0]} "
              f"bow {nr['deepest_bow']['neck']},{nr['deepest_bow']['hip_pitch_L']},{nr['deepest_bow']['hip_pitch_R']},"
              f"{nr['deepest_bow']['gb'][0]}") if nr else ""
        mt = ""
        print(f"{b['time']} {b['stamp']:12} ahead {b['ahead_cm']:5.1f} left {b['left_cm']:+5.1f} x {b['x']:.3f} "
              f"y {b['y']:+.3f} sent ({b['sent']['x']:.3f},{b['sent']['y']:+.3f}) {b['outcome']:5} jaw {b['jaw_deg']} "
              f"toe {b['toe_src'][:8]} v {b['meas_v_px']} hq {b['head_q_meas']}{mt}{nt}")
    print(counts)
    for n in nobite:
        print("no bite", n)
    print(json.dumps(out["bins_2x2"], ensure_ascii=False))
    print(json.dumps(out["bins_coarse"], ensure_ascii=False))
    print(env)


if __name__ == "__main__":
    main()
