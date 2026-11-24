"""Walk comparison, S3 wh-2 model_5999 (2026-11-24 13:04 log) against S2 b2 (2026-11-23 22:58 log). MacBook, read-only.
Usage: ~/.venvs/microduck-dyn/bin/python walk_compare.py > walk_compare_raw.txt

Reuses the S2 scripts unchanged, pointed at this checkout (as robot-session-20261124/steadiness.py does):
- s2-b2/analyse.py (run with runpy): straight vx 0.25 presses, j3 (jumps/s first 3 s), slow yaw-rate sd, turn_sd,
  frac_turn_ge1, pitch, fall attempts.
- s2-b1/feel.py: its presses() and steps() and its loop body (copied below line for line, plus per-press records):
  turn stutter share, mean |yaw rate|, rate cv; straight and backward step rate and knee-difference amplitude.
- s2-extra/extract.py one() + readings.py + hipyaw_fixed.py collect(): hip yaw means in joint-ID order (the corrected
  2026-11-24 reading; the handoff section 4 L/R numbers used the wrong index).
- s2-asym/asym.py read()/yaw_series()/turns(): every turn-in-place press of any length (rate over the press).
Added here (new, not from an S2 script): backward peak tilt, pitch mean/sd, yaw drift rate, turn-input clamp share
(frac |turn| >= 0.999, the straight_stability rule applied to backward presses), self stops (walk -> stand with no
stand command), forward-with-turn presses, peak tilt on straight presses.
Today's log is cut at first-row t + 134 s (walk part only; sit/bend tests after it are ignored)."""
import json
import os
import runpy
import sys
from collections import Counter

import numpy as np

E = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
for d in ("straight-stability-20261123", "fall-anatomy-20261123", "gap-c2-20261122"):
    sys.path.append(os.path.join(E, d))
import straight_stability as ss  # noqa: E402
import fall_anatomy as fa  # noqa: E402

RL3 = os.path.join(E, "robot-logs-20261123")
HERE = os.path.join(E, "robot-logs-20261124")
WORK = os.path.join(HERE, "walk_compare")
os.makedirs(WORK, exist_ok=True)
TODAY_FULL = os.path.join(HERE, "duck_wired_log_deploy1124-130450.jsonl")
TODAY = os.path.join(WORK, "deploy1124-130450_walk_0_134s.jsonl")
B2_FULL = os.path.join(RL3, "s2-b2", "duck_wired_log_app1123-225839.jsonl")
# b2: cut at 383 s, before the third walk attempt ('caught' by attempts(), 383.8 s on; its presses show 0 action jumps
# and 0.2 Hz steps). With this cut analyse.py and feel.py reproduce the handoff b2 numbers (6.59 / 17.6 / 0.389,
# 3.93 Hz / 0.12 rad, pause share 0.17), which were computed on log_trim.jsonl.
B2 = os.path.join(WORK, "app1123-225839_walk_0_383s.jsonl")


def make_slice(src, dst, secs):
    t0 = None
    with open(src) as f, open(dst, "w") as g:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if "t" not in r:
                continue
            if t0 is None:
                t0 = r["t"]
            if r["t"] < t0 + secs:
                g.write(line)
    return t0


LOGS = {"S3_wh2_5999": TODAY, "S2_b2": B2}


def tilt(gb):
    gb = np.asarray(gb, float)
    n = np.linalg.norm(gb, axis=1)
    return np.degrees(np.arccos(np.clip(-gb[:, 2] / n, -1, 1)))


# ---------- 1. analyse.py unchanged (straight presses, attempts) ----------
def run_analyse(lab, path):
    pre = os.path.join(WORK, lab)
    old = sys.argv
    sys.argv = ["analyse.py", path, pre]
    try:
        runpy.run_path(os.path.join(RL3, "s2-b2", "analyse.py"), run_name="__main__")
    finally:
        sys.argv = old
    return json.load(open(pre + "_result.json"))


# ---------- 2. feel.py functions, loop body with per-press records ----------
def feel_funcs():
    src = open(os.path.join(RL3, "s2-b1", "feel.py")).read()
    defs = src.split("for g,paths in G.items():")[0]
    lines = [ln for ln in defs.splitlines() if not ln.startswith(("EM=", "sys.path", "RL=", "G=", '   "b2"'))]
    ns = {"ss": ss, "np": np, "os": os}
    exec("\n".join(lines), ns)  # noqa: S102
    return ns["presses"], ns["steps"]


def feel(path, presses, steps):
    T, S, B, rec = [], [], [], []
    rows = ss.load(path)
    t = np.array([r["t"] for r in rows]); y = np.array(ss.robot_yaw(rows), float)
    for a, b, k in presses(rows):
        m = (t >= a + 0.5) & (t <= b); W = [r for r, q in zip(rows, m) if q]
        if len(W) < 50 or b - a < 2.5: continue
        vx, vy, vt = k
        if vx == 0 and abs(abs(vt) - 0.5) < 0.01:
            yr = np.degrees(np.abs(ss.rate(t[m], np.radians(y[m]), half=0.1)))
            yr = yr[np.isfinite(yr)]; mean = yr.mean()
            T.append((mean, float(np.mean(yr < 0.25 * mean)), float(yr.std() / mean)))
            rec.append(dict(kind="turn", k=k, t=a, dur=b - a, mean=mean, pause=T[-1][1], cv=T[-1][2]))
        elif vx == 0.25 and vy == 0 and vt == 0:
            S.append(steps(W)); rec.append(dict(kind="straight", k=k, t=a, dur=b - a, hz=S[-1][0], amp=S[-1][1]))
        elif vx < 0 and vy == 0 and vt == 0:
            B.append(steps(W))
            gb = [r["gb"] for r in W]
            p, ro = fa.pr(gb)
            tu = np.array([r.get("turn") if r.get("turn") is not None else np.nan for r in W], float)
            rec.append(dict(kind="back", k=k, t=a, dur=b - a, hz=B[-1][0], amp=B[-1][1], tilt_peak=float(tilt(gb).max()),
                            pitch_mean=float(p.mean()), pitch_sd=float(p.std()),
                            yaw_drift=float((y[m][-1] - y[m][0]) / (t[m][-1] - t[m][0])),
                            clamp=float(np.nanmean(np.abs(tu) >= 0.999)) if np.isfinite(tu).any() else None))
    return T, S, B, rec


# ---------- 3. hip yaw (extract + readings + hipyaw_fixed, unchanged) ----------
def hipyaw():
    sys.path.insert(0, os.path.join(RL3, "s2-extra"))
    import extract, readings, hipyaw_fixed  # noqa: E401
    cache = os.path.join(WORK, "cache")
    os.makedirs(cache, exist_ok=True)
    extract.OUT = cache
    readings.CACHE = cache
    for g, p in (("s3", TODAY), ("b2", B2)):
        print("extract", extract.one((g, p)))
    hipyaw_fixed.GROUPS = ["s3", "b2"]
    D = hipyaw_fixed.collect()
    out = {}
    for g in ("s3", "b2"):
        W = D[g][0]
        for s, A in W.items():
            out[(g, s)] = dict(n=len(A), L=float(A[:, 9].mean()), R=float(A[:, 4].mean()))
    # press counts behind it (readings.runs, walk, cmd (0.25,0,0), >1 s)
    cnt = {}
    for g in ("s3", "b2"):
        n = secs = 0
        for name, d in readings.load(g):
            t, cmd = d["t"], np.round(d["cmd"], 3)
            for a, b in readings.runs(d):
                if d["mode"][a] == "walk" and np.allclose(cmd[a], [0.25, 0, 0]) and t[b] - t[a] > 1.0:
                    n += 1; secs += t[b] - t[a] - 1.0
        cnt[g] = (n, secs)
    return out, cnt


# ---------- 4. asym.py turns (all lengths) ----------
def asym_turns(path):
    sys.path.insert(0, os.path.join(RL3, "s2-asym"))
    import asym
    rows, _ = asym.read(path)
    yaw, src = asym.yaw_series(rows)
    summ, pr = asym.turns(rows, yaw)
    return summ, pr, src


# ---------- 5. self stops, forward with turn ----------
def self_stops(path):
    rows = []
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if "t" in r and "mode" in r:
                rows.append(r)
    rows.sort(key=lambda r: r["t"])
    t0 = rows[0]["t"]
    ev = []
    for a, b in zip(rows[:-1], rows[1:]):
        if a.get("mode") == "walk" and b.get("mode") != "walk":
            cm = (b.get("cmd") or {}).get("mode")
            ev.append(dict(t=round(b["t"] - t0, 2), to=b.get("mode"), cmd_mode=cm, self=(cm == "walk")))
    return ev


def fwd_turn(path, presses):
    rows = ss.load(path)
    t = np.array([r["t"] for r in rows]); y = np.array(ss.robot_yaw(rows), float)
    out = []
    for a, b, k in presses(rows):
        vx, vy, vt = k
        if vx == 0.25 and abs(abs(vt) - 0.3) < 0.01:
            m = (t >= a) & (t <= b + 0.02)
            if m.sum() < 3: continue
            gb = [r["gb"] for r in rows if a <= r["t"] <= b + 0.02 and r.get("gb")]
            out.append(dict(k=k, dur=round(b - a + 0.02, 2), yaw_rate=round(float(np.sign(vt) * (y[m][-1] - y[m][0]) / max(t[m][-1] - t[m][0], 0.02)), 1),
                            tilt_peak=round(float(tilt(gb).max()), 1)))
    return out


def straight_tilt(path, res):
    rows = ss.load(path)
    out = []
    for p in res["straight_presses"]:
        gb = [r["gb"] for r in rows if p["t0"] <= r["t"] < p["t0"] + p["dur"] and r.get("gb")]
        out.append(round(float(tilt(gb).max()), 1))
    return out


def md(L):
    return round(float(np.median(L)), 3) if len(L) else None


def main():
    t0 = make_slice(TODAY_FULL, TODAY, 134.0)
    print("today t0", t0, "b2 t0", make_slice(B2_FULL, B2, 383.0))
    presses, steps = feel_funcs()
    R = {}
    for lab, path in LOGS.items():
        print(f"\n######## {lab}  {os.path.basename(path)}")
        res = run_analyse(lab, path)
        sp = res["straight_presses"]
        tl = straight_tilt(path, res)
        print(f"[e] straight vx0.25 presses >=1 s: n {len(sp)}, total {sum(p['dur'] for p in sp):.1f} s, "
              f"held>=5 s n {sum(p['dur'] >= 5 for p in sp)}")
        for p, tp in zip(sp, tl):
            print(f"    t {p['t0'] - t0 if lab.startswith('S3') else p['t0']:.1f} dur {p['dur']} j3 {p['j3']} slow_sd {p['slow_sd']} "
                  f"turn_sd {p.get('turn_sd')} clamp {p.get('frac_turn_ge1')} pitch_mean {p['pitch_mean']} step_hz {p.get('step_hz')} "
                  f"tilt_peak {tp} fell {p['fell']}")
        print("    medians all:", res["median_all_ge1s"], " held>=5s:", res["median_held_ge5s"],
              " peak tilt max", max(tl) if tl else None)
        print("    attempts:", [(a["kind"], a["outcome"], a["dur"], a.get("max_tilt"), a.get("fall_t")) for a in res["attempts"]])
        T, S, B, rec = feel(path, presses, steps)
        print(f"[feel.py] turns n={len(T)} mean|yaw rate| {md([x[0] for x in T])} pause share {md([x[1] for x in T])} rate cv {md([x[2] for x in T])}"
              f" | straight n={len(S)} Hz {md([x[0] for x in S])} amp {md([x[1] for x in S])} | back n={len(B)} Hz {md([x[0] for x in B])} amp {md([x[1] for x in B])}")
        for r in rec:
            r2 = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}
            r2["t"] = round(r["t"] - (t0 if lab.startswith("S3") else json.loads(open(path).readline())["t"]), 1)
            print("    ", r2)
        summ, pr, src = asym_turns(path)
        print(f"[asym.py] turns all lengths (yaw {src}):", summ)
        for side in ("left", "right"):
            print(f"    {side}:", [(p['t'], p['dur'], p['rate'], p['yaw3']) for p in pr[side]])
        ft = fwd_turn(path, presses)
        print("[new] forward with vtheta +-0.3:", ft, "total s", round(sum(x["dur"] for x in ft), 2))
        ev = self_stops(path)
        print("[new] walk-mode exits:", ev)
        R[lab] = dict(T=T, S=S, B=B, rec=rec, res=res, tl=tl, ft=ft, ev=ev, summ=summ)
    hy, cnt = hipyaw()
    print("\n[hipyaw_fixed.collect] straight vx0.25, first 1 s of each run dropped, deg (L - = toe out, R + = toe out):")
    for k, v in hy.items():
        print("   ", k, {a: round(b, 2) if isinstance(b, float) else b for a, b in v.items()}, "runs >1 s, secs used", cnt[k[0]])
    # backing.py unchanged: leg odometry (kinematics only, odo2.py) speed back vs forward, on the same caches
    sys.path.insert(0, os.path.join(RL3, "s2-extra"))
    import backing
    backing.CACHE = os.path.join(WORK, "cache")
    backing.WORK = os.path.join(WORK, "odo_work")
    backing.GROUPS = ["s3", "b2"]
    print("\n[backing.py] leg-odometry speed (no-slip; only the back/fwd ratio is comparable):")
    backing.main()


if __name__ == "__main__":
    main()
