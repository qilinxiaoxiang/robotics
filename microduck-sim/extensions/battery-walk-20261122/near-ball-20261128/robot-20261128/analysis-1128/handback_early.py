"""Early hand-back on measured state, robot 2026-11-28: is there a rule that ends the seeing pick (seepick61) and hands
the body to the walking policy (S3 walk61 at zero command) once the rise is over and the trunk is quiet, before the
pick policy bows a second time?

Source: every seepick episode in the full brain log (handback.FULL_LOG, 19 picks), 50 Hz brain rows. Posture only
through duck_posture.classify (pitch_deg, + nose down); pitch rate = gyro_body[1] in deg/s (+ nose down; it tracks
d(pitch)/dt, correlation 0.8-0.95 on the quiet trials, handback.json pitch_rate_axis_corr); beak height = DuckKin
mouth_tip z (lower sole on z = 0); foot lift = |left - right lowest sole| (handback.foot_heights).

Per episode:
  rise_end   first row after the bow (tilt > 30 deg) with the tilt under handback.RISE_TILT (20 deg)
  rebow      the second bow: the first row after rise_end with pitch > REBOW_CROSS_DEG pitching nose down faster than
             REBOW_RATE deg/s, dated back to the last row before it whose pitch rate was <= REBOW_START_RATE (where that
             nose-down motion began). None when the trunk never crosses it (the four holds never pass 13 deg)
  hold       the jaw reads a hold (jaw_holding) on most of the last 0.2 s of the pick
Rule family: after the bow was seen (pitch > BOW_SEEN_DEG) and sp_phase >= P0: pitch <= A, |pitch rate| <= B deg/s and both
feet down (lift < LIFT_MM) on N consecutive rows. The switch lands LAT_S after the firing row (log tail poll, command
file, next brain tick).
First action: handback_replay's method (walk61.onnx on the rebuilt 61 inputs: gyro, gravity, joints minus the walk
default, velocities, the pick's last action, zero twist, zero head command, logged ages) on the row where the switch
lands, as max |a - a_stand| over the 10 leg joints (rad); a_stand as in handback_replay (walk rows with an action in the
first 1.5 s of the trial window; untracked picks: zero-command walk rows with a zero head command before the pick).
Limits: the clock hand-back's value on tonight's no-stagger holds (handback_replay.json logged_dev, r04 0.615 the
largest) and on every no-stagger trial (192059 0.968).

Run: <venv python> handback_early.py [--cache eps.pkl]. Output: handback_early.json beside this file.
"""
import argparse
import itertools
import json
import math
import os
import pickle
import sys

import numpy as np
import onnxruntime as ort

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import handback as hb  # noqa: E402
import handback_replay as hr  # noqa: E402

PRE_S = 15.0            # rows kept before the first seepick row (the trial windows start up to 11.9 s before it)
REBOW_CROSS_DEG = 18.0  # a second bow passes this pitch nose down (holds stay under 13 deg after the rise) ...
REBOW_RATE = 20.0       # ... pitching nose down faster than this (deg/s)
REBOW_START_RATE = 5.0  # its start: the last row before the crossing with a pitch rate at or under this
BOW_SEEN_DEG = 30.0     # the pick's bow must have been seen before any early hand-back
LIFT_MM = 6.0           # handback.STEP_LIFT_M: a foot this far above the other is a step
LAT_S = 0.10            # firing row -> first walk-mode tick
JAW_HOLD_DEG = 4.0      # jaw reading above this = a readable hold (holds read 9.6-11.0 deg, misses -1.3)

GRID = dict(P0=[0.44, 0.46, 0.48, 0.50, 0.52, 0.55, 0.60], A=[10.0, 11.0, 12.0, 13.0, 14.0, 15.0, 16.0, 18.0],
            B=[5.0, 10.0, 20.0, 30.0, 45.0, 60.0, 90.0], N=[1, 2, 3, 5, 8, 12, 20])


def load_episodes(cache):
    if cache and os.path.exists(cache):
        with open(cache, "rb") as f:
            return pickle.load(f)
    eps, buf, cur = [], [], None
    with open(hb.FULL_LOG) as f:
        for ln in f:
            try:
                r = json.loads(ln)
            except ValueError:
                continue
            if not isinstance(r.get("t"), (int, float)) or "q" not in r:
                continue
            if cur is None:
                buf.append(r)
                if r["t"] - buf[0]["t"] > PRE_S + 1.0:
                    buf = [b for b in buf if r["t"] - b["t"] <= PRE_S]
                if r.get("mode") == "seepick":
                    cur = dict(t0=r["t"], rows=list(buf))
            else:
                cur["rows"].append(r)
                if r["t"] - cur["t0"] > 16.0:
                    eps.append(cur)
                    cur, buf = None, []
    if cur is not None:
        eps.append(cur)
    if cache:
        with open(cache, "wb") as f:
            pickle.dump(eps, f)
    return eps


def series(e, kin):
    rows = e["rows"]
    k0 = next(i for i, r in enumerate(rows) if r.get("mode") == "seepick")
    khb = next(i for i in range(k0 + 1, len(rows)) if rows[i].get("mode") != "seepick")
    t0 = rows[k0]["t"]
    s = []
    for i in range(k0, khb + 1):
        r = rows[i]
        _, n = hb.duck_posture.classify(r["gb"], r["q"])
        q = dict(zip(hb.NAMES, r["q"]))
        z, _ = hb.foot_heights(kin, q, r["gb"])
        g = r.get("gyro_body") or [0.0, 0.0, 0.0]
        s.append(dict(i=i, dt=r["t"] - t0, mode=r.get("mode"), ph=r.get("sp_phase"), pitch=n["pitch_deg"],
                      tilt=n["tilt_deg"], rate=math.degrees(g[1]), gn=math.sqrt(sum(v * v for v in g)),
                      mz=100 * float(kin.mouth_tip(q, r["gb"])[2]), jaw=r.get("jaw_deg"),
                      hold=bool(r.get("jaw_holding")), lift=1000 * abs(z["left"] - z["right"])))
    high, rise = False, None
    for k, x in enumerate(s):
        high = high or x["tilt"] > 30
        if high and x["tilt"] < hb.RISE_TILT:
            rise = k
            break
    rebow = cross = None
    if rise is not None:
        cross = next((k for k in range(rise, len(s) - 1)
                      if s[k]["pitch"] > REBOW_CROSS_DEG and s[k]["rate"] > REBOW_RATE), None)
        if cross is not None:
            rebow = next((k for k in range(cross, rise - 1, -1) if s[k]["rate"] <= REBOW_START_RATE), rise)
    return dict(t0=t0, k0=k0, khb=khb, s=s, rise=rise, rebow=rebow, cross=cross)


def fire(ser, P0, A, B, N):
    """Index into ser['s'] of the row the rule fires on, or None (the clock hands back)."""
    run, bow, ph = 0, False, 0.0
    for k, x in enumerate(ser["s"]):
        if x["mode"] != "seepick":
            return None
        bow = bow or x["pitch"] > BOW_SEEN_DEG
        ph = x["ph"] if x["ph"] is not None else ph   # a row without sp_phase keeps the last one seen
        ok = bow and ph >= P0 and x["pitch"] <= A and abs(x["rate"]) <= B and x["lift"] < LIFT_MM
        run = run + 1 if ok else 0
        if run >= N:
            return k
    return None


class Replay:
    def __init__(self):
        self.sess = ort.InferenceSession(hb.WALK_ONNX)
        self.default = hb.walk_default()

    def dev(self, rows, j, a_stand, head=None):
        """The walking policy's action if row j were the first walk tick (sensors of row j, the newest earlier action as
        the last action, zero twist; head command zero as at the switch, or the row's own), max leg |a - a_stand|."""
        last = next(rows[i]["action"] for i in range(j - 1, -1, -1) if rows[i].get("action") is not None)
        p = hr.parts(rows[j], last, self.default, head_override=np.zeros(4) if head is None else head)
        a = self.sess.run(None, {self.sess.get_inputs()[0].name: hr.obs_of(p)[None]})[0][0]
        return round(float(np.max(np.abs((a - a_stand)[hr.LEG_K]))), 3)


def stand_action(e, trial):
    rows = e["rows"]
    if trial is not None:   # handback_replay's reference
        ref = [r for r in rows if r["t"] < e["t0"] and r.get("mode") == "walk" and r.get("action")
               and r["t"] - max(trial["t0"], rows[0]["t"]) < 1.5][:25]
    else:
        ref = [r for r in rows if r["t"] < e["t0"] and r.get("mode") == "walk" and r.get("action")
               and (r.get("head_cmd") is None or max(abs(v) for v in r["head_cmd"]) < 0.02)][-25:]
    return (np.mean([r["action"] for r in ref], axis=0) if ref else None), len(ref)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache", default=None, help="pickle of the episodes (written on the first run)")
    a = ap.parse_args()
    kin = hb.DuckKin()
    eps = load_episodes(a.cache)
    trials = {x["stamp"]: x for x in hb.trials()}
    summ = {s["stamp"]: s for s in json.load(open(os.path.join(HERE, "handback.json")))["trials"]}
    rpj = {t["stamp"]: t for t in json.load(open(os.path.join(HERE, "handback_replay.json")))["trials"]}
    rp = Replay()
    E = []
    for e in eps:
        stamp = next((k for k, x in trials.items() if x["t0"] <= e["t0"] <= x["t1"]), None)
        ser = series(e, kin)
        s, rows = ser["s"], e["rows"]
        hold = sum(x["hold"] for x in s[-10:]) >= 5
        held_once = any(x["hold"] for x in s)
        a_stand, n_ref = stand_action(e, trials.get(stamp))
        k1 = next(i for i in range(ser["khb"] + 0, len(rows)) if rows[i].get("action") is not None
                  and rows[i].get("mode") != "seepick")
        h1 = np.zeros(4) if rows[k1].get("head_cmd") is None else np.array(rows[k1]["head_cmd"], float)
        clock_dev = rp.dev(rows, k1, a_stand, head=h1)   # check against handback_replay.json "logged"
        E.append(dict(e=e, ser=ser, stamp=stamp or f"untracked-{e['t0']:.1f}",
                      result=(trials[stamp]["result"] if stamp else None), hold=hold, held_once=held_once,
                      cls=summ.get(stamp, {}).get("cls"), a_stand=a_stand, n_ref=n_ref, clock_dev=clock_dev,
                      replay_logged=rpj.get(stamp, {}).get("logged"), logged_dev=rpj.get(stamp, {}).get("logged_dev")))
    lim_hold = max(x["logged_dev"] for x in E if x["cls"] == "no stagger" and x["hold"])
    lim_all = max(x["logged_dev"] for x in E if x["cls"] == "no stagger")

    # every row from the rise to the clock: the first action if the switch landed there
    for x in E:
        s, rows = x["ser"]["s"], x["e"]["rows"]
        k_from = x["ser"]["rise"] if x["ser"]["rise"] is not None else 0
        for k in range(k_from, len(s) - 1):
            s[k]["dev"] = rp.dev(rows, s[k]["i"], x["a_stand"])

    def at_switch(s, k):
        t_sw = s[k]["dt"] + LAT_S
        return next((m for m in range(k, len(s) - 1) if s[m]["dt"] >= t_sw), len(s) - 2)

    def evaluate(P0, A, B, N, lim):
        per = []
        for x in E:
            ser, s = x["ser"], x["ser"]["s"]
            k = fire(ser, P0, A, B, N)
            rb = ser["rebow"]
            r = dict(stamp=x["stamp"], hold=x["hold"], fire_s=None, rebow_s=round(s[rb]["dt"], 2) if rb is not None else None)
            if k is not None:
                j = at_switch(s, k)
                r.update(fire_s=round(s[k]["dt"], 2), switch_s=round(s[j]["dt"], 2), phase=s[k]["ph"], pitch=s[k]["pitch"],
                         rate=round(s[k]["rate"], 1), pitch_at_switch=s[j]["pitch"], rate_at_switch=round(s[j]["rate"], 1),
                         jaw=s[j]["jaw"], jaw_holding=s[j]["hold"], mz_cm=round(s[j]["mz"], 1), dev=s[j]["dev"])
                if rb is not None:
                    r["margin_s"] = round(s[rb]["dt"] - s[j]["dt"], 2)
            if x["hold"]:
                r["ok"] = k is not None and (r["jaw"] or 0) > JAW_HOLD_DEG and r["jaw_holding"] and r["dev"] <= lim
            elif rb is not None:
                r["ok"] = k is not None and r["switch_s"] < r["rebow_s"] and r["dev"] <= lim
            else:   # no second bow: the clock is fine, an early switch must still be gentle
                r["ok"] = k is None or r["dev"] <= lim
            per.append(r)
        return per

    search = {}
    for name, lim in (("limit_no_stagger_holds", lim_hold), ("limit_any_no_stagger", lim_all), ("criteria_a_b_only", 99.0)):
        cand = []
        for P0, A, B, N in itertools.product(GRID["P0"], GRID["A"], GRID["B"], GRID["N"]):
            per = evaluate(P0, A, B, N, lim)
            hold_ok = all(r["ok"] for r in per if r["hold"])
            cov = sum(r["ok"] for r in per)
            cov_miss = sum(r["ok"] for r in per if not r["hold"] and r["rebow_s"] is not None)
            hf = [r["fire_s"] for r in per if r["hold"] and r["fire_s"] is not None]
            cand.append(dict(P0=P0, A=A, B=B, N=N, covered=cov, holds_all=hold_ok, rebow_misses_covered=cov_miss,
                             mean_hold_fire=round(float(np.mean(hf)), 2) if hf else None, per=per))
        cand.sort(key=lambda c: (-c["holds_all"], -c["covered"], c["mean_hold_fire"] or 99))
        search[name] = dict(limit=lim, n_rules_all=sum(c["covered"] == len(E) for c in cand), top=cand[:6])

    # without a rule: for each re-bowing miss, the best row before its second bow (switch landing before rebow)
    best_rows = []
    for x in E:
        ser, s = x["ser"], x["ser"]["s"]
        if ser["rise"] is None:
            continue
        end = ser["rebow"] if ser["rebow"] is not None else len(s) - 1
        win = [y for y in s[ser["rise"]:end] if "dev" in y and y["dt"] + LAT_S < s[end]["dt"]]
        quiet = [y for y in win if abs(y["rate"]) <= 20.0]
        best_rows.append(dict(
            stamp=x["stamp"], hold=x["hold"], held_once=x["held_once"], rise_s=round(s[ser["rise"]]["dt"], 2),
            rebow_s=round(s[ser["rebow"]]["dt"], 2) if ser["rebow"] is not None else None,
            min_dev=min((y["dev"] for y in win), default=None),
            min_dev_at=next((round(y["dt"], 2) for y in win if y["dev"] == min(z["dev"] for z in win)), None) if win else None,
            min_pitch_quiet20=min((y["pitch"] for y in quiet), default=None),
            quiet20_rows=len(quiet), clock_dev=x["clock_dev"], logged_dev=x["logged_dev"]))

    out = dict(source=hb.FULL_LOG, n_episodes=len(E), lat_s=LAT_S, limits=dict(no_stagger_holds=lim_hold,
                                                                               any_no_stagger=lim_all),
               rebow_rule=f"pitch > {REBOW_CROSS_DEG} deg at > {REBOW_RATE} deg/s, dated back to the last row at <= "
                          f"{REBOW_START_RATE} deg/s",
               replay_check=[dict(stamp=x["stamp"], mine=x["clock_dev"], handback_replay_logged=x["replay_logged"])
                             for x in E],
               episodes=[dict(stamp=x["stamp"], result=x["result"], cls=x["cls"], hold=x["hold"], held_once=x["held_once"],
                              n_ref=x["n_ref"], logged_dev=x["logged_dev"],
                              rise_s=round(x["ser"]["s"][x["ser"]["rise"]]["dt"], 2) if x["ser"]["rise"] is not None else None,
                              rebow_s=(round(x["ser"]["s"][x["ser"]["rebow"]]["dt"], 2) if x["ser"]["rebow"] is not None else None),
                              cross_s=(round(x["ser"]["s"][x["ser"]["cross"]]["dt"], 2) if x["ser"]["cross"] is not None else None),
                              clock_s=round(x["ser"]["s"][-1]["dt"], 2),
                              window=[dict(dt=round(y["dt"], 2), ph=y["ph"], pitch=y["pitch"], rate=round(y["rate"], 1),
                                           gn=round(y["gn"], 2), mz_cm=round(y["mz"], 1), jaw=y["jaw"], hold=y["hold"],
                                           lift_mm=round(y["lift"], 1), dev=y.get("dev"))
                                      for y in x["ser"]["s"][x["ser"]["rise"] or 0:]])
                         for x in E],
               best_rows_before_rebow=best_rows, search=search)
    with open(os.path.join(HERE, "handback_early.json"), "w") as f:
        json.dump(out, f, indent=1, default=float)
    print("limits", out["limits"])
    print("replay check (mine vs handback_replay logged):", [(c["stamp"][-6:], c["mine"], c["handback_replay_logged"])
                                                              for c in out["replay_check"]])
    for x in out["episodes"]:
        print(f"{x['stamp']:22s} {str(x['result']):4s} {str(x['cls']):10s} hold={int(x['hold'])} held_once={int(x['held_once'])} "
              f"ref={x['n_ref']} rise={x['rise_s']} rebow={x['rebow_s']} cross={x['cross_s']} clock={x['clock_s']}")
    print("best rows before the second bow:")
    for b in best_rows:
        print("  ", b)
    for name, res in search.items():
        print("==", name, "limit", res["limit"], "rules covering all 19:", res["n_rules_all"])
        for c in res["top"][:3]:
            print(f"  P0 {c['P0']} A {c['A']} B {c['B']} N {c['N']} covered {c['covered']}/{len(E)} holds_all {c['holds_all']} "
                  f"rebow_misses {c['rebow_misses_covered']} hold_fire {c['mean_hold_fire']}")
            for r in c["per"]:
                print("    ", {k: r.get(k) for k in ("stamp", "hold", "ok", "fire_s", "switch_s", "rebow_s", "margin_s",
                                                      "pitch_at_switch", "rate_at_switch", "jaw", "dev")})


if __name__ == "__main__":
    main()
