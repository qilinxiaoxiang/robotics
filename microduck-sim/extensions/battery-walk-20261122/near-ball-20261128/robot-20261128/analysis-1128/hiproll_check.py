"""Hip roll tracking (read vs goal) for left/right hip roll in MicroDuck brain logs, by mode, plus the bite windows.
Read-only. usage: python3.12 hiproll_check.py OUT.json LOG [LOG ...]
Joint order = duck_posture.NAMES / walk_brain.NAMES; servo ID = index + 1; pos_tick, cur_ma lists in that order,
goal_tick dict keyed by ID string. goal in model rad = q + sign * (goal_tick - pos_tick) * TICK (sign from a fit of q on
pos_tick), so goal and read share the same zero (any zero shift cancels)."""
import json
import math
import sys

import numpy as np

NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
J = {"right_hip_roll": 3, "left_hip_roll": 8}
TICK = 2 * math.pi / 4096
RANGE = 0.384
CLOSE = 0.34
WIN = 10  # rows = 0.2 s at 50 Hz


def load(fn):
    t, mode, cat_cmd, ph, q, pos, goal, cur, flt, leash, kp, sv = [], [], [], [], [], [], [], [], [], [], [], []
    with open(fn) as f:
        for line in f:
            if '"goal_tick": {' not in line:
                continue
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if not (r.get("q") and r.get("pos_tick") and r.get("goal_tick") and r.get("torque")):
                continue
            c = r.get("cmd") or {}
            mv = any(abs(float(c.get(k) or 0)) > 1e-3 for k in ("vx", "vy", "vtheta"))
            t.append(r["t"]); mode.append(r.get("mode")); cat_cmd.append(mv); ph.append(r.get("sp_phase"))
            q.append([r["q"][i] for i in J.values()]); pos.append([r["pos_tick"][i] for i in J.values()])
            goal.append([r["goal_tick"][str(i + 1)] for i in J.values()])
            cm = r.get("cur_ma") or [0] * 14
            cur.append([cm[i] for i in J.values()])
            hf = r.get("hw_faults") or []
            flt.append(json.dumps(hf) if hf else "")
            ls = r.get("leashed") or []
            leash.append([n in ls for n in J])
            kp.append(r.get("kp")); sv.append((r.get("servo_v") or [None, None])[-1])
    return dict(t=np.array(t), mode=mode, mv=np.array(cat_cmd), ph=ph, q=np.array(q, float), pos=np.array(pos, float),
                goal=np.array(goal, float), cur=np.array(cur, float), flt=flt, leash=np.array(leash), kp=kp, sv=sv)


def categorise(D):
    n = len(D["t"])
    cat = np.array(["other"] * n, dtype=object)
    for k in range(n):
        m = D["mode"][k]
        if m == "walk":
            cat[k] = "walk_moving" if D["mv"][k] else "walk_zero"
        elif m == "stand":
            cat[k] = "stand"
        elif m == "seepick":
            cat[k] = "seepick_other"
        elif m:
            cat[k] = str(m)
    # bites: first row with sp_phase >= CLOSE in each seepick run; window t_c - 0.5 .. t_c + 1.0
    tcs, k = [], 0
    while k < n:
        if D["mode"][k] != "seepick":
            k += 1
            continue
        j = k
        while j < n and D["mode"][j] == "seepick":
            j += 1
        ic = next((i for i in range(k, j) if (D["ph"][i] or 0) >= CLOSE), None)
        if ic is not None:
            tcs.append(D["t"][ic])
        k = j
    for tc in tcs:
        cat[(D["t"] >= tc - 0.5) & (D["t"] <= tc + 1.0)] = "bite"
    return cat, tcs


def stats(D, sel, sign):
    out = {}
    for c, (nm, i) in enumerate(J.items()):
        rd = D["q"][sel, c]
        g = rd + sign[c] * (D["goal"][sel, c] - D["pos"][sel, c]) * TICK
        err = D["goal"][sel, c] - D["pos"][sel, c]
        cur = D["cur"][sel, c]
        big = np.abs(err) > 20
        o = dict(n=int(sel.sum()),
                 corr_level=round(float(np.corrcoef(rd, g)[0, 1]), 3) if rd.std() > 1e-6 and g.std() > 1e-6 else None,
                 mae_rad=round(float(np.mean(np.abs(g - rd))), 4),
                 read_p1_p99=[round(float(np.percentile(rd, 1)), 4), round(float(np.percentile(rd, 99)), 4)],
                 read_sd=round(float(rd.std()), 4),
                 goal_p1_p99=[round(float(np.percentile(g, 1)), 4), round(float(np.percentile(g, 99)), 4)],
                 goal_sd=round(float(g.std()), 4),
                 goal_at_clamp_frac=round(float(np.mean(np.abs(np.abs(g) - RANGE) < 0.004)), 4),
                 err_ticks_mean_abs=round(float(np.mean(np.abs(err))), 1),
                 cur_ma_mean_abs=round(float(np.mean(np.abs(cur))), 1),
                 cur_ma_p99_abs=round(float(np.percentile(np.abs(cur), 99)), 1),
                 # servo effort: |current| per tick of error when error > 20 ticks; and sign agreement (current pushes
                 # toward the goal: sign(cur) == sign(err) in servo ticks)
                 ma_per_err_tick=round(float(np.median(np.abs(cur[big]) / np.abs(err[big]))), 3) if big.sum() > 20 else None,
                 cur_sign_matches_err=round(float(np.mean(np.sign(cur[big]) == np.sign(err[big]))), 3) if big.sum() > 20 else None,
                 n_err_over_20=int(big.sum()),
                 leashed_rows=int(D["leash"][sel, c].sum()))
        out[nm] = o
    return out


def window_gain(D, sel, sign, lag):
    """Regression slope of read change on goal change over 0.2 s windows of contiguous rows inside sel; read window
    shifted by lag rows."""
    idx = np.where(sel)[0]
    res = {}
    for c, nm in enumerate(J):
        g_all = D["q"][:, c] + sign[c] * (D["goal"][:, c] - D["pos"][:, c]) * TICK
        dg, dr = [], []
        for a in idx[::WIN // 2]:
            b = a + WIN
            if b + lag >= len(D["t"]) or not sel[a:b + lag + 1].all():
                continue
            if D["t"][b + lag] - D["t"][a] > (WIN + lag) * 0.02 * 1.5:
                continue
            dg.append(g_all[b] - g_all[a]); dr.append(D["q"][b + lag, c] - D["q"][a + lag, c])
        dg, dr = np.array(dg), np.array(dr)
        if len(dg) < 10 or dg.std() < 1e-6:
            res[nm] = None
            continue
        res[nm] = dict(n_win=len(dg), slope=round(float(np.polyfit(dg, dr, 1)[0]), 3),
                       r=round(float(np.corrcoef(dg, dr)[0, 1]), 3) if dr.std() > 1e-6 else 0.0,
                       dgoal_sd=round(float(dg.std()), 4), dread_sd=round(float(dr.std()), 4))
    return res


def big_step_gain(D, sel, sign, thr=0.05, lag=5):
    """Windows of 0.2 s inside sel where the goal moved more than thr rad: read change (lagged 0.1 s) over goal
    change, median and the share of windows where the read moved at least a third of the goal change in its direction."""
    idx = np.where(sel)[0]
    res = {}
    for c, nm in enumerate(J):
        g_all = D["q"][:, c] + sign[c] * (D["goal"][:, c] - D["pos"][:, c]) * TICK
        ratios = []
        for a in idx[::WIN // 2]:
            b = a + WIN
            if b + lag >= len(D["t"]) or not sel[a:b + lag + 1].all() or D["t"][b + lag] - D["t"][a] > 0.45:
                continue
            dg = g_all[b] - g_all[a]
            if abs(dg) < thr:
                continue
            ratios.append((D["q"][b + lag, c] - D["q"][a, c]) / dg)
        r = np.array(ratios)
        res[nm] = None if len(r) < 5 else dict(n_win=len(r), median_ratio=round(float(np.median(r)), 3),
                                                 frac_follow_third=round(float(np.mean(r > 0.33)), 3))
    return res


def per_bite(D, tcs, sign):
    out = []
    for tc in tcs:
        row = {"t_close": round(float(tc), 2)}
        for o in (-0.5, 0.0, 0.24, 0.5):
            k = int(np.argmin(np.abs(D["t"] - (tc + o))))
            d = {}
            for c, nm in enumerate(J):
                rd = D["q"][k, c]
                g = rd + sign[c] * (D["goal"][k, c] - D["pos"][k, c]) * TICK
                d[nm] = dict(read=round(float(rd), 4), goal=round(float(g), 4),
                             err_ticks=int(D["goal"][k, c] - D["pos"][k, c]), cur_ma=int(D["cur"][k, c]))
            d["servo_v"] = D["sv"][k]; d["kp"] = D["kp"][k]; d["hw_faults"] = D["flt"][k]
            row[str(o)] = d
        sel = (D["t"] >= tc - 0.5) & (D["t"] <= tc + 1.0)
        row["right_read_sd_in_window"] = round(float(D["q"][sel, 0].std()), 4)
        row["right_pos_tick_unique"] = int(len(np.unique(D["pos"][sel, 0])))
        out.append(row)
    return out


def main():
    outp, logs = sys.argv[1], sys.argv[2:]
    result = {}
    for fn in logs:
        D = load(fn)
        if not len(D["t"]):
            result[fn] = "no torque rows with goals"
            continue
        sign = []
        for c in range(2):
            sl = np.polyfit(D["pos"][:2000, c], D["q"][:2000, c], 1)[0]
            sign.append(1.0 if sl > 0 else -1.0)
        cat, tcs = categorise(D)
        R = dict(rows=int(len(D["t"])), sign_q_per_tick=dict(zip(J, sign)), n_bites=len(tcs),
                 hw_fault_rows=int(sum(1 for x in D["flt"] if x)), hw_fault_examples=sorted({x for x in D["flt"] if x})[:5],
                 by_mode={})
        for c in sorted(set(cat)):
            sel = cat == c
            if sel.sum() < 50:
                continue
            R["by_mode"][c] = dict(stats=stats(D, sel, sign), gain_lag0=window_gain(D, sel, sign, 0),
                                   gain_lag3=window_gain(D, sel, sign, 3), big_steps=big_step_gain(D, sel, sign))
        if tcs:
            R["bites"] = per_bite(D, tcs, sign)
        result[fn] = R
        print(fn, R["rows"], "bites", len(tcs), "faults", R["hw_fault_rows"], flush=True)
        for c, v in R["by_mode"].items():
            s = v["stats"]
            g0, g3 = v["gain_lag0"], v["gain_lag3"]
            print(f"  {c:14s} n={s['right_hip_roll']['n']:6d}", end="")
            for nm in J:
                a = s[nm]
                gg = g3[nm]
                print(f" | {nm[:1].upper()} r={a['corr_level']} mae={a['mae_rad']} rd={a['read_p1_p99']} gsd={a['goal_sd']} "
                      f"rsd={a['read_sd']} gain3={gg and gg['slope']} cur={a['cur_ma_mean_abs']} ma/tk={a['ma_per_err_tick']} "
                      f"sgn={a['cur_sign_matches_err']}", end="")
            print()
            print(f"  {'':14s} big goal steps: " + json.dumps(v["big_steps"]))
    with open(outp, "w") as f:
        json.dump(result, f, indent=1)


if __name__ == "__main__":
    main()
