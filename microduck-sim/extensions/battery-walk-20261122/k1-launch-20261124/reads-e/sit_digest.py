"""Digest of the bw-k1-reads-e per-tick sit reads (sit_s1/s2_ticks.npz + *_episodes.json, skill_reads.py at it 1250,
100 episodes, seed 7, robot conditions). numpy only, seconds on a laptop. Writes sit_digest.json beside this file.

Schedule (skill_reads.py defaults): flag 0 for 2 s (ticks 0-99), flag 1 for 4 s (100-299), flag 0 for 6 s (300-599);
dt 0.02 s. Pitch sign: skill_reads.py pitch = asin(projected_gravity_b[0]); with the trunk x axis forward, a nose-down
tilt puts gravity on +x of the body, so pitch > 0 = forward (nose down). That the trunk x axis points toward the toes
is checked on the model in ../retarget.py.
The ticks hold hip pitch, knee and ankle of both legs, pitch / roll / tilt and the command; trunk z and gyro are NOT in
the ticks. z comes from the episode rows (value at the end of each window, min z in the sit window). The hand-off's
|gyro y| is approximated by |d pitch / dt| (rad/s) from the ticks.
Joint values are also given as a mirror-averaged 'left equivalent' (L - R) / 2, and as the sagittal offsets of
target_poses.txt: ankle o = ((L - L_home) - (R - R_home)) / 2 (right_ankle -= o, left_ankle += o), hip h =
((R - R_home) - (L - L_home)) / 2 (right_hip_pitch += h, left_hip_pitch -= h).
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
HOME = {"left_hip_pitch": -0.4579, "left_knee": -0.0049, "left_ankle": 0.4530,
        "right_hip_pitch": 0.4579, "right_knee": 0.0049, "right_ankle": -0.4530}
SIT = {"left_hip_pitch": -0.4079, "left_knee": 1.35, "left_ankle": 0.0,
       "right_hip_pitch": 0.4079, "right_knee": -1.35, "right_ankle": 0.0}
DT = 0.02
S0, S1, END = 100, 300, 600
GIVE = S1 + 200  # 4 s after the stand flag
NEED = 15  # 0.3 s


def med(x):
    x = np.asarray(x, float)
    return round(float(np.median(x)), 4) if x.size else None


def rng(x):
    x = np.asarray(x, float)
    return [round(float(x.min()), 3), round(float(x.max()), 3)] if x.size else None


def joints(qrow, names):
    """qrow: (6,) or (n,6) joint angles -> dict of medians, left equivalents, o/h offsets."""
    q = np.atleast_2d(np.asarray(qrow, float))
    d = {n: q[:, i] for i, n in enumerate(names)}
    out = {n: med(d[n]) for n in names}
    for p in ("hip_pitch", "knee", "ankle"):
        out[f"Leq_{p}"] = med((d[f"left_{p}"] - d[f"right_{p}"]) / 2)
    dl = {n: d[n] - HOME[n] for n in names}
    out["o_ankle_vs_home"] = med((dl["left_ankle"] - dl["right_ankle"]) / 2)
    out["h_hip_vs_home"] = med((dl["right_hip_pitch"] - dl["left_hip_pitch"]) / 2)
    out["knee_flex_vs_home"] = med((dl["left_knee"] - dl["right_knee"]) / 2)
    ds = {n: d[n] - SIT[n] for n in names}
    out["o_ankle_vs_sit"] = med((ds["left_ankle"] - ds["right_ankle"]) / 2)
    out["h_hip_vs_sit"] = med((ds["right_hip_pitch"] - ds["left_hip_pitch"]) / 2)
    out["knee_flex_vs_sit"] = med((ds["left_knee"] - ds["right_knee"]) / 2)
    return out


def runs_ok(mask):
    """first index where mask has been true for NEED consecutive ticks, else None"""
    r = 0
    for i, m in enumerate(mask):
        r = r + 1 if m else 0
        if r >= NEED:
            return i
    return None


def digest(tag):
    z = np.load(HERE / f"{tag}_ticks.npz")
    rows = json.load(open(HERE / f"{tag}_episodes.json"))
    names = [str(n) for n in z["joint_names"]]
    pitch, tilt = z["pitch"].astype(float), z["tilt"].astype(float)
    q = z["q"].astype(float)
    kn = [names.index("left_knee"), names.index("right_knee")]
    kmax = np.abs(q[:, :, kn]).max(2)
    kmean = np.abs(q[:, :, kn]).mean(2)
    rate = np.zeros_like(pitch)
    rate[1:] = np.radians(np.diff(pitch, axis=0)) / DT
    out = {"counts": dict(episodes=len(rows), cycles=sum(r["cycle"] for r in rows),
                          cycles_handoff=sum(r["cycle_handoff"] for r in rows),
                          never_sat=sum((not r["seated"]) and not r["fell"] for r in rows),
                          falls=sum(r["fell"] for r in rows))}

    # 1. failed hand-offs
    bad = [r["env"] for r in rows if r["cycle"] and not r["cycle_handoff"]]
    crit = dict(tilt_never_held=0, knee_never_held=0, rate_never_held=0, all_three_ok_only_after_4s=0,
                never_all_three=0)
    per = []
    for e in bad:
        seg = slice(S1, GIVE)
        okk, okr, okt = kmax[seg, e] < 0.6, np.abs(rate[seg, e]) < 1.0, tilt[seg, e] < 12.0
        crit["tilt_never_held"] += runs_ok(okt) is None
        crit["knee_never_held"] += runs_ok(okk) is None
        crit["rate_never_held"] += runs_ok(okr) is None
        # binding criterion: the one that is false on most ticks where the other two hold (within the 4 s)
        miss = {"tilt": int((okk & okr & ~okt).sum()), "knee": int((okr & okt & ~okk).sum()),
                "rate": int((okk & okt & ~okr).sum())}
        b = max(miss, key=miss.get) if max(miss.values()) else "none"
        crit[f"binding_{b}"] = crit.get(f"binding_{b}", 0) + 1
        full = (kmax[S1:, e] < 0.6) & (np.abs(rate[S1:, e]) < 1.0) & (tilt[S1:, e] < 12.0)
        i = runs_ok(full)
        if i is None:
            crit["never_all_three"] += 1
        else:
            crit["all_three_ok_only_after_4s"] += 1
        p_end, p_4s = pitch[END - 1, e], pitch[GIVE - 1, e]
        per.append(dict(env=e, pitch_4s=round(p_4s, 1), pitch_end=round(p_end, 1),
                        pitch_std_last2s=round(float(pitch[END - 100:, e].std()), 2),
                        drift_4s_to_end=round(p_end - p_4s, 2), z_end=next(r["rise_end_z"] for r in rows if r["env"] == e),
                        q_end=q[END - 1, e].tolist()))
    if per:
        pe = np.array([p["pitch_end"] for p in per])
        out["failed_handoffs"] = dict(
            n=len(bad), criterion_counts=crit,
            pitch_end_deg=dict(median=med(pe), range=rng(pe), forward=int((pe > 0).sum()), backward=int((pe < 0).sum())),
            pitch_at_4s_deg=dict(median=med([p["pitch_4s"] for p in per]), range=rng([p["pitch_4s"] for p in per])),
            steady_std_lt_1deg=sum(p["pitch_std_last2s"] < 1.0 for p in per),
            drift_4s_to_end_deg=dict(median=med([p["drift_4s_to_end"] for p in per]),
                                     range=rng([p["drift_4s_to_end"] for p in per])),
            z_end_m=dict(median=med([p["z_end"] for p in per]), range=rng([p["z_end"] for p in per])),
            joints_end=joints([p["q_end"] for p in per], names),
            joints_end_steady_over20deg=joints([p["q_end"] for p in per if p["pitch_end"] > 20], names),
            n_over20deg=sum(p["pitch_end"] > 20 for p in per),
            episodes=per)
    good = [r["env"] for r in rows if r["cycle_handoff"]]
    if good:
        out["passed_handoffs"] = dict(n=len(good), pitch_end_deg=dict(median=med(pitch[END - 1, good]),
                                                                      range=rng(pitch[END - 1, good])),
                                      z_end_m=med([r["rise_end_z"] for r in rows if r["env"] in good]),
                                      joints_end=joints(q[END - 1, good], names))

    # 1b. firmware sit tilt guard (guide/firmware/mac/walk_wired.py MAX_TILT_SIT_DEG 30, 1603-1613): peak true tilt
    # from the sit flag (tick S0) through the hand-off's completing tick (episode handoff_t_s, counted from the stand
    # flag), else through the 4 s give-up; a hand-off survives guard G when that peak is <= G
    peak = {}
    for r in rows:
        e = r["env"]
        t = r["handoff_t_s"]
        endk = S1 + int(round(t / DT)) - 1 if t is not None else GIVE - 1
        peak[e] = float(tilt[S0:endk + 1, e].max())
    hc = [r["env"] for r in rows if r["cycle_handoff"]]
    cyc = [r["env"] for r in rows if r["cycle"]]
    pk = np.array(list(peak.values()))
    out["tilt_guard"] = dict(
        rule="peak tilt from the sit flag through the hand-off's completing tick (else the 4 s give-up)",
        **{f"handoff_guard{g}": sum(peak[e] <= g for e in hc) for g in (30, 40, 55)},
        peak_tilt_all=dict(median=round(float(np.median(pk)), 1), p90=round(float(np.percentile(pk, 90)), 1)),
        peak_tilt_handoff_cycles=dict(median=med([peak[e] for e in hc]),
                                      p90=round(float(np.percentile([peak[e] for e in hc], 90)), 1) if hc else None),
        peak_tilt_per_env={e: round(v, 1) for e, v in peak.items()})
    li, ri = names.index("left_knee"), names.index("right_knee")
    out["rise_end_knees_cycles"] = dict(n=len(cyc), left=med(q[END - 1, cyc, li]), right=med(q[END - 1, cyc, ri]),
                                        left_range=rng(q[END - 1, cyc, li]), right_range=rng(q[END - 1, cyc, ri]))

    # 2. never sat
    ns = [r["env"] for r in rows if not r["seated"] and not r["fell"]]
    kind = dict(no_move_knee_lt_0p3=0, partial_then_back=0, knee_ge_1_not_low=0, still_folding_at_end=0)
    nsd = []
    for e in ns:
        km = kmean[S0:S1, e]
        r = next(r for r in rows if r["env"] == e)
        mx, endk = km.max(), km[-1]
        if mx < 0.3:
            k = "no_move_knee_lt_0p3"
        elif mx >= 1.0:
            k = "knee_ge_1_not_low"
        elif endk < 0.6 * mx:
            k = "partial_then_back"
        else:
            k = "still_folding_at_end"
        kind[k] += 1
        nsd.append(dict(env=e, kind=k, knee_max=round(float(mx), 3), knee_end=round(float(endk), 3),
                        pitch_min=round(float(pitch[S0:S1, e].min()), 1), pitch_max=round(float(pitch[S0:S1, e].max()), 1),
                        pitch_med=round(float(np.median(pitch[S0:S1, e])), 1), z_min=r["sit_z_min"], z_end=r["sit_end_z"]))
    if nsd:
        out["never_sat"] = dict(n=len(ns), kinds=kind,
                                knee_max_rad=dict(median=med([d["knee_max"] for d in nsd]), range=rng([d["knee_max"] for d in nsd])),
                                pitch_median_deg=dict(median=med([d["pitch_med"] for d in nsd]),
                                                      range=rng([d["pitch_med"] for d in nsd])),
                                pitch_extremes_deg=[min(d["pitch_min"] for d in nsd), max(d["pitch_max"] for d in nsd)],
                                z_min_m=dict(median=med([d["z_min"] for d in nsd]), range=rng([d["z_min"] for d in nsd])),
                                joints_sit_window_median=joints(q[S0:S1, ns].reshape(-1, 6), names),
                                episodes=nsd)

    # 3. seated holds (last 1 s of the sit window, envs seated at its end and not fallen) and quiet standing
    st = [r["env"] for r in rows if r["seated"] and not r["fell"]]
    if st:
        seg = slice(S1 - 50, S1)
        out["seated_hold"] = dict(n=len(st), pitch_deg=med(pitch[seg, st]), pitch_range_env_median=rng(np.median(pitch[seg, st], 0)),
                                  tilt_deg=med(tilt[seg, st]),
                                  z_m=med([r["sit_end_z"] for r in rows if r["env"] in st]),
                                  z_range=rng([r["sit_end_z"] for r in rows if r["env"] in st]),
                                  joints=joints(q[seg, st].reshape(-1, 6), names))
    stand = [r["env"] for r in rows if not r["fell"]]
    seg = slice(50, 100)
    quiet = [e for e in stand if np.abs(rate[seg, e]).max() < 0.5]
    out["quiet_stand_initial"] = dict(n=len(quiet), window="ticks 50-99 (1-2 s after the standing spawn), |pitch rate| "
                                      "< 0.5 rad/s throughout", pitch_deg=med(pitch[seg, quiet]),
                                      tilt_deg=med(tilt[seg, quiet]),
                                      z_m=med([r["stand_end_z"] for r in rows if r["env"] in quiet]),
                                      joints=joints(q[seg, quiet].reshape(-1, 6), names))
    # never-sat envs stand through the whole 6 s before the rise flag; their last 1 s of standing is a long quiet stand
    if ns:
        seg = slice(S1 - 50, S1)
        out["quiet_stand_neversat_last1s"] = dict(n=len(ns), pitch_deg=med(pitch[seg, ns]), tilt_deg=med(tilt[seg, ns]),
                                                  z_m=med([r["sit_end_z"] for r in rows if r["env"] in ns]),
                                                  joints=joints(q[seg, ns].reshape(-1, 6), names))
    return out


def sign_check():
    out = {}
    for f in ("bend_1500_robot_ticks.npz", "bend_2000_robot_ticks.npz"):
        z = np.load(HERE / f)
        cmd, p = z["cmd"].astype(float), z["pitch"].astype(float)
        desc = (cmd > 0.1) & (cmd < 0.33)
        out[f] = dict(pitch_median_in_descent=round(float(np.median(p[desc])), 1))
    return out


def main():
    res = {"sign_check": "kinematic, in ../retarget.py (trunk x axis vs the heel-to-toe direction)"}
    for tag in ("sit_s1", "sit_s2"):
        res[tag] = digest(tag)
    conv = lambda o: o.item() if hasattr(o, "item") else str(o)  # noqa: E731
    res = json.loads(json.dumps(res, default=conv))
    (HERE / "sit_digest.json").write_text(json.dumps(res, indent=1))
    slim = json.loads(json.dumps(res))
    for t in ("sit_s1", "sit_s2"):
        for k in ("failed_handoffs", "never_sat"):
            if k in slim[t]:
                slim[t][k].pop("episodes", None)
    print(json.dumps(slim, indent=1))


if __name__ == "__main__":
    main()
