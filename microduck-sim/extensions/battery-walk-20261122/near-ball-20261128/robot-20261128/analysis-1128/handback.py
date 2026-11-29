"""Hand-back analysis, robot 2026-11-28: what happens when the brain returns from the seeing pick (seepick61) to walk
mode at zero command (S3 walking policy) and the head is raised home.

For every trial that bit (pickrun results with a "sent" pick, r01..r09 imported), the brain's 50 Hz rows are taken from
the full brain log (~/duck-logs/a7z-20261128/brain_app1128-184133.jsonl, streamed line by line), falling back to the
trial's brain_slice.jsonl. Everything is aligned at the hand-back tick: the first brain row in walk mode after a row in
seepick mode (or the first row in stand/monitor if a guard ended the pick).

Per tick: trunk pitch/roll/tilt from gb through duck_posture.classify (the only allowed conversion), gyro, neck command
(file), neck smoothed head command, neck reading, every joint's goal (goal_tick -> model rad via walk_brain.to_model),
the policy's action, and per-foot sole height from duck_kin.DuckKin (lowest sole vertex of each foot in the foot frame;
the lower foot is on z = 0), which gives the stepping indicator and a stance-foot odometry for forward travel.

Output: handback.json beside this file. Run: <venv python> handback.py
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT = os.path.dirname(HERE)  # robot-20261128
MAC = os.path.normpath(os.path.join(HERE, "..", "..", "..", "..", "..", "guide", "firmware", "mac"))
sys.path.insert(0, MAC)
import duck_posture  # noqa: E402
import walk_brain  # noqa: E402
from duck_kin import UPRIGHT, DuckKin  # noqa: E402

FULL_LOG = os.path.expanduser("~/duck-logs/a7z-20261128/brain_app1128-184133.jsonl")
WALK_ONNX = os.path.normpath(os.path.join(MAC, "..", "..", "..", "microduck_rl", "cmu", "deploy", "runs",
                                          "bw-s3-wh2-skills", "models", "walk61.onnx"))
NAMES = walk_brain.NAMES
OBS = walk_brain.OBSERVATION_DOF_ORDER
LEGS = [n for n in NAMES if "hip" in n or "knee" in n or "ankle" in n]
PRE_S, POST_S = 6.0, 6.0     # window around the hand-back
STEP_LIFT_M = 0.006          # a foot whose lowest sole vertex is this far above the other foot's: a step (lift)
RISE_END_PHASE = 0.66        # seepick TIMELINE return_end (walk_wired SP_DONE_PHASE note): the trained rise ends here
STAGGER_STEPS = 2            # class rule: >= this many lifts within CLASS_S after the hand-back = stagger
CLASS_S = 3.0
FALL_TILT_DEG = 45.0         # or the brain leaving walk mode within POST_S = fall


def walk_default():
    import onnxruntime as ort
    s = ort.InferenceSession(WALK_ONNX)
    vals = [float(v) for v in s.get_modelmeta().custom_metadata_map["default_joint_pos"].split(",")]
    return dict(zip(OBS, vals))


def trials():
    out = []
    with open(os.path.join(ROBOT, "pickrun", "results.jsonl")) as f:
        for ln in f:
            r = json.loads(ln)
            if "sent" not in r:
                continue
            st = r["stamp"]
            if st.startswith("1128-r"):
                pm = os.path.join(ROBOT, "pick-map", f"pick_map_1128_{st[5:]}.jsonl")
                sl = None
            else:
                pm = os.path.join(ROBOT, "pickrun", st, "pick_map.jsonl")
                sl = os.path.join(ROBOT, "pickrun", st, "brain_slice.jsonl")
            with open(pm) as g:
                pmrows = [json.loads(x) for x in g if x.strip()]
            ts = [p["t"] for p in pmrows if "t" in p]
            out.append(dict(stamp=st, result=r.get("result"), held=r.get("held"), sent=r["sent"], pm=pmrows,
                            t0=min(ts) - 1.0, t1=max(ts) + POST_S + 2.0, slice=sl))
    return out


def load_rows(tr):
    """One streaming pass over the full log; rows bucketed per trial window."""
    buckets = {t["stamp"]: [] for t in tr}
    if os.path.exists(FULL_LOG):
        with open(FULL_LOG) as f:
            for ln in f:
                try:
                    r = json.loads(ln)
                except ValueError:
                    continue
                t = r.get("t")
                if not isinstance(t, (int, float)) or "q" not in r:
                    continue
                for x in tr:
                    if x["t0"] <= t <= x["t1"]:
                        buckets[x["stamp"]].append(r)
    for x in tr:
        x["source"] = "full log"
        if not buckets[x["stamp"]] and x["slice"]:
            with open(x["slice"]) as f:
                buckets[x["stamp"]] = [json.loads(ln) for ln in f if ln.strip()]
            x["source"] = "brain_slice"
        x["rows"] = sorted(buckets[x["stamp"]], key=lambda r: r["t"])
    return tr


def goals(row):
    g = row.get("goal_tick")
    if not g:
        return None
    return {n: walk_brain.to_model(n, g[str(i)]) for i, n in zip(walk_brain.IDS, NAMES) if str(i) in g}


def foot_heights(kin, q, gb):
    Rs, ps = kin.place(q, gb)
    z, x = {}, {}
    for g in kin.feet:
        w = (g["v"] @ g["R"].T + g["p"]) @ Rs[g["body"]].T + ps[g["body"]]
        side = "right" if "right" in kin.body_names[g["body"]] else "left"
        z[side] = min(z.get(side, 9.0), float(w[:, 2].min()))
        x[side] = float(w[:, 0].mean())
    return z, x


def analyse(x, default, kin):
    rows = x["rows"]
    hb = None
    for i in range(1, len(rows)):
        if rows[i - 1].get("mode") == "seepick" and rows[i].get("mode") != "seepick":
            hb = i
            break
    if hb is None:
        return dict(stamp=x["stamp"], error="no seepick -> other mode transition in the rows", n_rows=len(rows))
    t_hb = rows[hb]["t"]
    hb_mode = rows[hb].get("mode")
    tl = []
    prev = None
    odo = 0.0
    for r in rows:
        dt = r["t"] - t_hb
        if dt < -PRE_S or dt > POST_S:
            continue
        gb = r.get("gb") or [0, 0, -1]
        label, nums = duck_posture.classify(gb, r.get("q"))
        q = dict(zip(NAMES, r["q"]))
        z, fx = foot_heights(kin, q, gb)
        lift = abs(z["left"] - z["right"])
        stance = "left" if z["left"] < z["right"] else "right"
        if prev is not None and prev["stance"] == stance and lift > 0.002:
            odo += -(fx[stance] - prev["fx"][stance])  # stance foot moving back in the trunk frame = trunk forward
        gl = goals(r)
        head = (r.get("cmd") or {}).get("head") or {}
        act = r.get("action")
        e = dict(dt=round(dt, 3), mode=r.get("mode"), policy=r.get("policy"), sp_phase=r.get("sp_phase"),
                 pitch=nums["pitch_deg"], roll=nums["roll_deg"], tilt=nums["tilt_deg"], posture=label,
                 gyro=[round(v, 3) for v in (r.get("gyro_body") or [0, 0, 0])],
                 neck_cmd_file=head.get("neck_pitch"), head_cmd_file=head.get("head_pitch"),
                 neck_cmd_brain=(None if r.get("head_cmd") is None else round(default["neck_pitch"] + r["head_cmd"][0], 3)),
                 neck_q=round(q["neck_pitch"], 3), head_q=round(q["head_pitch"], 3),
                 goal={n: round(v, 4) for n, v in gl.items()} if gl else None,
                 q={n: round(q[n], 4) for n in NAMES},
                 act_leg_max=(None if act is None else round(max(abs(act[OBS.index(n)]) for n in LEGS), 3)),
                 action=act,
                 lift_mm=round(1000 * lift, 1), stance=stance, odo_cm=round(100 * odo, 2), late=r.get("late"))
        tl.append(e)
        prev = dict(stance=stance, fx=fx)
    i0 = next(k for k, e in enumerate(tl) if e["dt"] >= 0)
    pre, post = tl[:i0], tl[i0:]
    # pitch-rate axis: which gyro_body component tracks d(pitch)/dt (signed, deg/s vs rad/s)
    dp = np.diff([e["pitch"] for e in tl]) / np.maximum(1e-3, np.diff([e["dt"] for e in tl]))
    G = np.array([e["gyro"] for e in tl[1:]])
    corr = [float(np.corrcoef(dp, G[:, k])[0, 1]) if np.std(G[:, k]) > 0 else 0.0 for k in range(3)]
    # events
    rise_end = next((e["dt"] for e in pre if (e["sp_phase"] or 0) >= RISE_END_PHASE), None)
    steps, lifted, first_step = [], False, None
    for e in post:
        if e["lift_mm"] >= 1000 * STEP_LIFT_M and not lifted and e["mode"] == "walk":
            steps.append(dict(dt=e["dt"], foot="left" if e["stance"] == "right" else "right"))
            lifted = True
        elif e["lift_mm"] < 1000 * STEP_LIFT_M * 0.5:
            lifted = False
    first_step = steps[0]["dt"] if steps else None
    left_walk = next((e["dt"] for e in post if e["mode"] not in ("walk",)), None)
    post6 = [e for e in post if e["dt"] <= POST_S]
    peak = max(post6, key=lambda e: e["tilt"])
    peak_pitch = max(post6, key=lambda e: e["pitch"])
    # head raise: first tick after the hand-back where the file carries a head command, and when the neck reads within
    # 0.1 rad of that command
    hr = [e for e in post if e["neck_cmd_file"] is not None]
    hr_start = hr[0]["dt"] if hr else None
    hr_target = hr[0]["neck_cmd_file"] if hr else None
    hr_end = next((e["dt"] for e in hr if abs(e["neck_q"] - e["neck_cmd_file"]) < 0.1), None) if hr else None
    neck_rate = None
    if hr:
        w = [e for e in post if hr_start <= e["dt"] <= (hr_end if hr_end is not None else hr_start + 1.0) + 0.04]
        if len(w) > 1:
            neck_rate = round(max(abs(b["neck_q"] - a["neck_q"]) / max(1e-3, b["dt"] - a["dt"])
                                  for a, b in zip(w, w[1:])), 2)
    # neck motion right after the switch, before any file head command (the brain's own head reset)
    last_sp = pre[-1] if pre else None
    first_w = post[0]
    # goal jump at the switch: the last seepick goal vs the first walk goals (first 1 and max over first 5 ticks)
    jump1, jump5 = {}, {}
    if last_sp and last_sp["goal"] and first_w["goal"]:
        for n in NAMES:
            jump1[n] = round(first_w["goal"][n] - last_sp["goal"][n], 3)
            jump5[n] = round(max((e["goal"][n] - last_sp["goal"][n] for e in post[:5] if e["goal"]), key=abs), 3)
    # pose against the walking policy's default at the hand-back (legs): what the walking policy will pull toward
    off_default = {n: round(first_w["q"][n] - default[n], 3) for n in NAMES if n in default}
    # action continuity: last pick action vs first walk action (OBS order)
    act_jump = None
    if last_sp and last_sp["action"] and first_w["action"]:
        act_jump = {n: round(first_w["action"][k] - last_sp["action"][k], 3) for k, n in enumerate(OBS)}

    def at(dt):
        return min(tl, key=lambda e: abs(e["dt"] - dt))

    gn = lambda e: round(math.sqrt(sum(v * v for v in e["gyro"])), 2)  # noqa: E731
    win = [e for e in post if e["dt"] <= CLASS_S]
    n_steps3 = sum(1 for s in steps if s["dt"] <= CLASS_S)
    fell = (left_walk is not None and left_walk <= POST_S) or peak["tilt"] >= FALL_TILT_DEG
    cls = "fall" if fell else ("stagger" if n_steps3 >= STAGGER_STEPS else "no stagger")
    summ = dict(
        stamp=x["stamp"], result=x["result"], held=x["held"], sent=x["sent"], source=x["source"],
        handback_mode=hb_mode, cls=cls, steps_3s=n_steps3, steps_6s=len(steps), steps=steps[:12],
        first_step_s=first_step, left_walk_s=left_walk, rise_end_s=rise_end,
        head_raise=dict(start_s=hr_start, target=hr_target, end_s=hr_end, neck_rate_max=neck_rate),
        at_handback=dict(pitch=first_w["pitch"], roll=first_w["roll"], tilt=first_w["tilt"],
                         pitch_rate=first_w["gyro"], gyro_norm=gn(first_w), neck_q=first_w["neck_q"],
                         head_q=first_w["head_q"], neck_cmd_brain=first_w["neck_cmd_brain"],
                         phase_before=last_sp["sp_phase"] if last_sp else None,
                         pitch_mean_last_0_5s=round(float(np.mean([e["pitch"] for e in pre if e["dt"] > -0.5])), 1),
                         pitch_std_last_0_5s=round(float(np.std([e["pitch"] for e in pre if e["dt"] > -0.5])), 2),
                         gyro_max_last_0_5s=max(gn(e) for e in pre if e["dt"] > -0.5)),
        peak_tilt=dict(dt=peak["dt"], tilt=peak["tilt"], pitch=peak["pitch"]),
        peak_pitch=dict(dt=peak_pitch["dt"], pitch=peak_pitch["pitch"]),
        gyro_norm_max_0_1s=max(gn(e) for e in post if e["dt"] <= 1.0),
        gyro_max_0_1s_axis=[round(max((e["gyro"][k] for e in post if e["dt"] <= 1.0), key=abs), 2) for k in range(3)],
        gyro_norm_max_1_3s=max([gn(e) for e in post if 1.0 < e["dt"] <= 3.0] or [0]),
        act_leg_max_0_1s=max([e["act_leg_max"] or 0 for e in post if e["dt"] <= 1.0]),
        act_leg_max_pre_0_5s=max([e["act_leg_max"] or 0 for e in pre if e["dt"] > -0.5]),
        odo_cm_3s=round(at(CLASS_S)["odo_cm"] - first_w["odo_cm"], 2),
        odo_cm_6s=round(post6[-1]["odo_cm"] - first_w["odo_cm"], 2),
        goal_jump_first_tick=jump1, goal_jump_max_5ticks=jump5, action_jump=act_jump, q_minus_walk_default=off_default,
        samples={str(d): dict(pitch=at(d)["pitch"], gyro=at(d)["gyro"], neck_q=at(d)["neck_q"],
                              neck_cmd_brain=at(d)["neck_cmd_brain"], neck_cmd_file=at(d)["neck_cmd_file"],
                              lift_mm=at(d)["lift_mm"], act_leg_max=at(d)["act_leg_max"], mode=at(d)["mode"])
                 for d in (-1.0, -0.5, 0.0, 0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0)},
        pitch_rate_axis_corr=[round(c, 2) for c in corr],
        n_rows=len(tl), post_s=post[-1]["dt"])
    return summ, tl


STRIKE_Z = 0.05     # m: beak tip (DuckKin mouth_tip) under this = head down at the floor. The chain reads the deliberate
#                     bite's low point at 0.8-1.3 cm, but the re-dips' impact ticks read 2.2-4.5 cm (the face, not the beak
#                     tip, lands when head_pitch is near 0; and the chain puts the lowest sole on z=0 while the toes pivot)
REARM_Z = 0.08      # m: the beak must rise above this before the next strike counts
IMPACT_ACC = 15.0   # m/s^2: accelerometer norm within 0.1 s of the low point at or over this = a strike (rest reads 9.8)
RISE_TILT = 20.0    # deg: the pick's rise is over once the tilt falls under this after the bow's peak
LEAN = 0.11         # rad, + right ankle / - left (residual_model.py lean_signs, bw-q-splean-20261128 README)


def strikes(x, kin):
    """Head/beak strikes after the pick's rise: every return of the beak tip to the floor (STRIKE_Z) after the tilt fell
    under RISE_TILT following the bow's peak, with who was in control (brain mode) and the state at the strike."""
    rows = x["rows"]
    k0 = next((i for i, r in enumerate(rows) if r.get("mode") == "seepick"), None)
    if k0 is None:
        return dict(error="no seepick rows")
    t0 = rows[k0]["t"]
    k_hb = next((i for i in range(k0 + 1, len(rows)) if rows[i - 1].get("mode") == "seepick"
                 and rows[i].get("mode") != "seepick"), None)
    t_hb = rows[k_hb]["t"] if k_hb is not None else None
    end_t = (t_hb if t_hb is not None else rows[-1]["t"]) + POST_S
    seq = []
    for r in rows[k0:]:
        if r["t"] > end_t:
            break
        gb = r.get("gb") or [0, 0, -1]
        _, n = duck_posture.classify(gb, r["q"])
        q = dict(zip(NAMES, r["q"]))
        acc = r.get("acc")
        seq.append(dict(r=r, dt=r["t"] - t0, mode=r.get("mode"), ph=r.get("sp_phase"), pitch=n["pitch_deg"],
                        tilt=n["tilt_deg"], q=q, g=goals(r), mz=float(kin.mouth_tip(q, gb)[2]),
                        acc=(math.sqrt(sum(a * a for a in acc)) if acc else None),
                        gy=math.sqrt(sum(v * v for v in (r.get("gyro_body") or [0, 0, 0])))))
    # the bow's peak: the largest tilt before the tilt first falls under RISE_TILT after exceeding 30 deg
    k_peak, rise_end, high = 0, None, False
    for k, e in enumerate(seq):
        if e["tilt"] > seq[k_peak]["tilt"]:
            k_peak = k
        high = high or e["tilt"] > 30
        if high and e["tilt"] < RISE_TILT:
            rise_end = k
            break
    ev, armed, cur = [], False, None
    if rise_end is not None:
        for k in range(rise_end, len(seq)):
            e = seq[k]
            if e["mz"] > REARM_Z:
                if cur is not None:
                    ev.append(cur)
                    cur = None
                armed = True
            elif (armed or cur is not None) and e["mz"] < STRIKE_Z and (cur is None or 100 * e["mz"] < cur["mz_cm"]):
                win = [s for s in seq if abs(s["dt"] - e["dt"]) <= 0.1]
                g, q = e["g"] or {}, e["q"]

                def cq(n):
                    return dict(cmd=round(g.get(n, float("nan")), 3), read=round(q[n], 3))
                cur = dict(dt=round(e["dt"], 2), mode=e["mode"], sp_phase=e["ph"],
                           after_handback=t_hb is not None and e["r"]["t"] >= t_hb,
                           s_after_handback=(round(e["r"]["t"] - t_hb, 2) if t_hb is not None else None),
                           pitch=e["pitch"], tilt=e["tilt"], mz_cm=round(100 * e["mz"], 2),
                           neck=cq("neck_pitch"), head_pitch=cq("head_pitch"),
                           neck_file_cmd=((e["r"].get("cmd") or {}).get("head") or {}).get("neck_pitch"),
                           l_hip_pitch=cq("left_hip_pitch"), r_hip_pitch=cq("right_hip_pitch"),
                           l_ankle=cq("left_ankle"), r_ankle=cq("right_ankle"),
                           acc_max=round(max(s["acc"] or 0 for s in win), 1), gyro_max=round(max(s["gy"] for s in win), 2),
                           holding_slot=(e["r"].get("sp_body") or [None] * 6)[4], jaw_holding=e["r"].get("jaw_holding"))
                cur["impact"] = cur["acc_max"] >= IMPACT_ACC
                armed = False  # one strike per descent (its lowest tick); re-armed above REARM_Z
        if cur is not None:
            ev.append(cur)
    lows = ev
    ev = [e for e in lows if e["impact"]]
    left = next((s for s in seq if t_hb is not None and s["r"]["t"] >= t_hb and s["mode"] not in ("walk",)), None)
    maxtilt = max([s["tilt"] for s in seq if t_hb is not None and s["r"]["t"] >= t_hb] or [0])
    outcome = "fall" if maxtilt >= 60 else ("brain guard (left walk mode)" if left is not None else "stood")
    # the bow and rise themselves, and the pick's phase when the rise ended
    return dict(handback_s=(round(t_hb - t0, 2) if t_hb is not None else None),
                bow_peak=dict(dt=round(seq[k_peak]["dt"], 2), tilt=seq[k_peak]["tilt"], mz_cm=round(100 * seq[k_peak]["mz"], 2)),
                rise_end_s=(round(seq[rise_end]["dt"], 2) if rise_end is not None else None),
                rise_end_phase=(seq[rise_end]["ph"] if rise_end is not None else None),
                n_strikes=len(ev), strikes=ev, n_low_no_impact=len(lows) - len(ev),
                low_no_impact=[e for e in lows if not e["impact"]], outcome=outcome,
                left_walk_s=(round(left["r"]["t"] - t0, 2) if left is not None else None), max_tilt_after_hb=maxtilt)


def lean_account(x, kin, default):
    """Ankle goals and trunk pitch in the last 0.5 s before the hand-back against the walking policy's quiet stand before
    the pick (first 0.5 s of walk rows with an action), and the trunk pitch the ankle difference alone makes with flat
    feet (DuckKin sole pitch, the other joints held)."""
    rows = x["rows"]
    k_hb = next((i for i in range(1, len(rows)) if rows[i - 1].get("mode") == "seepick"
                 and rows[i].get("mode") != "seepick"), None)
    if k_hb is None:
        return None
    t_hb = rows[k_hb]["t"]
    pre = [r for r in rows[:k_hb] if t_hb - r["t"] <= 0.5 and r.get("mode") == "seepick"]
    ref = [r for r in rows[:k_hb] if r.get("mode") == "walk" and r.get("action")][:25]
    if not pre or not ref:
        return None

    def mean_goal(rs, n):
        v = [goals(r)[n] for r in rs if goals(r)]
        return float(np.mean(v)) if v else float("nan")

    def mean_q(rs, n):
        return float(np.mean([dict(zip(NAMES, r["q"]))[n] for r in rs]))

    def mean_pitch(rs):
        return float(np.mean([duck_posture.classify(r["gb"], r["q"])[1]["pitch_deg"] for r in rs]))

    def foot_rot(q):
        """Foot body rotations in the trunk frame (trunk upright), one per foot geom."""
        Rs, _ = kin.place(q, UPRIGHT)
        return [Rs[g["body"]] for g in kin.feet]

    def sole_pitch(q):
        """Flat-foot trunk pitch change (deg, + nose down) of pose q against the quiet stand's pose: the feet's rotation
        about the trunk's y axis relative to the stand, sign flipped (feet held flat, the trunk turns the other way);
        mean of the two feet. 0 for the stand itself."""
        out = []
        for Ra, Rb in zip(foot_rot(q), foot_rot(q_ref)):
            M = Ra @ Rb.T
            out.append(-math.degrees(math.atan2(M[0, 2], M[0, 0])))
        return float(np.mean(out))

    n_ank = ("left_ankle", "right_ankle")
    q_pre = {n: mean_q(pre, n) for n in NAMES}
    q_ref = {n: mean_q(ref, n) for n in NAMES}
    q_swap = dict(q_pre, **{n: q_ref[n] for n in n_ank})          # the hand-back pose with the stand's ankles
    q_lean_off = dict(q_pre, right_ankle=q_pre["right_ankle"] - LEAN, left_ankle=q_pre["left_ankle"] + LEAN)
    sp_pre, sp_swap, sp_off, sp_ref = sole_pitch(q_pre), sole_pitch(q_swap), sole_pitch(q_lean_off), sole_pitch(q_ref)
    return dict(
        pitch_pre_handback=round(mean_pitch(pre), 1), pitch_quiet_stand=round(mean_pitch(ref), 1),
        ankle_goal_pre=dict((n, round(mean_goal(pre, n), 3)) for n in n_ank),
        ankle_goal_stand=dict((n, round(mean_goal(ref, n), 3)) for n in n_ank),
        ankle_read_pre=dict((n, round(q_pre[n], 3)) for n in n_ank),
        ankle_read_stand=dict((n, round(q_ref[n], 3)) for n in n_ank),
        hip_pitch_read_pre=dict((n, round(q_pre[n], 3)) for n in ("left_hip_pitch", "right_hip_pitch")),
        hip_pitch_read_stand=dict((n, round(q_ref[n], 3)) for n in ("left_hip_pitch", "right_hip_pitch")),
        knee_read_pre=dict((n, round(q_pre[n], 3)) for n in ("left_knee", "right_knee")),
        knee_read_stand=dict((n, round(q_ref[n], 3)) for n in ("left_knee", "right_knee")),
        # flat-foot trunk pitch change: sole pitch in the trunk frame differs, so with soles flat the trunk turns by it
        measured_pitch_change_deg=round(mean_pitch(pre) - mean_pitch(ref), 1),   # the check for the line below
        flatfoot_pitch_total_deg=round(sp_pre - sp_ref, 1),
        flatfoot_pitch_from_ankles_deg=round(sp_pre - sp_swap, 1),
        flatfoot_pitch_from_lean_0p11_deg=round(sp_pre - sp_off, 1))


def all_picks(kin):
    """Every seepick episode in the full log (not only the listed trials): rows from 2 s before its first seepick row to
    POST_S + 6 s after it, run through strikes()."""
    if not os.path.exists(FULL_LOG):
        return []
    eps, buf, cur = [], [], None
    with open(FULL_LOG) as f:
        for ln in f:
            try:
                r = json.loads(ln)
            except ValueError:
                continue
            if not isinstance(r.get("t"), (int, float)) or "q" not in r:
                continue
            buf.append(r)
            buf = [b for b in buf if r["t"] - b["t"] <= 2.0] if cur is None else buf
            if cur is None and r.get("mode") == "seepick":
                cur = dict(t0=r["t"], rows=list(buf))
                buf = cur["rows"]
            elif cur is not None and r["t"] - cur["t0"] > 4.0 + POST_S + 6.0:
                eps.append(cur)
                cur, buf = None, []
    if cur is not None:
        eps.append(cur)
    out = []
    for e in eps:
        s = strikes(dict(rows=e["rows"]), kin)
        s["t0"] = e["t0"]
        out.append(s)
    return out


LEAN_ONNX = os.path.normpath(os.path.join(MAC, "..", "..", "..", "microduck_rl", "cmu", "deploy", "candidates",
                                          "seepick61-lean-imu-20261128", "seepick61.onnx"))
BASE_ONNX = os.path.join(os.path.dirname(WALK_ONNX), "seepick61.onnx")   # bw-s3-wh2-skills seepick61, sha 26a16fcf


def lean_graph_check(n=200, seed=0):
    """Deployed pick graph against the plain seepick61: lean(o) - base(o') on every output, o' = o with gyro/gravity
    rotated by 6.303 deg and the ankle positions / last actions shifted by the lean, over the whole phase circle (command
    slots 48:50 = cos, sin of 2 pi phase). Constant +0.11 / -0.11 on the ankles at every phase = no phase-dependent lean."""
    import onnxruntime as ort
    new, old = ort.InferenceSession(LEAN_ONNX), ort.InferenceSession(BASE_ONNX)
    ra, la = OBS.index("right_ankle"), OBS.index("left_ankle")
    c, s = math.cos(math.radians(round(math.degrees(LEAN), 3))), math.sin(math.radians(round(math.degrees(LEAN), 3)))
    rng = np.random.default_rng(seed)
    diffs, others = [], []
    for k in range(n):
        o = rng.normal(0, 0.3, 61).astype(np.float32)
        o[3:6] = [0.15, 0.0, -0.99]
        ph = k / n
        o[48], o[49], o[50] = math.cos(2 * math.pi * ph), math.sin(2 * math.pi * ph), 0.0
        p = o.copy()
        for i in (0, 3):
            x, z = float(o[i]), float(o[i + 2])
            p[i], p[i + 2] = c * x + s * z, -s * x + c * z
        for base in (6, 34):
            p[base + ra] -= LEAN
            p[base + la] += LEAN
        a_new = new.run(None, {new.get_inputs()[0].name: o[None]})[0][0]
        a_old = old.run(None, {old.get_inputs()[0].name: p[None]})[0][0]
        d = a_new - a_old
        diffs.append((float(d[ra]), float(d[la])))
        others.append(float(np.max(np.abs(np.delete(d, [ra, la])))))
    diffs = np.array(diffs)
    return dict(n=n, right_ankle_min_max=[round(float(diffs[:, 0].min()), 5), round(float(diffs[:, 0].max()), 5)],
                left_ankle_min_max=[round(float(diffs[:, 1].min()), 5), round(float(diffs[:, 1].max()), 5)],
                other_joints_max_abs=round(max(others), 6), lean_onnx=LEAN_ONNX, base_onnx=BASE_ONNX)


def main():
    default = walk_default()
    kin = DuckKin()
    tr = load_rows(trials())
    out, tls = [], {}
    for x in tr:
        if not x["rows"]:
            out.append(dict(stamp=x["stamp"], error="no brain rows"))
            continue
        res = analyse(x, default, kin)
        if isinstance(res, dict):
            out.append(res)
            continue
        s, tl = res
        s["strikes"] = strikes(x, kin)
        s["lean"] = lean_account(x, kin, default)
        out.append(s)
        tls[x["stamp"]] = [{k: v for k, v in e.items() if k not in ("q", "action", "goal")} for e in tl]
    picks = all_picks(kin)
    lgc = lean_graph_check()
    with open(os.path.join(HERE, "handback.json"), "w") as f:
        json.dump(dict(full_log=FULL_LOG, full_log_present=os.path.exists(FULL_LOG), walk_default=default,
                       rule=f"fall: brain leaves walk mode or tilt >= {FALL_TILT_DEG} deg within {POST_S} s after the "
                            f"hand-back; stagger: >= {STAGGER_STEPS} foot lifts (one sole >= {1000 * STEP_LIFT_M:.0f} mm "
                            f"above the other, DuckKin) within {CLASS_S} s; else no stagger",
                       strike_rule=f"beak tip (DuckKin mouth_tip, lower sole on z=0) under {100 * STRIKE_Z:.1f} cm after the "
                                   f"tilt fell under {RISE_TILT} deg following the bow peak; re-armed above "
                                   f"{100 * REARM_Z:.0f} cm; one strike per descent",
                       trials=out, all_picks_in_log=picks, lean_graph_check=lgc), f, indent=1)
    print("lean graph check", lgc)
    with open(os.path.join(HERE, "handback_timelines.json"), "w") as f:
        json.dump(tls, f)
    for s in out:
        if "error" in s:
            print(s["stamp"], s["error"])
            continue
        a = s["at_handback"]
        print(f"{s['stamp']:12s} {s['result']:4s} {s['cls']:10s} src={s['source'][:5]} hb_mode={s['handback_mode']} "
              f"steps3={s['steps_3s']} steps6={s['steps_6s']} first={s['first_step_s']} leftwalk={s['left_walk_s']} "
              f"pitch_hb={a['pitch']} rate={a['pitch_rate']} gyro_hb={a['gyro_norm']} neck_hb={a['neck_q']} "
              f"peak={s['peak_tilt']} g01={s['gyro_norm_max_0_1s']} {s['gyro_max_0_1s_axis']} g13={s['gyro_norm_max_1_3s']} "
              f"act01={s['act_leg_max_0_1s']} actpre={s['act_leg_max_pre_0_5s']} odo3={s['odo_cm_3s']} "
              f"hr={s['head_raise']} post={s['post_s']:.1f} corr={s['pitch_rate_axis_corr']}")
        k = s["strikes"]
        print(f"   strikes={k.get("n_strikes")} lows_no_impact={k.get("n_low_no_impact")} hb={k.get('handback_s')} rise_end={k.get('rise_end_s')} "
              f"ph={k.get('rise_end_phase')} peak={k.get('bow_peak')} outcome={k.get('outcome')} left={k.get('left_walk_s')}")
        for e in k.get("strikes", []):
            print("     ", json.dumps(e))
        print("   lean", json.dumps(s["lean"]))
    print("all seepick episodes in the full log:", len(picks))
    for p in picks:
        print("  ", round(p["t0"], 1), {k: p.get(k) for k in ("handback_s", "rise_end_s", "n_strikes", "outcome", "bow_peak")},
              [(e["dt"], e["mode"], e["s_after_handback"], e["pitch"], e["mz_cm"], e["neck"]["read"]) for e in p.get("strikes", [])])


if __name__ == "__main__":
    main()
