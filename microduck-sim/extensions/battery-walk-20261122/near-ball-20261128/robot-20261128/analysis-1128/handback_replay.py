"""Open-loop replay of the S3 walking policy (walk61.onnx, sha256 fae3bfae017a852f, the file deployed on the A7Z) on the
brain rows around each hand-back, to separate what in the walking policy's input makes its first actions large.

1. Fidelity: rebuild the 61 inputs from each logged walk-mode row (gyro_body, gb, q - default, dq, the previous row's
   action as the last action, zero command, the brain's head command, zero body slots; walk_brain.compensate with the
   logged ages) and compare the policy output with the logged action.
2. Counterfactuals on the first walk-mode tick after the hand-back: replace one input group at a time with its value in
   the same trial's quiet walk-mode standing before the pick (the first 0.5 s of the trial) and measure how far the leg
   action lands from that standing action (max |a - a_stand| over the 10 leg joints, rad):
     logged       as logged
     gravity      gb (and gyro) from the quiet stand         -> H1 (trunk pitched forward at the hand-back)
     last_action  the quiet stand's action                     -> H2 (pick's last action carried into the walk policy)
     head_obs     head command = the head joints' present offsets (the command agrees with where the head is) -> H3
     joints       leg joint positions and velocities from the quiet stand -> pose mismatch (pick's final stance)
     all_but_X    everything from the quiet stand except group X (which group alone reproduces the kick)
Output: handback_replay.json. Run: <venv python> handback_replay.py (after handback.py, which it reuses).
"""
import json
import os
import sys

import numpy as np
import onnxruntime as ort

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import handback as hb  # noqa: E402

wb = hb.walk_brain
OBS, NAMES = hb.OBS, hb.NAMES
LEG_K = [k for k, n in enumerate(OBS) if n in hb.LEGS]
HEAD_J = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]


def parts(row, prev_action, default, head_override=None):
    q = dict(zip(NAMES, row["q"]))
    dq = dict(zip(NAMES, row["dq"]))
    head = np.zeros(4) if row.get("head_cmd") is None else np.array(row["head_cmd"], float)
    if head_override is not None:
        head = head_override
    return dict(gyro=np.array(row["gyro_body"], float), grav=np.array(row["gb"], float),
                qpos=np.array([q[n] - default[n] for n in OBS]), qvel=np.array([dq[n] for n in OBS]),
                last=np.array(prev_action, float), head=head, quat=row["quat"], ages=row.get("age_used") or (0.02, 0.02))


def obs_of(p):
    state = np.concatenate([p["gyro"], p["grav"], p["qpos"], p["qvel"]])
    yaw = wb.yaw_of(wb.body_quat(p["quat"]))
    cfg = {"delay_compensation": "constant_velocity", "prediction_fraction": 1.0, "predict_heading": True}
    js, yaw2 = wb.compensate(state, yaw, p["ages"][0], cfg)
    ims, _ = wb.compensate(state, yaw2, p["ages"][1], cfg)
    state = np.concatenate([ims[:6], js[6:]])
    return np.concatenate([state, p["last"], np.zeros(3), p["head"], np.zeros(6)]).astype(np.float32)


def main():
    sess = ort.InferenceSession(hb.WALK_ONNX)
    default = hb.walk_default()
    run = lambda o: sess.run(None, {sess.get_inputs()[0].name: o[None]})[0][0]  # noqa: E731
    tr = hb.load_rows(hb.trials())
    out, errs = [], []
    for x in tr:
        rows = x["rows"]
        k_hb = next((i for i in range(1, len(rows)) if rows[i - 1].get("mode") == "seepick"
                     and rows[i].get("mode") != "seepick"), None)
        if k_hb is None:
            continue
        # quiet stand reference: walk-mode rows with an action in the first 0.5 s of the trial window
        ref = [r for r in rows[:k_hb] if r.get("mode") == "walk" and r.get("action") and r["t"] - rows[0]["t"] < 1.5][:25]
        if not ref:
            continue
        a_stand = np.mean([r["action"] for r in ref], axis=0)
        p_stand = parts(ref[-1], ref[-2]["action"] if len(ref) > 1 else ref[-1]["action"], default)
        p_stand["last"] = a_stand
        # fidelity on walk rows around the hand-back (previous row's action as the last action)
        for i in range(max(1, k_hb - 300), min(len(rows), k_hb + 50)):
            r, pr = rows[i], rows[i - 1]
            if r.get("mode") == "walk" and r.get("action") and pr.get("action") and r.get("policy") in ("walk", "stand") \
                    and r.get("hold_s", 1.0) == 1.0:
                a = run(obs_of(parts(r, pr["action"], default)))
                errs.append(float(np.max(np.abs(a - np.array(r["action"])))))
        # the first walk tick with a policy action after the hand-back
        k1 = next(i for i in range(k_hb, len(rows)) if rows[i].get("action") is not None)
        r1 = rows[k1]
        last = next((rows[i]["action"] for i in range(k1 - 1, -1, -1) if rows[i].get("action") is not None), None)
        p = parts(r1, last, default)
        q1 = dict(zip(NAMES, r1["q"]))
        head_now = np.array([q1[n] - default[n] for n in HEAD_J])
        dev = lambda a: round(float(np.max(np.abs((a - a_stand)[LEG_K]))), 3)  # noqa: E731

        def variant(**sub):
            pp = dict(p)
            pp.update(sub)
            return dev(run(obs_of(pp)))

        res = dict(stamp=x["stamp"], result=x["result"], tick_after_hb=k1 - k_hb,
                   logged_dev=dev(np.array(r1["action"])),
                   replay_err=round(float(np.max(np.abs(run(obs_of(p)) - np.array(r1["action"])))), 3),
                   logged=variant(),
                   gravity=variant(grav=p_stand["grav"], gyro=p_stand["gyro"]),
                   last_action=variant(last=a_stand),
                   head_obs=variant(head=head_now),
                   joints=variant(qpos=np.where(np.isin(np.arange(14), LEG_K), p_stand["qpos"], p["qpos"]),
                                  qvel=np.where(np.isin(np.arange(14), LEG_K), p_stand["qvel"], p["qvel"])),
                   head_joints=variant(qpos=np.where(np.isin(np.arange(14), LEG_K), p["qpos"], p_stand["qpos"]),
                                       head=np.zeros(4)),
                   )
        groups = dict(gravity=("grav", "gyro"), last_action=("last",), head_obs=("head",), joints=("qpos", "qvel"))
        for g, keys in groups.items():  # everything from the quiet stand except this group
            pp = dict(p_stand)
            for kk in keys:
                pp[kk] = p[kk]
            if g == "head_obs":
                pp["head"] = p["head"]
            res["only_" + g] = dev(run(obs_of(pp)))
        res["stand_self"] = dev(run(obs_of(p_stand)))
        res["head_obs_logged"] = [round(float(v), 3) for v in p["head"]]
        res["head_joint_offsets"] = [round(float(v), 3) for v in head_now]
        res["pitch_deg"] = round(float(np.degrees(np.arcsin(np.clip(p["grav"][0], -1, 1)))), 1)
        res["stand_pitch_deg"] = round(float(np.degrees(np.arcsin(np.clip(p_stand["grav"][0], -1, 1)))), 1)
        out.append(res)
    summary = dict(fidelity_rows=len(errs), fidelity_median=round(float(np.median(errs)), 4) if errs else None,
                   fidelity_p95=round(float(np.percentile(errs, 95)), 4) if errs else None)
    with open(os.path.join(HERE, "handback_replay.json"), "w") as f:
        json.dump(dict(summary=summary, trials=out), f, indent=1)
    print(summary)
    for r in out:
        print({k: v for k, v in r.items()})


if __name__ == "__main__":
    main()
