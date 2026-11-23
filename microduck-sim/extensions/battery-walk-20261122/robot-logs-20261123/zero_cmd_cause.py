"""S1 zero-command action blow-up: robot-log checks 1-3 (2026-11-23). Read-only; runs on the Mac mini.

Usage: python zero_cmd_cause.py trace S1LOG ONNX OUTDIR     check 1 traces + check 3 replay for the S1 stops
       python zero_cmd_cause.py scan LABEL LOG [LABEL LOG...]  check 2: per-policy action maxima and every action STOP
Fields: log q/dq are in motor ID order (NAMES), action in observation order (ORDER). Observation rebuilt as
walk_brain.tick: [gyro_body, gb, q-default, dq] compensated with the logged age_used (constant velocity), last action =
previous logged action, command = clip(vx, vy, logged turn), head = logged head_cmd or 0, body 0.
"""
import json, math, os, sys
import numpy as np

ORDER = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
         "head_yaw", "head_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
M2ID = {"right_hip_yaw": 5, "right_hip_roll": 4, "right_hip_pitch": 3, "right_knee": 2, "right_ankle": 1,
        "left_hip_yaw": 10, "left_hip_roll": 9, "left_hip_pitch": 8, "left_knee": 7, "left_ankle": 6,
        "neck_pitch": 12, "head_pitch": 11, "head_yaw": 13, "head_roll": 14}
NAMES = [n for n, _ in sorted(M2ID.items(), key=lambda kv: kv[1])]
PERM = [NAMES.index(n) for n in ORDER]  # log index for each observation slot
KEEP = ("t", "mode", "action", "action_raw", "hold_s", "cmd", "q", "dq", "gb", "gyro_body", "imu_age", "age_used",
        "turn", "yaw_trim", "policy", "head_cmd", "imu_valid", "turn_sat", "spin_vx")


def rows(path):
    for line in open(path, "rb"):
        try:
            r = json.loads(line)
        except Exception:
            continue
        yield {k: r.get(k) for k in KEEP}


def nz(c):
    c = c or {}
    return abs(float(c.get("vx", 0) or 0)) + abs(float(c.get("vy", 0) or 0)) + abs(float(c.get("vtheta", 0) or 0)) > 1e-3


def compensate(state, age):
    s = state.copy()
    if age <= 0:
        return s
    w, g = s[:3].copy(), s[3:6].copy()
    a = np.linalg.norm(w) * age
    if a > 1e-12:
        ax = -w / np.linalg.norm(w)
        s[3:6] = g * math.cos(a) + np.cross(ax, g) * math.sin(a) + ax * np.dot(ax, g) * (1 - math.cos(a))
    s[6:20] += s[20:34] * age
    return s


def obs_of(r, last, default):
    q = np.array(r["q"])[PERM]; dq = np.array(r["dq"])[PERM]
    st = np.concatenate([r["gyro_body"], r["gb"], q - default, dq])
    ja, ia = r["age_used"]
    st = np.concatenate([compensate(st, ia)[:6], compensate(st, ja)[6:]])
    c = r["cmd"] or {}
    cmd = [float(np.clip(float(c.get("vx", 0) or 0) + float(r.get("spin_vx") or 0), -0.4, 0.4)),
           float(np.clip(float(c.get("vy", 0) or 0), -0.3, 0.3)), float(r.get("turn") or 0.0)]
    head = np.array(r.get("head_cmd") or [0, 0, 0, 0])
    return np.concatenate([st, last, cmd, head, np.zeros(6)]).astype(np.float32)


def hms(t):
    import time
    return time.strftime("%H:%M:%S", time.localtime(t)) + ".%02d" % int((t % 1) * 100)


def trace(log, onnx, out):
    import onnxruntime as ort
    sess = ort.InferenceSession(onnx)
    meta = sess.get_modelmeta().custom_metadata_map
    default = np.array([float(v) for v in meta["default_joint_pos"].split(",")])
    rec = len(sess.get_inputs()) > 1
    R = [r for r in rows(log)]
    lines, summ = [], []
    # stops: walk tick followed by stand, with >=3 of last 10 walk ticks over 3 rad
    for i in range(10, len(R) - 1):
        r, n = R[i], R[i + 1]
        if not (r["mode"] == "walk" and n["mode"] == "stand"):
            continue
        last10 = [x for x in R[i - 9:i + 1] if x.get("action")]
        if sum(max(abs(a) for a in x["action"]) > 3 for x in last10) < 3:
            continue
        tstop = r["t"]
        rel = max((x["t"] for x in R[max(0, i - 600):i + 1] if x["mode"] == "walk" and nz(x["cmd"])), default=None)
        W = [x for x in R[max(0, i - 400):i + 1] if x["t"] >= tstop - 3.0 and x["mode"] == "walk" and x.get("action")]
        first = next(x for x in W if max(abs(a) for a in x["action"]) > 3)
        j = int(np.argmax(np.abs(first["action"])))
        # replay from the start of this walk mode run (recurrent state) or 3 s before
        k = i
        while k > 0 and R[k - 1]["mode"] == "walk":
            k -= 1
        seq = [x for x in R[k:i + 1] if x.get("action")]
        if not rec:
            seq = [x for x in seq if x["t"] >= tstop - 3.0]
        state = None
        if rec:
            ins = sess.get_inputs(); state = np.zeros([d if isinstance(d, int) else 1 for d in ins[1].shape], np.float32)
        diffs, diffs3 = [], []
        prev = None
        for x in seq:
            last = np.array(prev["action"], np.float32) if prev is not None else np.zeros(14, np.float32)
            if x.get("age_used") is None or x.get("gyro_body") is None:
                prev = x; continue
            o = obs_of(x, last, default)
            feed = {sess.get_inputs()[0].name: o[None]}
            if rec:
                feed[sess.get_inputs()[1].name] = state
                res = sess.run(None, feed); state = res[1]; a = res[0][0]
            else:
                a = sess.run(None, feed)[0][0]
            ref = np.array(x.get("action_raw") or x["action"])
            d = float(np.max(np.abs(a - ref)))
            if x["t"] >= tstop - 3.0:
                diffs3.append(d)
            prev = x
        rt = (tstop - rel) if rel else None
        summ.append(dict(stop=hms(tstop), release=hms(rel) if rel else None, rel_to_stop=round(rt, 2) if rt else None,
                         first_gt3=hms(first["t"]), first_gt3_after_rel=round(first["t"] - rel, 2) if rel else None,
                         joint=ORDER[j], value=round(first["action"][j], 3),
                         joints_over3_last10=sorted({ORDER[int(np.argmax(np.abs(x['action'])))] for x in last10
                                                     if max(abs(a) for a in x['action']) > 3}),
                         replay_ticks=len(diffs3), replay_maxdiff=round(max(diffs3), 5) if diffs3 else None,
                         replay_median=round(float(np.median(diffs3)), 5) if diffs3 else None, recurrent=rec))
        lines.append(f"== stop {hms(tstop)} release {hms(rel) if rel else None} joint {ORDER[j]}")
        lines.append("t_rel  a[j]    max|a|(jnt)        vx vy turn  trim   gyro_body           gb                  dq[j]  q[j]-d  imu_age hold")
        for x in W:
            if x["t"] < tstop - 2.0:
                continue
            a = np.array(x["action"]); m = int(np.argmax(np.abs(a)))
            q = np.array(x["q"])[PERM] - default; dq = np.array(x["dq"])[PERM]
            c = x["cmd"] or {}
            lines.append(f"{x['t'] - (rel or tstop):+6.2f} {a[j]:+6.2f} {abs(a[m]):5.2f}({ORDER[m][:12]:12s}) "
                         f"{float(c.get('vx', 0) or 0):.2f} {float(c.get('vy', 0) or 0):.1f} {float(x.get('turn') or 0):+.2f} "
                         f"{float(x.get('yaw_trim') or 0):+.2f} {np.round(x['gyro_body'], 2).tolist()!s:20s} "
                         f"{np.round(x['gb'], 3).tolist()!s:20s} {dq[j]:+6.2f} {q[j]:+6.2f} {x['imu_age']:.3f} {x.get('hold_s')}")
    os.makedirs(out, exist_ok=True)
    open(os.path.join(out, "s1_stop_traces.txt"), "w").write("\n".join(lines) + "\n")
    json.dump(summ, open(os.path.join(out, "s1_stop_replay.json"), "w"), indent=1)
    for s in summ:
        print(json.dumps(s))


def scan(pairs):
    for label, log in pairs:
        walk_mx, zero_mx = np.zeros(14), np.zeros(14)
        stepped, prev_mode, last_nz = False, None, None
        stops, ticks = [], []  # ticks: (t, amax, cmd nz, policy)
        nw = nzr = 0
        recent = []
        for r in rows(log):
            if r["mode"] != "walk":
                if prev_mode == "walk" and r["mode"] == "stand" and recent:
                    over = sum(m > 3 for m, _, _, _ in recent[-10:])
                    if over >= 3:
                        t_, m_, w_, j_ = recent[-1]
                        stops.append(dict(t=hms(r["t"]), walking=w_, since_release=None if w_ or last_nz is None else
                                          round(r["t"] - last_nz, 2), joint=j_, last=round(m_, 2)))
                stepped = False; recent = []
                prev_mode = r["mode"]; continue
            prev_mode = "walk"
            a = r.get("action")
            if a is None:
                continue
            a = np.abs(np.array(r.get("action_raw") or a))
            w = nz(r["cmd"])
            if w:
                last_nz = r["t"]; stepped = True; walk_mx = np.maximum(walk_mx, a); nw += 1
            elif stepped:
                zero_mx = np.maximum(zero_mx, a); nzr += 1
            recent.append((float(a.max()), w, None, ORDER[int(a.argmax())]))
        top = lambda m: ", ".join(f"{ORDER[k]} {m[k]:.2f}" for k in np.argsort(-m)[:3])
        print(json.dumps(dict(label=label, log=os.path.basename(log), walk_ticks=nw, zero_after_step_ticks=nzr,
                              walk_max=top(walk_mx), zero_max=top(zero_mx), stops=stops)))


if __name__ == "__main__":
    if sys.argv[1] == "trace":
        trace(*sys.argv[2:5])
    else:
        a = sys.argv[2:]
        scan(list(zip(a[::2], a[1::2])))
