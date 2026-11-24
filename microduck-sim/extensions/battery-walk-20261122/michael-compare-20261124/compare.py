"""Michael Lin's rcn030_w918 robot log (2026-11-24 17:01) against walk61, b2 and S3 wh-2, same measures on every log.
Read-only on the logs. Runs on the Mac mini mirror (MacBook swap was 86 % used). Usage:
  ~/.venvs/microduck-dyn/bin/python compare.py OUT.json > compare_raw.txt

Why a new window rule: his policy was driven by steplook.py in timed bursts of 0.8 to 1.3 s (cmd vx 0.25 with a small
heading correction vtheta -0.13..+0.11, field for_s), separated by zero-command standing in walk mode. walk_measures.py
drops the first 1.0 s of a press and keeps presses of >= 2 s only, so it finds no press in his log. Every measure below is
therefore computed on the same burst window for all four policies.

Groups (same logs and cuts as walk-measures-20261124/load_logs.py):
- walk61: the 13 good logs 11-17..11-21 (~/duck-walks/raw on the Mac mini); 650 g / 865 g body, not today's 918 g body.
- b2: robot-logs-20261123/s2-b2/duck_wired_log_app1123-225839.jsonl cut at t0 + 383 s.
- s3: robot-logs-20261124/duck_wired_log_deploy1124-130450.jsonl cut at t0 + 110 s.
- rcn030: michael-compare-20261124/logs/duck_wired_log_steprcn030-1124-170111.jsonl.gz (model sha e77abb228c975be2 in
  the walk61 and stand61 slots).
Rows with imu_valid false are dropped (his first 5 s of monitor mode log gb (0, -1, 0), which reads as 90 deg tilt).

Windows
- burst: press with vx 0.25, vy 0, |vtheta| <= 0.15 that starts from rest (no nonzero command in the 0.5 s before);
  window = press start .. min(press end, start + 1.3 s); kept when >= 0.75 s. Cut 0.5 s before tilt > 30 deg.
- full straight (ours only; none of his presses qualifies): vx 0.25, vy 0, vtheta 0, press >= 2.5 s, window start + 0.5 s
  .. end (backing.py window), used to check the odometry against backing.py.
- settle: the 1.5 s after a burst ends, when all rows are walk mode at zero command.
- zero command: walk mode, cmd all zero, more than 1.5 s after the last nonzero command or entry into walk; runs >= 2 s.
- turn in place: vx 0, vy 0, vtheta != 0; first 2.0 s of the press (his only turn press lasted 2.0 s) and kept >= 1.0 s.
Measures
- action jumps per s: ticks where one joint's action changes by > 0.5 rad (fall_anatomy.jumps_per_s rule).
- peak tilt (deg from upright, gravity), pitch and roll sd (fall_anatomy.pr), tilt rate rms (|gyro_body x, y|, rad/s).
- slow yaw-rate sd: analyse.py slow() (0.6 s centred difference, needs > 0.3 s span) on the BNO quaternion yaw (deg/s).
- swings: walk_measures.py swing detector (FK of robot_groundcontact.xml, lift > 4 mm over the rolling 10th percentile,
  >= 60 ms), on a slice padded 0.5 s each side; a swing counts when its lift-off is inside the window. Swing time and
  step length (foot x at touchdown minus lift-off, trunk frame) for swings wholly inside the padded slice.
- leg odometry (new, simple): per tick the lower foot is the stance foot; trunk forward motion = minus that foot's change
  in x in the gravity-levelled trunk frame, summed over ticks where the stance foot did not change. No slip, no yaw:
  checked against backing.py (odo2.py) on the full straight presses below; read only as ratios between policies.
- hip yaw (toe-out): mean q[9] (left, - = toe out) and q[4] (right, + = toe out), deg.
- turn: yaw rate about world up (-gyro_body . gb unit), mean against the command; yaw-rate sd inside the press
  (gyro_body z, rad/s, turn_press.py); stalls = 0.2 s centred rate < a quarter of the command lasting >= 0.25 s;
  yaw-only score D of turn_press.py with the press's own command in place of 0.5.
- falls: episodes of tilt > 30 deg in walk mode; self stops: walk -> other mode while the command mode is still walk."""
import gzip
import json
import math
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
E = os.path.abspath(os.path.join(HERE, ".."))
SIM = os.path.abspath(os.path.join(E, "..", ".."))
XML = os.path.join(SIM, "microduck_rl", "src", "mjlab_microduck", "robot", "microduck", "robot_groundcontact.xml")
RAW = os.path.expanduser("~/duck-walks/raw")
NAMES = ["right_ankle", "right_knee", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "left_ankle", "left_knee",
         "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "head_pitch", "neck_pitch", "head_yaw", "head_roll"]
GROUPS = {
    "walk61": [(os.path.join(RAW, f"duck_wired_log_{s}.jsonl"), None) for s in (
        "app1117-163111", "app1117-192353", "app1117-204457", "app1117-nooffset", "app1119-174443", "walk61",
        "w61apptest", "w61apptest2", "w61appball", "w61appball2", "w61appball3", "w61appball4", "walk611121-193057")],
    "b2": [(os.path.join(E, "robot-logs-20261123", "s2-b2", "duck_wired_log_app1123-225839.jsonl"), 383.0)],
    "s3": [(next((p for p in (os.path.join(E, "robot-logs-20261124", "duck_wired_log_deploy1124-130450.jsonl"),
                              os.path.join(HERE, "remote-s3", "duck_wired_log_deploy1124-130450.jsonl"))
                  if os.path.exists(p)), "missing-s3"), 110.0)],
    "rcn030": [(os.path.join(HERE, "logs", "duck_wired_log_steprcn030-1124-170111.jsonl.gz"), None)],
}
H = 0.004
MINRUN = 0.06


# ---------------- loading ----------------
def qyaw(Q):
    out, acc, prev = np.zeros(len(Q)), 0.0, None
    for i, q in enumerate(Q):
        if prev is not None and np.all(np.isfinite(q)):
            w1, x1, y1, z1 = q
            w2, x2, y2, z2 = prev[0], -prev[1], -prev[2], -prev[3]
            dw = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
            dz = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
            if dw < 0:
                dw, dz = -dw, -dz
            acc += math.degrees(2 * math.atan2(dz, dw))
        if np.all(np.isfinite(q)):
            prev = q
        out[i] = acc
    return out


def load_one(path, cut):
    T, M, CM, C, GB, Q, GY, A, QU = [], [], [], [], [], [], [], [], []
    t0 = None
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rb") as f:
        for raw in f:
            if b'"q"' not in raw[:8]:
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            t = r.get("t")
            if t is None:
                continue
            if t0 is None:
                t0 = t
            if cut is not None and t >= t0 + cut:
                break
            q, gb = r.get("q"), r.get("gb")
            if not q or not gb or len(q) != 14 or any(v is None for v in q) or r.get("imu_valid") is False:
                continue
            c = r.get("cmd") or {}
            try:
                cv = [float(c.get("vx") or 0), float(c.get("vy") or 0), float(c.get("vtheta") or 0)]
            except (TypeError, ValueError):
                cv = [np.nan] * 3
            a = r.get("action")
            T.append(t); M.append(str(r.get("mode"))); CM.append(str(c.get("mode"))); C.append(cv); GB.append(gb); Q.append(q)
            GY.append(r.get("gyro_body") or [np.nan] * 3)
            A.append(a[:14] + [np.nan] * (14 - len(a[:14])) if a else [np.nan] * 14)
            QU.append(r.get("quat") or [np.nan] * 4)
    o = np.argsort(T)
    d = dict(t=np.array(T)[o], mode=np.array(M)[o], cmode=np.array(CM)[o], cmd=np.array(C, float)[o],
             gb=np.array(GB, float)[o], q=np.array(Q, float)[o], gyro=np.array(GY, float)[o],
             act=np.array(A, float)[o])
    d["yaw"] = qyaw(np.array(QU, float)[o])
    return d


# ---------------- helpers (walk_measures.py copies) ----------------
def tilt(gb):
    n = np.linalg.norm(gb, axis=1)
    return np.degrees(np.arccos(np.clip(-gb[:, 2] / n, -1, 1)))


def pr(gb):
    return np.degrees(np.arctan2(gb[:, 0], -gb[:, 2])), np.degrees(np.arctan2(gb[:, 1], -gb[:, 2]))


class FK:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(XML); self.d = mujoco.MjData(self.m)
        self.qa = np.array([self.m.jnt_qposadr[self.m.joint(n).id] for n in NAMES])
        self.tb = self.m.body("trunk_base").id
        self.fs = [self.m.site("left_foot").id, self.m.site("right_foot").id]

    def feet(self, Q, GB):
        m, d = self.m, self.d
        out = np.zeros((len(Q), 2, 3))
        for i, (q, gb) in enumerate(zip(Q, GB)):
            d.qpos[:] = 0; d.qpos[3] = 1.0; d.qpos[self.qa] = q
            mujoco.mj_kinematics(m, d)
            Rt = d.xmat[self.tb].reshape(3, 3)
            g = gb / np.linalg.norm(gb); tz = np.array([0, 0, -1.0])
            ax = np.cross(g, tz); s = np.linalg.norm(ax); c = g @ tz
            if s < 1e-9:
                Rg = np.eye(3)
            else:
                ax /= s; K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                Rg = np.eye(3) + s * K + (1 - c) * K @ K
            for j, sid in enumerate(self.fs):
                out[i, j] = Rg @ (Rt.T @ (d.site_xpos[sid] - d.xpos[self.tb]))
        return out


def roll_pct(t, z, half=0.5, p=10):
    lo = np.searchsorted(t, t - half); hi = np.searchsorted(t, t + half, side="right")
    return np.array([np.percentile(z[a:b], p) for a, b in zip(lo, hi)])


def runs(t, mask, minrun=MINRUN):
    idx = np.where(mask)[0]
    if not len(idx): return []
    seg, s, p = [], idx[0], idx[0]
    for i in idx[1:]:
        if i == p + 1 or (minrun > 0 and t[i] - t[p] < minrun):
            p = i; continue
        seg.append((s, p)); s = p = i
    seg.append((s, p))
    return [(a, b) for a, b in seg if t[b] - t[a] >= minrun]


def slow(t, x, half=0.3):
    lo = np.searchsorted(t, t - half)
    hi = np.clip(np.searchsorted(t, t + half, side="right") - 1, 0, len(t) - 1)
    dt = t[hi] - t[lo]
    return np.where(dt > 0.3, (x[hi] - x[lo]) / np.where(dt > 0, dt, 1), np.nan)


def centre(t, x, half):
    lo = np.searchsorted(t, t - half); hi = np.searchsorted(t, t + half, side="right")
    cs = np.concatenate([[0.0], np.cumsum(x)])
    return (cs[hi] - cs[lo]) / (hi - lo)


def trail(t, x, win):
    lo = np.searchsorted(t, t - win); hi = np.arange(len(t)) + 1
    cs = np.concatenate([[0.0], np.cumsum(x)])
    return (cs[hi] - cs[lo]) / (hi - lo)


def jumps(act, t):
    if len(t) < 2: return np.nan
    da = np.abs(np.diff(act, axis=0))
    ok = np.isfinite(da).all(axis=1)
    n = int(((da.max(axis=1) > 0.5) & ok).sum()) if ok.any() else 0
    return n / (t[-1] - t[0] + 0.02)


def presses(d):
    t, mode, cmd = d["t"], d["mode"], np.round(d["cmd"], 3)
    out, cur = [], None
    for i in range(len(t)):
        if mode[i] != "walk" or np.any(np.isnan(cmd[i])) or not np.any(cmd[i] != 0):
            if cur: out.append(cur); cur = None
            continue
        if cur and t[i] - t[cur[1]] <= 0.1 and np.array_equal(cmd[i], cmd[cur[0]]):
            cur[1] = i
        else:
            if cur: out.append(cur)
            cur = [i, i]
    if cur: out.append(cur)
    return [(tuple(cmd[a]), a, b) for a, b in out]


def wz_world(d, k):
    g = d["gb"][k] / np.linalg.norm(d["gb"][k], axis=1)[:, None]
    return -np.sum(d["gyro"][k] * g, axis=1)


# ---------------- window measures ----------------
def gait(d, fk, t_a, t_b):
    """Swings, swing time, step length, odometry, hip yaw over [t_a, t_b]; FK on a slice padded 0.5 s."""
    t = d["t"]
    s = np.where((t >= t_a - 0.5) & (t <= t_b + 0.5))[0]
    w = (t[s] >= t_a) & (t[s] <= t_b)
    P = fk.feet(d["q"][s], d["gb"][s]); ts = t[s]
    n, dur, L = 0, [], []
    for j in (0, 1):
        z = P[:, j, 2]; lift = z - roll_pct(ts, z)
        for a, b in runs(ts, lift > H):
            if t_a <= ts[a] <= t_b:
                n += 1
                if a > 0 and b < len(ts) - 1:
                    dur.append(ts[b] - ts[a]); L.append((P[b, j, 0] - P[a, j, 0]) * 1000)
    st = np.argmin(P[:, :, 2], axis=1)
    dx = 0.0
    idx = np.where(w)[0]
    for i in idx[1:]:
        if st[i] == st[i - 1]:
            dx -= P[i, st[i], 0] - P[i - 1, st[i], 0]
    T = t_b - t_a
    return dict(T=T, swings=n, sw_per_s_foot=n / 2 / T if T > 0 else np.nan, sw_dur=dur, step_len=L,
                odo_m=dx, odo_v=dx / T if T > 0 else np.nan,
                hipL=float(np.degrees(d["q"][s][w][:, 9]).mean()), hipR=float(np.degrees(d["q"][s][w][:, 4]).mean()))


def steady(d, k):
    t = d["t"][k]; gb = d["gb"][k]; tl = tilt(gb); p, r = pr(gb)
    gy = d["gyro"][k]
    sr = slow(t, d["yaw"][k])
    yr = np.degrees(wz_world(d, k))
    return dict(jumps=jumps(d["act"][k], t), tilt_peak=float(tl.max()), tilt_mean=float(tl.mean()),
                pitch_sd=float(p.std()), roll_sd=float(r.std()), pitch_mean=float(p.mean()),
                rock=float(np.sqrt(np.nanmean(gy[:, 0] ** 2 + gy[:, 1] ** 2))),
                slow_yaw_sd=float(np.nanstd(sr)) if np.isfinite(sr).any() else np.nan,
                yaw_rate_mean=float(np.mean(yr)))


def falls(d):
    t, mode = d["t"], d["mode"]
    tl = tilt(d["gb"]); m = (tl > 30) & (mode == "walk")
    ep = runs(t, m, minrun=0.0)
    ss = int(sum(1 for i in range(1, len(t)) if mode[i - 1] == "walk" and mode[i] != "walk" and d["cmode"][i] == "walk"))
    return len(ep), ss


def analyse(g, logs, fk):
    B, F, S, Z, TU = [], [], [], [], []
    walk_s = 0.0; nf = nss = 0
    for d in logs:
        t, cmd, mode = d["t"], np.round(d["cmd"], 3), d["mode"]
        wm = mode == "walk"
        dt = np.diff(t); walk_s += float(dt[wm[1:] & (dt < 0.1)].sum())
        a_, b_ = falls(d); nf += a_; nss += b_
        tl = tilt(d["gb"])
        nz = np.any(cmd != 0, axis=1) & wm
        for c, a, b in presses(d):
            ta, tb = t[a], t[b]
            bad = np.where(tl[a:b + 1] > 30)[0]
            if len(bad): tb = t[a + bad[0]] - 0.5
            vx, vy, vt = c
            prev = (t >= ta - 0.5) & (t < ta)
            rest = not np.any(nz[prev])
            if vx == 0.25 and vy == 0 and abs(vt) <= 0.15 and rest:
                te = min(tb, ta + 1.3)
                if te - ta >= 0.75:
                    k = np.where((t >= ta) & (t <= te))[0]
                    rec = dict(t=float(ta - t[0]), vt=vt, **steady(d, k), **gait(d, fk, ta, te))
                    B.append(rec)
                    sk = np.where((t > t[b]) & (t <= t[b] + 1.5))[0]
                    if len(sk) > 20 and np.all(wm[sk]) and not np.any(nz[sk]) and t[sk[-1]] - t[b] > 1.4:
                        S.append(dict(**steady(d, sk), **gait(d, fk, t[sk[0]], t[sk[-1]])))
            if vx == 0.25 and vy == 0 and vt == 0 and tb - ta >= 2.5:
                k = np.where((t >= ta + 0.5) & (t <= tb))[0]
                F.append(dict(**steady(d, k), **gait(d, fk, ta + 0.5, tb)))
            if vx == 0 and vy == 0 and vt != 0:
                te = min(tb, ta + 2.0)
                if te - ta >= 1.0:
                    k = np.where((t >= ta) & (t <= te))[0]
                    tt = t[k]; sg = np.sign(vt); cm = abs(vt)
                    w = wz_world(d, k) * sg
                    ws = centre(tt, w, 0.1)
                    stl = [(p, q_) for p, q_ in runs(tt, ws < 0.25 * cm, minrun=0.0) if tt[q_] - tt[p] + 0.021 >= 0.25]
                    tm = trail(tt, w, 0.5); ok = tt - tt[0] >= 0.5
                    TU.append(dict(cmd=float(vt), T=float(te - ta), rate=float(w.mean()), ratio=float(w.mean() / cm),
                                   sd=float((d["gyro"][k][:, 2] * sg).std()), stalls=len(stl),
                                   stall_time=float(sum(tt[q_] - tt[p] + 0.021 for p, q_ in stl)),
                                   score=float(np.mean(np.exp(-(cm - tm[ok]) ** 2 / 0.1))) if ok.any() else np.nan,
                                   tilt_peak=float(tl[k].max()), jumps=jumps(d["act"][k], tt)))
        # zero command in walk mode, > 1.5 s after the last nonzero command or walk entry
        last = -1e9
        okz = np.zeros(len(t), bool)
        for i in range(len(t)):
            if not wm[i] or nz[i] or (i > 0 and not wm[i - 1]):
                last = t[i]
            okz[i] = wm[i] and not nz[i] and t[i] - last > 1.5
        for a, b in runs(t, okz, minrun=0.0):
            if t[b] - t[a] < 2.0: continue
            k = np.arange(a, b + 1)
            if np.any(np.diff(t[k]) > 0.2): continue
            Z.append(dict(**steady(d, k), **gait(d, fk, t[a], t[b])))
    return dict(walk_s=walk_s, falls=nf, self_stops=nss, bursts=B, full=F, settle=S, zero=Z, turns=TU)


def med(L, k):
    v = [x[k] for x in L if x.get(k) is not None and np.isfinite(x[k])]
    return (float(np.median(v)), float(min(v)), float(max(v))) if v else None


def fm(v, p=2):
    return "n/a" if v is None else f"{v[0]:.{p}f} ({v[1]:.{p}f}..{v[2]:.{p}f})"


def pool(L, k):
    v = [y for x in L for y in x[k]]
    return (float(np.mean(v)), len(v)) if v else (np.nan, 0)


def report(R):
    for g, r in R.items():
        print(f"\n######## {g}: walk-mode time {r['walk_s']:.1f} s, falls (tilt > 30 deg in walk) {r['falls']}, "
              f"self stops {r['self_stops']}")
        for lab in ("bursts", "full", "settle", "zero"):
            L = r[lab]
            if not L:
                print(f"  {lab}: none"); continue
            T = sum(x["T"] for x in L)
            sd, nsd = pool(L, "sw_dur"); sl, nsl = pool(L, "step_len")
            print(f"  {lab}: n {len(L)}, {T:.1f} s | jumps/s {fm(med(L, 'jumps'))} | peak tilt {fm(med(L, 'tilt_peak'), 1)} "
                  f"(max {max(x['tilt_peak'] for x in L):.1f}) | pitch sd {fm(med(L, 'pitch_sd'))} roll sd "
                  f"{fm(med(L, 'roll_sd'))} | rock rms {fm(med(L, 'rock'))} | slow yaw sd {fm(med(L, 'slow_yaw_sd'), 1)} | "
                  f"swings/s/foot {fm(med(L, 'sw_per_s_foot'))} | swing ms {sd * 1000:.0f} (n {nsd}) | step len mm "
                  f"{sl:.1f} (n {nsl}) | odo m/s {fm(med(L, 'odo_v'), 3)} | hip yaw L {fm(med(L, 'hipL'), 1)} R "
                  f"{fm(med(L, 'hipR'), 1)} | pitch mean {fm(med(L, 'pitch_mean'), 1)}")
            if g == "rcn030" and lab == "bursts":
                for x in L:
                    print(f"     t {x['t']:.1f} T {x['T']:.2f} vt {x['vt']:+.3f} jumps {x['jumps']:.2f} tilt {x['tilt_peak']:.1f} "
                          f"swings {x['swings']} odo {x['odo_m'] * 100:.1f} cm yaw {x['yaw_rate_mean']:+.1f} deg/s")
        if r["turns"]:
            for x in r["turns"]:
                print(f"  turn cmd {x['cmd']:+.2f} T {x['T']:.2f} rate {x['rate']:.3f} rad/s ratio {x['ratio']:.2f} sd {x['sd']:.2f} "
                      f"stalls {x['stalls']} ({x['stall_time']:.2f} s) score {x['score']:.2f} tilt {x['tilt_peak']:.1f} jumps {x['jumps']:.2f}")
            for c in sorted(set(abs(x["cmd"]) for x in r["turns"])):
                L = [x for x in r["turns"] if abs(x["cmd"]) == c]
                T = sum(x["T"] for x in L)
                print(f"  TURN |cmd| {c}: n {len(L)}, {T:.1f} s | ratio {fm(med(L, 'ratio'))} | sd {fm(med(L, 'sd'))} | "
                      f"stalls {sum(x['stalls'] for x in L)} ({sum(x['stalls'] for x in L) / T * 10:.1f} per 10 s) | score "
                      f"{fm(med(L, 'score'))} | peak tilt {fm(med(L, 'tilt_peak'), 1)} | jumps/s {fm(med(L, 'jumps'))}")


def main():
    fk = FK()
    R = {}
    for g, items in GROUPS.items():
        logs = []
        for p, cut in items:
            if not os.path.exists(p):
                print("MISSING", p, flush=True); continue
            logs.append(load_one(p, cut))
        R[g] = analyse(g, logs, fk)
        print("done", g, len(logs), flush=True, file=sys.stderr)
    json.dump(R, open(sys.argv[1], "w"), indent=1, default=float)
    report(R)


if __name__ == "__main__":
    main()
