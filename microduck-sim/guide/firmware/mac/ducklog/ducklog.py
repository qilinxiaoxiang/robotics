#!/usr/bin/env python3
"""ducklog: answer the usual questions about a MicroDuck walk_wired brain log in seconds, no simulation.

    python3 ducklog.py presses LOG [LOG ...]           press / release steadiness, medians per command kind
    python3 ducklog.py falls LOG [LOG ...]             every fall, the ticks before it, released first or tipping
    python3 ducklog.py joints LOG --at T --span S [--joints left_hip_pitch,Rkne]
    python3 ducklog.py compare LOG_A LOG_B [--ref walk61]
    python3 ducklog.py skills LOG [LOG ...]            sit and bend attempts
    python3 ducklog.py build-ref                       rebuild walk61_ref.json from the walk61 logs on this Mac
Every subcommand takes --json. Mac only (never on the A7Z). Runs in ~/.venvs/microduck-dyn (re-execs itself there).

Definitions are the existing scripts', imported, so numbers stay comparable:
- compare.py (battery-walk-20261122/michael-compare-20261124): tilt, pitch/roll (atan2(gb_x, -gb_z), + nose down;
  atan2(gb_y, -gb_z)), action jumps (a tick where one joint's action changes > 0.5 rad), presses (walk mode, nonzero
  command, same command joined over <= 0.1 s), runs, slow yaw rate (0.6 s), quaternion yaw, FK feet.
- compare.gait (swings per s per foot: foot lift > 4 mm over the rolling 1 s 10th percentile, >= 60 ms; leg odometry;
  hip yaw toe-out) is copied below as gait() working on FK feet cached once per log (same FK of the same q and gb).
- y4_metrics.py (walk-supplement-20261124): press kinds, walk stretches (y4_prep.py: mode walk, >= 0.5 s), the
  zero-command stretch after each release (to the next press, the stretch end or the stretch's first tilt > 30 deg).
- bend_fall_joints.py (bend-feasibility-20261124): goal angle = goal_tick converted with the per-joint sign and the
  pos_tick->q offset fitted (median) over the rows shown.
- duck_posture.py: posture class from body gravity gb and the knee/ankle fold; the raw quat is never used for posture.
Times are seconds after the log's first row unless marked as clock time (America/New_York).
"""
import argparse
import hashlib
import json
import math
import os
import sys
import time
import warnings

T_PROC = time.time()
warnings.filterwarnings("ignore", category=RuntimeWarning)
VENV = os.path.expanduser("~/.venvs/microduck-dyn/bin/python")
try:
    import numpy as np
    import mujoco  # noqa: F401
except ImportError:
    if os.path.exists(VENV) and os.path.realpath(sys.executable) != os.path.realpath(VENV):
        os.execv(VENV, [VENV] + sys.argv)
    raise

HERE = os.path.dirname(os.path.abspath(__file__))
MAC = os.path.dirname(HERE)
SIM = os.path.abspath(os.path.join(MAC, "..", "..", ".."))
BW = os.path.join(SIM, "extensions", "battery-walk-20261122")
sys.path.insert(0, os.path.join(BW, "michael-compare-20261124"))
import compare as C  # noqa: E402
sys.path.insert(0, os.path.join(BW, "walk-supplement-20261124"))
import y4_metrics as Y  # noqa: E402  (its `import compare` resolves to the module above; it points C.XML at the walkstep copy)
sys.path.insert(0, MAC)
import duck_posture as DP  # noqa: E402

if not os.path.exists(C.XML):
    C.XML = os.path.join(SIM, "microduck_rl", "src", "mjlab_microduck", "robot", "microduck", "robot_groundcontact.xml")
CACHE = os.environ.get("DUCKLOG_CACHE") or os.path.join(HERE, ".cache")  # env override: timing a cold parse
CACHE_VERSION = "1"
REF = os.path.join(HERE, "walk61_ref.json")
NAMES = DP.NAMES
ALIAS = {"lhip": "left_hip_pitch", "rhip": "right_hip_pitch", "lkne": "left_knee", "rkne": "right_knee",
         "lank": "left_ankle", "rank": "right_ankle"}
DEFAULT_JOINTS = ["left_hip_pitch", "right_hip_pitch", "left_knee", "right_knee", "left_ankle", "right_ankle"]
TICK = 2 * math.pi / 4096
SIGN = np.ones(14)
SIGN[10] = SIGN[11] = -1.0  # bend_fall_joints.SIGN: head_pitch, neck_pitch
SKILL_MODES = ("sit", "groundpick")
WINDOWS = ("press", "pre", "post")
METRICS = ("pitch_sd", "roll_sd", "tilt_peak", "jumps_s", "swings_per_s_foot", "quiet_s")


# ---------------- parse once, cache ----------------
def cache_path(path):
    st = os.stat(path)
    key = f"{os.path.abspath(path)}|{st.st_size}|{st.st_mtime_ns}|{CACHE_VERSION}"
    stem = os.path.basename(path).replace(".jsonl", "")
    return os.path.join(CACHE, f"{stem}-{hashlib.sha1(key.encode()).hexdigest()[:12]}.npz")


def nan14(v):
    if not v:
        return [np.nan] * 14
    v = list(v)[:14]
    return [np.nan if x is None else x for x in v] + [np.nan] * (14 - len(v))


def parse(path):
    """One pass over the log, line by line. Row filter as compare.load_one / y4_metrics.frame."""
    T, M, CM, CV, GB, Q, GY, A, QU, GT, PT, CU, SV, LM, HO = ([] for _ in range(15))
    t_first = None
    with open(path, "rb") as f:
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
            if t_first is None:
                t_first = t
            q, gb = r.get("q"), r.get("gb")
            if not q or not gb or len(q) != 14 or any(v is None for v in q) or r.get("imu_valid") is False:
                continue
            c = r.get("cmd") or {}
            T.append(t); M.append(str(r.get("mode"))); CM.append(str(c.get("mode"))); CV.append(Y.cmd_vec(c))
            GB.append(gb); Q.append(q); GY.append(r.get("gyro_body") or [np.nan] * 3)
            A.append(nan14(r.get("action"))); QU.append(r.get("quat") or [np.nan] * 4)
            g = r.get("goal_tick")
            GT.append(nan14([g.get(str(j + 1)) for j in range(14)] if isinstance(g, dict) else g))
            PT.append(nan14(r.get("pos_tick"))); CU.append(nan14(r.get("cur_ma")))
            sv = r.get("servo_v")
            SV.append(sv[1] if isinstance(sv, list) and len(sv) > 1 and sv[1] is not None else np.nan)
            LM.append(r.get("legs_ma") if r.get("legs_ma") is not None else np.nan)
            HO.append(bool(r.get("hold_on")))
    o = np.argsort(T, kind="stable")
    d = dict(t=np.array(T, float)[o], mode=np.array(M)[o], cmode=np.array(CM)[o], cmd=np.array(CV, float)[o],
             gb=np.array(GB, float)[o], q=np.array(Q, float)[o], gyro=np.array(GY, float)[o],
             act=np.array(A, float)[o], goal=np.array(GT, float)[o], pos=np.array(PT, float)[o],
             cur=np.array(CU, float)[o], servo_v=np.array(SV, float)[o], legs_ma=np.array(LM, float)[o],
             hold_on=np.array(HO, bool)[o], t_first=np.array(t_first if t_first is not None else np.nan))
    d["yaw"] = C.qyaw(np.array(QU, float)[o])
    fk = C.FK()
    d["feet"] = fk.feet(d["q"], d["gb"]) if len(d["t"]) else np.zeros((0, 2, 3))
    return d


def load(path):
    cp = cache_path(path)
    if os.path.exists(cp):
        with np.load(cp) as z:
            d = {k: z[k] for k in z.files}
        d["cached"] = True
        return d
    d = parse(path)
    os.makedirs(CACHE, exist_ok=True)
    tmp = cp + ".tmp.npz"
    np.savez(tmp, **d)
    os.replace(tmp, cp)
    d["cached"] = False
    return d


# ---------------- measures ----------------
def roll_pct(t, z, half=0.5, p=10):
    """compare.roll_pct (np.percentile of z over t +- half, linear method), vectorised; equality is in test_ducklog."""
    lo = np.searchsorted(t, t - half)
    hi = np.searchsorted(t, t + half, side="right")
    n = hi - lo
    W = int(n.max())
    idx = lo[:, None] + np.arange(W)[None, :]
    v = z[np.minimum(idx, len(z) - 1)]
    v = np.where(idx < hi[:, None], v, np.inf)
    v.sort(axis=1)
    pos = (n - 1) * (p / 100.0)
    f = np.floor(pos).astype(int)
    c = np.minimum(f + 1, n - 1)
    r = np.arange(len(t))
    a, b = v[r, f], v[r, c]
    return a + (b - a) * (pos - f)


def gait(d, t_a, t_b, lo=0, hi=None):
    """compare.gait copied, on the cached FK feet, restricted to rows lo..hi (the walk stretch, as y4 measure does)."""
    hi = len(d["t"]) if hi is None else hi
    t = d["t"][lo:hi]
    s = np.where((t >= t_a - 0.5) & (t <= t_b + 0.5))[0]
    T = t_b - t_a
    if len(s) < 2:
        return dict(T=T, swings=0, sw_per_s_foot=np.nan, lift_offs=[], odo_m=np.nan, odo_v=np.nan,
                    hipL=np.nan, hipR=np.nan)
    ts = t[s]
    w = (ts >= t_a) & (ts <= t_b)
    P = d["feet"][lo:hi][s]
    n, offs = 0, []
    for j in (0, 1):
        z = P[:, j, 2]
        lift = z - roll_pct(ts, z)
        for a, b in C.runs(ts, lift > C.H):
            if t_a <= ts[a] <= t_b:
                n += 1
                offs.append(float(ts[a]))
    st = np.argmin(P[:, :, 2], axis=1)
    idx = np.where(w)[0]
    i = idx[1:]
    i = i[st[i] == st[i - 1]]
    dx = -float(np.sum(P[i, st[i], 0] - P[i - 1, st[i], 0]))
    qw = d["q"][lo:hi][s][w]
    return dict(T=T, swings=n, sw_per_s_foot=n / 2 / T if T > 0 else np.nan, lift_offs=sorted(offs), odo_m=dx,
                odo_v=dx / T if T > 0 else np.nan,
                hipL=float(np.degrees(qw[:, 9]).mean()) if len(qw) else np.nan,
                hipR=float(np.degrees(qw[:, 4]).mean()) if len(qw) else np.nan)


def stretches(d, min_s=Y.__dict__.get("MIN_STRETCH_S", 0.5)):
    """y4_prep.py: runs of walk-mode rows, >= 0.5 s."""
    wm = d["mode"] == "walk"
    out, i, n = [], 0, len(wm)
    while i < n:
        if not wm[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and wm[j + 1]:
            j += 1
        if d["t"][j] - d["t"][i] >= min_s:
            out.append((i, j + 1))
        i = j + 1
    return out


def r(x, n=3):
    return None if x is None or not np.isfinite(x) else round(float(x), n)


def steady(d, k, g):
    t = d["t"][k]
    if len(k) < 2:
        return dict(n=int(len(k)))
    p, ro = C.pr(d["gb"][k])
    return dict(T=r(t[-1] - t[0] + 0.02, 2), pitch_sd=r(p.std(), 2), roll_sd=r(ro.std(), 2),
                pitch_mean=r(p.mean(), 1), tilt_peak=r(C.tilt(d["gb"][k]).max(), 1),
                jumps_s=r(C.jumps(d["act"][k], t), 2), swings_per_s_foot=r(g["sw_per_s_foot"], 2))


def quiet_after(d, lo, hi, z0, z1, jt):
    """Seconds from the release until 1.0 s passes with no swing lift-off and no action jump (None if never)."""
    if z1 - z0 < 1.0:
        return None
    g = gait(d, z0, z1, lo, hi)
    ev = np.array(sorted(g["lift_offs"] + [x for x in jt if z0 <= x <= z1]))
    start = z0
    for e in ev:
        if e - start >= 1.0:
            break
        start = e
    return r(start - z0, 2) if z1 - start >= 1.0 else None


def press_records(d):
    """Every press of every walk stretch with its three windows and y4's zero stretch after the release."""
    out = []
    t0 = float(d["t_first"])
    da = np.abs(np.diff(d["act"], axis=0))
    jmask = np.concatenate([[False], np.isfinite(da).all(axis=1) & (np.nan_to_num(da).max(axis=1) > 0.5)])
    for si, (lo, hi) in enumerate(stretches(d)):
        ts_abs = d["t"][lo:hi]
        ta0 = ts_abs[0]
        sd = {k: d[k][lo:hi] for k in ("t", "mode", "cmd", "gb", "q", "act")}
        sd["cmd"] = np.round(sd["cmd"], 3)
        t = sd["t"]
        nz = np.any(sd["cmd"] != 0, axis=1)
        tl = C.tilt(sd["gb"])
        over = np.where(tl > 30)[0]
        t_end = float(t[over[0]]) if len(over) else float(t[-1])
        jt = list(t[jmask[lo:hi]])
        P = C.presses(sd)
        p_all, ro_all = C.pr(sd["gb"])
        for j, (c, a, b) in enumerate(P):
            ta, tb = float(t[a]), float(t[b])
            nxt = float(t[P[j + 1][1]]) if j + 1 < len(P) else float(t[-1])
            rec = dict(log_s=r(ta - t0, 2), stretch=si + 1, stretch_s=r(ta - ta0, 2), kind=Y.kind(c), cmd=list(c),
                       dur_s=r(tb - ta + 0.02, 2), cut_by_fall=bool(len(over) and tb >= t_end - 0.05))
            te = min(tb, t_end)
            k = np.where((t >= ta) & (t <= te))[0]
            g = gait(d, ta, te, lo, hi)
            w = steady(sd, k, g)
            sr = C.slow(t[k], d["yaw"][lo:hi][k]) if len(k) > 1 else np.array([np.nan])
            w.update(slow_yaw_sd=r(np.nanstd(sr), 1) if np.isfinite(sr).any() else None, odo_v=r(g["odo_v"], 4),
                     hip_yaw_L=r(g["hipL"], 1), hip_yaw_R=r(g["hipR"], 1))
            rec["press"] = w
            pa = max(ta, te - 2.0)
            k = np.where((t >= pa) & (t <= te))[0]
            rec["pre"] = steady(sd, k, gait(d, pa, te, lo, hi))
            z0 = tb + 0.02
            z1 = min(nxt, t_end, z0 + 5.0)
            k = np.where((t >= z0) & (t < z1) & ~nz)[0]
            if z1 - z0 >= 0.2 and len(k) >= 2:
                post = steady(sd, k, gait(d, z0, z1, lo, hi))
                post["quiet_s"] = quiet_after(d, lo, hi, z0, min(nxt, t_end), jt)
            else:
                post = dict(T=r(max(z1 - z0, 0), 2), note="next press or fall within 0.2 s")
            rec["post"] = post
            # y4_metrics.measure zero_after_release, same cuts
            zz1 = min(nxt, t_end)
            k = np.where((t >= z0) & (t < zz1) & ~nz)[0]
            if zz1 - z0 >= 0.5 and len(k) >= 20:
                g = gait(d, z0, zz1, lo, hi)
                rec["zero_after"] = dict(dur_s=r(zz1 - z0, 2), jumps_s=r(C.jumps(sd["act"][k], t[k]), 2),
                                         swings_per_s_foot=r(g["sw_per_s_foot"], 2),
                                         pitch_mean=r(float(np.mean(p_all[k])), 1),
                                         ends_in_fall=bool(len(over) and abs(zz1 - t_end) < 0.05))
            out.append(rec)
    return out


def group(kind):
    return {"fwd": "forward", "back": "back", "turnL": "turn", "turnR": "turn", "combined": "mixed"}.get(kind, kind)


def medians(recs):
    out = {}
    for grp in ("forward", "back", "turn", "mixed"):
        L = [x for x in recs if group(x["kind"]) == grp]
        if not L:
            continue
        m = dict(n=len(L), dur_s=r(np.median([x["dur_s"] for x in L]), 2))
        for wn in WINDOWS:
            for mk in METRICS:
                v = [x[wn].get(mk) for x in L if x[wn].get(mk) is not None]
                if v:
                    m[f"{wn}.{mk}"] = r(np.median(v), 2)
        out[grp] = m
    return out


# ---------------- falls ----------------
def fall_list(d, arm_s=1.0, arm_deg=15.0, fall_deg=30.0):
    t, tl = d["t"], C.tilt(d["gb"])
    p, ro = C.pr(d["gb"])
    t0 = float(d["t_first"])
    cmd = np.round(d["cmd"], 3)
    nz = np.any(cmd != 0, axis=1) & (d["cmode"] == "walk")
    # armed by a run of >= arm_s under arm_deg; a wobble between arm_deg and fall_deg keeps it armed; a fall disarms
    out, calm_since, armed = [], None, False
    for i in range(len(t)):
        if tl[i] < arm_deg:
            if calm_since is None:
                calm_since = t[i]
            if t[i] - calm_since >= arm_s:
                armed = True
            continue
        calm_since = None
        if tl[i] > fall_deg and armed:
            out.append(i)
            armed = False
    res = []
    for i in out:
        held = bool(nz[i])
        prev = np.where(nz[:i])[0]
        rel = int(prev[-1]) if len(prev) else None
        rec = dict(log_s=r(t[i] - t0, 2), clock=clock(t[i]), pitch=r(p[i], 1), roll=r(ro[i], 1),
                   direction="nose down" if p[i] > abs(ro[i]) else "nose up" if -p[i] > abs(ro[i]) else
                   ("toward +y (left)" if ro[i] > 0 else "toward -y (right)"),
                   mode=str(d["mode"][i]), cmd_mode=str(d["cmode"][i]), cmd=[float(x) for x in cmd[i]], held=held)
        if rel is not None:
            # release time = last nonzero row + 0.02 s (y4_metrics: a press ends at t[b] + 0.02); the state at the release
            # is read on that last nonzero row. Tilt rate = slope of a line fitted to the tilt over the 0.5 s up to it
            # (about 1.5 step periods, so the step-to-step sway averages out).
            k0 = np.where((t >= t[rel] - 0.5) & (t <= t[rel]))[0]
            rate = float(np.polyfit(t[k0] - t[rel], tl[k0], 1)[0]) if len(k0) >= 3 else np.nan
            rec.update(release_log_s=r(t[rel] + 0.02 - t0, 2), release_s_before=r(t[i] - t[rel] - 0.02, 2),
                       released_cmd=[float(x) for x in cmd[rel]],
                       at_release=dict(tilt=r(tl[rel], 1), tilt_rate_deg_s=r(rate, 1), pitch=r(p[rel], 1),
                                       roll=r(ro[rel], 1)))
            first = (not held) and tl[rel] < 10 and not rate > 10.0
            rec["verdict"] = "held the command" if held else ("released first" if first else "already tipping at the release")
            a = int(np.searchsorted(t, t[rel] - 0.6))
        else:
            rec["verdict"] = "no command before it"
            a = int(np.searchsorted(t, t[i] - 0.6))
        dmax = np.concatenate([[0.0], np.nanmax(np.abs(np.diff(d["act"], axis=0)), axis=1)]) if len(t) > 1 else [0.0]
        rec["ticks"] = [dict(s=r(t[k] - t[i], 2), mode=str(d["mode"][k]), cmd=[float(x) for x in cmd[k]],
                             tilt=r(tl[k], 1), pitch=r(p[k], 1), roll=r(ro[k], 1),
                             dact=r(dmax[k] if np.isfinite(dmax[k]) else np.nan, 2)) for k in range(a, i + 1)]
        res.append(rec)
    return res


def burst_list(d, rate=7.0, win=1.0, gap=0.5):
    """Stretches of walk mode where the action jumps at `rate` per second or more (1 s window), each tagged with the
    command it started under and whether it ended in a fall. Answers: is the shaking tied to zero command, or to walking?"""
    t0 = float(d["t_first"])
    da = np.abs(np.diff(d["act"], axis=0))
    jmask = np.concatenate([[False], np.isfinite(da).all(axis=1) & (np.nan_to_num(da).max(axis=1) > 0.5)])
    out, tot = [], dict(cmd_s=0.0, zero_s=0.0, cmd_burst_s=0.0, zero_burst_s=0.0)
    quiet_pitch = []
    for lo, hi in stretches(d):
        t = d["t"][lo:hi]
        cmd = np.round(d["cmd"][lo:hi], 3)
        nz = np.any(cmd != 0, axis=1)
        tl = C.tilt(d["gb"][lo:hi])
        p, ro = C.pr(d["gb"][lo:hi])
        over = np.where(tl > 30)[0]
        n_end = int(over[0]) + 1 if len(over) else len(t)  # nothing after the fall counts
        cj = np.concatenate([[0], np.cumsum(jmask[lo:hi])])
        a = np.searchsorted(t, t - win / 2)
        b = np.searchsorted(t, t + win / 2, side="right")
        jr = (cj[b] - cj[a]) / win
        dt = np.diff(t, append=t[-1] + 0.02).clip(0, 0.1)
        live = np.arange(len(t)) < n_end
        hot = (jr >= rate) & live
        tot["cmd_s"] += float(dt[nz & live].sum()); tot["zero_s"] += float(dt[~nz & live].sum())
        tot["cmd_burst_s"] += float(dt[nz & hot].sum()); tot["zero_burst_s"] += float(dt[~nz & hot].sum())
        quiet_pitch += list(p[(~nz) & live & (jr == 0) & (tl < 8)])
        idx = np.where(hot)[0]
        if not len(idx):
            continue
        segs, s, e = [], idx[0], idx[0]
        for i in idx[1:]:
            if t[i] - t[e] <= gap:
                e = i
            else:
                segs.append((s, e)); s = e = i
        segs.append((s, e))
        rel = np.where(nz[:-1] & ~nz[1:])[0] + 1  # first zero row after a release
        for s, e in segs:
            fell = bool(len(over) and t[over[0]] - t[e] <= 1.0)
            w0 = (t >= t[s] - 1.0) & (t < t[s] - 0.5)
            w1 = (t >= t[s] - 0.5) & (t < t[s])
            k = np.arange(s, e + 1)
            last = rel[rel <= s]
            rec = dict(log_s=r(t[s] - t0, 2), dur_s=r(t[e] - t[s] + 0.02, 2),
                       start_cmd="zero" if not nz[s] else Y.kind(tuple(cmd[s])), cmd=[float(x) for x in cmd[s]],
                       since_release_s=r(t[s] - t[last[-1]], 2) if (not nz[s] and len(last)) else None,
                       zero_share=r(float((~nz[k]).mean()), 2), jumps_s_peak=r(float(jr[k].max()), 1),
                       tilt_at_start=r(float(tl[s]), 1), tilt_peak=r(float(tl[k].max()), 1),
                       pitch_1s_before=r(float(p[w0].mean()), 1) if w0.any() else None,
                       pitch_half_s_before=r(float(p[w1].mean()), 1) if w1.any() else None,
                       pitch_peak=r(float(p[k].max()), 1), roll_abs_peak=r(float(np.abs(ro[k]).max()), 1),
                       ended="fall" if fell else "recovered")
            out.append(rec)
    qp = r(float(np.median(quiet_pitch)), 1) if quiet_pitch else None
    return dict(rate=rate, quiet_pitch_deg=qp, totals={k: r(v, 1) for k, v in tot.items()}, bursts=out)


def print_bursts(path, B):
    T = B["totals"]
    print(f"## {path}: {len(B['bursts'])} bursts (action jumps >= {B['rate']:.0f} per s over 1 s); quiet-stand pitch {fmt(B['quiet_pitch_deg'], 1)} deg")
    for lab, a, b in (("command held", "cmd_s", "cmd_burst_s"), ("zero command", "zero_s", "zero_burst_s")):
        share = 100.0 * T[b] / T[a] if T[a] else float("nan")
        print(f"   {lab:13s} {T[a]:6.1f} s of walk mode, {T[b]:5.1f} s in bursts ({share:.0f} %)")
    for x in B["bursts"]:
        sr = "" if x["since_release_s"] is None else f" {x['since_release_s']:.2f} s after release"
        print(f"  {x['log_s']:7.2f} s  {x['dur_s']:5.2f} s  starts under {x['start_cmd']:5s}{sr}  zero share {x['zero_share']:.2f}  "
              f"jumps/s pk {x['jumps_s_peak']:.0f}  tilt start/pk {fmt(x['tilt_at_start'], 1)}/{fmt(x['tilt_peak'], 1)}  "
              f"pitch -1 s/-0.5 s/pk {fmt(x['pitch_1s_before'], 1)}/{fmt(x['pitch_half_s_before'], 1)}/{fmt(x['pitch_peak'], 1)}  "
              f"roll pk {fmt(x['roll_abs_peak'], 1)}  {x['ended']}")


def clock(tt):
    from datetime import datetime
    from zoneinfo import ZoneInfo
    return datetime.fromtimestamp(float(tt), ZoneInfo("America/New_York")).strftime("%H:%M:%S.%f")[:-4]


def parse_time(s, d):
    """Seconds after log start, or HH:MM:SS[.s] clock time (America/New_York, the log's date)."""
    if ":" not in s:
        return float(d["t_first"]) + float(s)
    from datetime import datetime
    from zoneinfo import ZoneInfo
    tz = ZoneInfo("America/New_York")
    day = datetime.fromtimestamp(float(d["t_first"]), tz).date()
    hh, mm, ss = s.split(":")
    sec = float(ss)
    base = datetime(day.year, day.month, day.day, int(hh), int(mm), int(sec), tzinfo=tz).timestamp() + sec % 1
    if base < float(d["t_first"]) - 3600:
        base += 86400
    return base


# ---------------- goal angles ----------------
def goal_rad(d, k):
    """bend_fall_joints.offsets + goal_rad over rows k: (goal rad, fit residual rad) in model frame."""
    pos, q, goal = d["pos"][k], d["q"][k], d["goal"][k]
    off = np.nanmedian((pos - 2048) * TICK - q * SIGN, axis=0)
    g = ((goal - 2048) * TICK - off) * SIGN
    resid = np.nanmax(np.abs(((pos[:, :10] - 2048) * TICK - off[:10]) * SIGN[:10] - q[:, :10])) if np.isfinite(pos).any() else np.nan
    return g, resid


def first_move(x, t, thr):
    dev = np.abs(x - x[0])
    i = np.where(dev > thr)[0]
    return (float(t[i[0]]), int(np.sign(x[i[0]] - x[0]))) if len(i) else (None, 0)


def joints(d, at, span, names):
    t = d["t"]
    k = np.where((t >= at - span) & (t <= at + span))[0]
    if not len(k):
        return dict(error="no rows in that window")
    g, resid = goal_rad(d, k)
    rows, summ = [], []
    tl = C.tilt(d["gb"][k])
    pit = np.degrees(np.arcsin(np.clip(d["gb"][k][:, 0], -1, 1)))
    js = [NAMES.index(n) for n in names]
    for ii, kk in enumerate(k):
        row = dict(s=r(t[kk] - at, 2), log_s=r(t[kk] - float(d["t_first"]), 2), mode=str(d["mode"][kk]),
                   pitch=r(pit[ii], 1), tilt=r(tl[ii], 1))
        for j in js:
            gd, md = math.degrees(g[ii, j]) if np.isfinite(g[ii, j]) else np.nan, math.degrees(d["q"][kk, j])
            row[NAMES[j]] = dict(goal=r(gd, 1), meas=r(md, 1), gap=r(gd - md, 1), cur=r(d["cur"][kk, j], 0))
        rows.append(row)
    tt = t[k] - at
    for j in js:
        gd, md = np.degrees(g[:, j]), np.degrees(d["q"][k, j])
        gap = gd - md
        ok = np.isfinite(gap)
        if not ok.any():
            summ.append(dict(joint=NAMES[j], note="no goal_tick in the window"))
            continue
        ip = int(np.nanargmax(np.abs(np.where(ok, gap, 0))))
        gm, gs = first_move(np.where(np.isfinite(gd), gd, gd[ok][0]), tt, 3.0)
        mm, ms = first_move(md, tt, 3.0)
        if gm is None and mm is None:
            first = "neither moved more than 3 deg"
        elif mm is None or (gm is not None and gm < mm):
            first = f"goal first ({gm:+.2f} s, measured {'never' if mm is None else f'{mm:+.2f} s'})"
        elif gm is None or mm < gm:
            first = f"joint first ({mm:+.2f} s, goal {'never' if gm is None else f'{gm:+.2f} s'})"
        else:
            first = f"same tick ({gm:+.2f} s)"
        summ.append(dict(joint=NAMES[j], peak_gap=r(gap[ip], 1), at_s=r(tt[ip], 2), goal_at_peak=r(gd[ip], 1),
                         meas_at_peak=r(md[ip], 1), first_move=first, goal_dir=gs, meas_dir=ms))
    return dict(at_log_s=r(at - float(d["t_first"]), 2), at_clock=clock(at), span_s=span,
                fit_residual_deg=r(math.degrees(resid), 2) if np.isfinite(resid) else None, rows=rows, summary=summ)


# ---------------- skills ----------------
def skills(d):
    t, cm, mode = d["t"], d["cmode"], d["mode"]
    t0 = float(d["t_first"])
    out = []
    i, n = 0, len(t)
    while i < n:
        if cm[i] not in SKILL_MODES or (i > 0 and cm[i - 1] == cm[i]):
            i += 1
            continue
        skill = str(cm[i])
        j = i
        while j + 1 < n and cm[j + 1] == skill:
            j += 1
        # attempt window: command start until the brain leaves the skill mode and 2 s pass, or monitor (stop/fall)
        e = j
        while e + 1 < n and (mode[e + 1] in SKILL_MODES or t[e + 1] - t[j] < 0.5) and t[e + 1] - t[i] < 120 \
                and mode[e + 1] != "monitor":
            e += 1
        end = e
        while end + 1 < n and t[end + 1] - t[e] < 2.0 and mode[end + 1] != "monitor" and cm[end + 1] not in SKILL_MODES:
            end += 1
        k = np.arange(i, end + 1)
        labels = [DP.classify(list(d["gb"][x]), list(d["q"][x]))[0] for x in k]
        pit = np.degrees(np.arcsin(np.clip(d["gb"][k][:, 0], -1, 1)))
        tt = t[k] - t[i]
        target = "sitting" if skill == "sit" else "bending (squat on its feet)"
        held = [x == target for x in labels]
        hold = float(sum(np.diff(tt)[np.array(held[:-1])])) if len(k) > 1 else 0.0
        after = np.where((t > t[end]) & (t <= t[end] + 1.0))[0]  # the monitor rows a tilt stop switches to
        fell = bool((C.tilt(d["gb"][np.concatenate([k, after])]) > 40).any())
        stood = False
        last_skill = max([x for x in range(len(k)) if mode[k[x]] in SKILL_MODES], default=0)
        run0 = None
        for x in range(last_skill, len(k)):
            if labels[x] == "standing":
                run0 = tt[x] if run0 is None else run0
                if tt[x] - run0 >= 0.5:
                    stood = True
                    break
            else:
                run0 = None
        g, _ = goal_rad(d, k)
        rev = None
        for jj in range(10):
            x = np.degrees(g[:, jj])
            if not np.isfinite(x).all():
                continue
            tm, sgn = first_move(x, tt, 5.0)
            if tm is None:
                continue
            ext = x[0]
            for y, ty in zip(x, tt):
                if ty < tm:
                    continue
                ext = max(ext, y) if sgn > 0 else min(ext, y)
                if (ext - y) * sgn > 5.0:
                    if rev is None or ty < rev[1]:
                        rev = (NAMES[jj], float(ty), float(ext - x[0]))
                    break
        ip, im = int(np.argmax(pit)), int(np.argmin(pit))
        samp = " ".join(f"{pit[np.searchsorted(tt, s_)]:+.0f}" for s_ in np.arange(0, min(tt[-1], 6.0), 0.5))
        out.append(dict(skill=skill, log_s=r(t[i] - t0, 2), clock=clock(t[i]), cmd_s=r(t[j] - t[i] + 0.02, 2),
                        window_s=r(tt[-1], 2), end_mode=str(mode[k[-1]]),
                        pitch=dict(start=r(pit[0], 1), max=r(pit[ip], 1), max_at=r(tt[ip], 2), min=r(pit[im], 1),
                                   min_at=r(tt[im], 2), end=r(pit[-1], 1), every_0p5s=samp),
                        hold_s=r(hold, 2), fell=fell, returned_to_standing=stood,
                        first_goal_reversal=None if rev is None else dict(joint=rev[0], at_s=r(rev[1], 2),
                                                                          moved_deg=r(rev[2], 1))))
        i = end + 1
    return out


# ---------------- printing ----------------
def fmt(v, p=2):
    return "-" if v is None else f"{v:.{p}f}" if isinstance(v, float) else str(v)


def wline(w):
    if "note" in w:
        return w["note"]
    s = (f"T {fmt(w.get('T'))} pitch sd {fmt(w.get('pitch_sd'))} roll sd {fmt(w.get('roll_sd'))} tilt pk "
         f"{fmt(w.get('tilt_peak'), 1)} jumps/s {fmt(w.get('jumps_s'))} swings/s/foot {fmt(w.get('swings_per_s_foot'))}")
    if "quiet_s" in w:
        s += f" quiet after {fmt(w.get('quiet_s'))} s"
    if "slow_yaw_sd" in w:
        s += f" slow yaw sd {fmt(w.get('slow_yaw_sd'), 1)} odo {fmt(w.get('odo_v'), 3)} m/s toe L/R {fmt(w.get('hip_yaw_L'), 1)}/{fmt(w.get('hip_yaw_R'), 1)}"
    return s


def print_presses(path, recs):
    print(f"## {path}: {len(recs)} presses")
    for x in recs:
        c = x["cmd"]
        print(f"{x['log_s']:8.2f} s  {x['kind']:8s} vx {c[0]:+.2f} vy {c[1]:+.2f} vt {c[2]:+.3f}  {x['dur_s']:.2f} s"
              f"{'  CUT BY FALL' if x['cut_by_fall'] else ''}")
        for wn, lab in (("press", "press"), ("pre", "2 s before release"), ("post", "5 s after release")):
            print(f"    {lab:18s} {wline(x[wn])}")
        z = x.get("zero_after")
        if z:
            print(f"    {'zero stretch (y4)':18s} {z['dur_s']:.2f} s jumps/s {fmt(z['jumps_s'])} swings/s/foot "
                  f"{fmt(z['swings_per_s_foot'])} pitch mean {fmt(z['pitch_mean'], 1)}{' ends in fall' if z['ends_in_fall'] else ''}")
    print_medians(medians(recs))


def print_medians(m, label="medians"):
    for grp, v in m.items():
        print(f"{label} {grp}: n {v['n']} length {fmt(v['dur_s'])} s")
        for wn in WINDOWS:
            items = [f"{mk} {fmt(v.get(f'{wn}.{mk}'))}" for mk in METRICS if f"{wn}.{mk}" in v]
            print(f"    {wn:5s} " + ", ".join(items))


def print_falls(path, F, stride):
    print(f"## {path}: {len(F)} falls (tilt > 30 deg after >= 1 s under 15 deg)")
    for x in F:
        print(f"fall at {x['log_s']:.2f} s ({x['clock']}): {x['direction']}, pitch {x['pitch']:+.1f} roll {x['roll']:+.1f}, "
              f"mode {x['mode']}, cmd {x['cmd_mode']} {x['cmd']}{' (held)' if x['held'] else ''}")
        if "release_log_s" in x:
            a = x["at_release"]
            print(f"  last release at {x['release_log_s']:.2f} s, {x['release_s_before']:.2f} s before, of {x['released_cmd']}")
        for row in x["ticks"][::stride]:
            print(f"    {row['s']:+6.2f} {row['mode']:9s} cmd {row['cmd'][0]:+.2f} {row['cmd'][1]:+.2f} {row['cmd'][2]:+.3f} "
                  f"tilt {row['tilt']:5.1f} pitch {row['pitch']:+6.1f} roll {row['roll']:+6.1f} max|dact| {fmt(row['dact'])}")
        if "at_release" in x:
            a = x["at_release"]
            print(f"  verdict: {x['verdict']} (at the release tilt {a['tilt']:.1f} deg, rate {fmt(a['tilt_rate_deg_s'], 1)} deg/s, "
                  f"pitch {a['pitch']:+.1f}, roll {a['roll']:+.1f})")
        else:
            print(f"  verdict: {x['verdict']}")


def print_joints(path, J):
    if "error" in J:
        print(J["error"]); return
    print(f"## {path}: around {J['at_log_s']} s ({J['at_clock']}) +- {J['span_s']} s; pos_tick->q fit residual "
          f"{J['fit_residual_deg']} deg; goal from goal_tick, deg; cur mA")
    names = [s["joint"] for s in J["summary"]]
    print("     s  mode       pitch | " + " | ".join(f"{n} goal meas gap cur" for n in names))
    for row in J["rows"]:
        cells = [f"{fmt(row[n]['goal'], 0)} {fmt(row[n]['meas'], 0)} {fmt(row[n]['gap'], 0)} {fmt(row[n]['cur'], 0)}" for n in names]
        print(f"{row['s']:+6.2f} {row['mode'][:10]:10s} {row['pitch']:+5.0f} | " + " | ".join(cells))
    for s in J["summary"]:
        if "note" in s:
            print(f"{s['joint']}: {s['note']}"); continue
        print(f"{s['joint']}: peak gap {s['peak_gap']:+.1f} deg at {s['at_s']:+.2f} s (goal {s['goal_at_peak']:+.1f}, "
              f"measured {s['meas_at_peak']:+.1f}); {s['first_move']}")


def print_skills(path, S):
    print(f"## {path}: {len(S)} sit/bend attempts")
    for x in S:
        p = x["pitch"]
        rv = x["first_goal_reversal"]
        print(f"{x['skill']:10s} at {x['log_s']:.2f} s ({x['clock']}): command {x['cmd_s']} s, window {x['window_s']} s, "
              f"ends in {x['end_mode']}; hold {x['hold_s']} s; fell {x['fell']}; back to standing {x['returned_to_standing']}")
        print(f"    pitch start {p['start']:+.1f} max {p['max']:+.1f} at {p['max_at']:.2f} s min {p['min']:+.1f} at "
              f"{p['min_at']:.2f} s end {p['end']:+.1f} (deg, asin gb x, + nose down); first 6 s every 0.5 s: {p['every_0p5s']}")
        print("    first goal reversal: " + ("none" if rv is None else f"{rv['joint']} at {rv['at_s']:.2f} s after moving {rv['moved_deg']:+.1f} deg"))


# ---------------- reference ----------------
def ref_logs():
    """walk61 good-day logs named in straight-stability-20261123/summary.txt (via compare.py GROUPS) found on this Mac."""
    names = [os.path.basename(p) for p, _ in C.GROUPS["walk61"]]
    found = []
    for root, _, files in os.walk(os.path.join(SIM, "extensions")):
        for f in files:
            if f in names:
                found.append(os.path.join(root, f))
    return names, sorted(set(found), key=os.path.basename)


def build_ref():
    names, found = ref_logs()
    recs = []
    for p in found:
        recs += press_records(load(p))
    ref = dict(source="walk61 good-day logs 11-17..11-21 (compare.py GROUPS['walk61']) present on this MacBook",
               logs=[os.path.relpath(p, SIM) for p in found], missing=sorted(set(names) - {os.path.basename(p) for p in found}),
               medians=medians(recs), built=time.strftime("%Y-%m-%d %H:%M"))
    with open(REF, "w") as f:
        json.dump(ref, f, indent=1)
        f.write("\n")
    return ref


# ---------------- main ----------------
def main(argv=None):
    t_start = T_PROC if argv is None else time.time()
    ap =argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("cmd", choices=["presses", "falls", "bursts", "joints", "compare", "skills", "build-ref"])
    ap.add_argument("logs", nargs="*")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--at")
    ap.add_argument("--span", type=float, default=1.0, help="joints: seconds each side of --at")
    ap.add_argument("--joints", default=",".join(DEFAULT_JOINTS))
    ap.add_argument("--ref", choices=["walk61", "none"], default="none")
    ap.add_argument("--stride", type=int, default=1, help="falls: print every Nth tick row")
    a = ap.parse_args(argv)
    res = {}
    cached = []
    if a.cmd == "build-ref":
        res = build_ref()
        if not a.json:
            print(f"walk61 reference from {len(res['logs'])} logs: {res['logs']}; missing {len(res['missing'])}: {res['missing']}")
            print_medians(res["medians"], "walk61")
    elif a.cmd == "compare":
        if len(a.logs) != 2:
            ap.error("compare takes LOG_A LOG_B")
        cols = {}
        for p in a.logs:
            d = load(p); cached.append(d["cached"])
            cols[os.path.basename(p)] = medians(press_records(d))
        if a.ref == "walk61":
            if os.path.exists(REF):
                rf = json.load(open(REF))
                cols[f"walk61 ref ({len(rf['logs'])} of {len(rf['logs']) + len(rf['missing'])} logs)"] = rf["medians"]
            else:
                print("no walk61_ref.json: run build-ref", file=sys.stderr)
        res = cols
        if not a.json:
            labs = list(cols)
            for i, lab in enumerate(labs):
                print(f"[{'ABR'[i]}] {lab}")
            for grp in ("forward", "back", "turn", "mixed"):
                if not any(grp in cols[l] for l in labs):
                    continue
                print(f"{grp}: n " + " / ".join(str(cols[l].get(grp, {}).get("n", 0)) for l in labs))
                for wn in WINDOWS:
                    for mk in METRICS:
                        key = f"{wn}.{mk}"
                        vals = [cols[l].get(grp, {}).get(key) for l in labs]
                        if all(v is None for v in vals):
                            continue
                        print(f"    {key:24s} " + " / ".join(fmt(v) for v in vals))
    else:
        if not a.logs:
            ap.error("give at least one log")
        for p in a.logs:
            d = load(p); cached.append(d["cached"])
            if a.cmd == "presses":
                res[p] = dict(presses=press_records(d))
                res[p]["medians"] = medians(res[p]["presses"])
                if not a.json:
                    print_presses(p, res[p]["presses"])
            elif a.cmd == "falls":
                res[p] = fall_list(d)
                if not a.json:
                    print_falls(p, res[p], max(1, a.stride))
            elif a.cmd == "bursts":
                res[p] = burst_list(d)
                if not a.json:
                    print_bursts(p, res[p])
            elif a.cmd == "skills":
                res[p] = skills(d)
                if not a.json:
                    print_skills(p, res[p])
            elif a.cmd == "joints":
                if a.at is None:
                    ap.error("joints needs --at")
                names = [ALIAS.get(n.strip().lower(), n.strip()) for n in a.joints.split(",") if n.strip()]
                bad = [n for n in names if n not in NAMES]
                if bad:
                    ap.error(f"unknown joints {bad}; names: {NAMES}")
                res[p] = joints(d, parse_time(a.at, d), a.span, names)
                if not a.json:
                    print_joints(p, res[p])
    wall = time.time() - t_start
    if a.json:
        json.dump(res, sys.stdout, default=float)
        print()
        print(f"wall {wall:.2f} s (cache {'hit' if cached and all(cached) else 'miss'})", file=sys.stderr)
    else:
        print(f"wall {wall:.2f} s (cache {'hit' if cached and all(cached) else 'miss' if cached else 'n/a'})")
    return res


if __name__ == "__main__":
    main()
