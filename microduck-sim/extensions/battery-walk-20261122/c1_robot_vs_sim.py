"""C1 policy (bw-c1-s1) on the robot against the fitted-cell sim of the same policy, metric by metric.

Robot: copies the brain log off the A7Z into c1-robot/ (never parses on the A7Z): the first fetch takes the last
~60000 lines (byte range from the end, same content as `tail -n 60000`), later fetches append only the new bytes, so a
poll moves a few MB instead of the whole slice. --robot LOG skips the copy and reads a local log (for walk61 tests).
Sim: repro_cand_fit/<tag>/{stand,walk}_s<seed>.jsonl + .out (repro_cand_fit.sh, fitted cell); synced from the Mac
mini when missing here. Default sim tag c1s1 = the bw-c1-s1 final save in the walk61 slot with stand61 unchanged,
the layout deployed on the robot (/home/radxa/policies/bw-c1-s1: walk61 1e259683, stand61 15692687).
Reference: walk61 (deployed set) on the robot today (robot-logs-20261122, --ref) and in the same sim cell (tag
deployed).

Segments (robot): walk-mode ticks with torque and a valid IMU, split at a tick gap > 0.1 s, a hand hold (hold.s < 1
or hold.e > 0), a command change, and a fall. Class "stand" = zero command (balance stand), "walk" = vx > 0 with vy
and vtheta 0 (straight walk); turns are skipped. Each stand segment carries the policy that ran (stand61 before the
first step, walk61 at zero command after walking). Fall = first tick with tilt > 30 deg; the segment ends there. A segment that ends on a mode exit, hold,
stale IMU or gap (the brain's fall reaction leaves walk mode before 30 deg) and tilts past 30 deg within 2.5 s also
counts as a fall. Segments shorter than 40 ticks are dropped.
Sim: stand = every walk-mode tick of stand_s*.jsonl (stand61, vx 0); walk = t in [1, 26) of walk_s*.jsonl; both cut
at tilt > 30 deg; fall time/direction from brain_sim_check's final JSON line.

Metrics per segment (q, dq in servo ID order: 0-4 R ankle, knee, hip_pitch, hip_roll, hip_yaw; 5-9 left; action in
policy order):
  jumps_s     ticks whose action changes by > 0.5 rad on any joint, per second of segment time
  pitch/roll  deg from the body gravity vector, atan2(gb_x, -gb_z) and atan2(gb_y, -gb_z): mean and sd
  hp_sd/hr_sd hip_pitch (IDs 7, 2) and hip_roll (8, 3) position sd, rad, [left, right]
  dg_sd       gyro_body (the policy's gyro input) tick-to-tick diff sd, sqrt(mean over axes of var), rad/s; also x/y/z
  leg_rms     rms leg joint speed (dq, 10 leg joints), rad/s;  g_ratio = dg_sd / leg_rms
  dqfd_sd     sd of reported dq minus (q - q_prev) / dt over consecutive fresh ticks, leg joints, rad/s
  drop        share of ticks without a fresh servo read (fresh false)
Summary per class: robot = median over segments (tick-weighted would favour one long stand), sim = median over the
10 seeds; flag DIFF when |robot - sim| > 30 % of |sim| (angle means: > max(30 %, 1 deg); jumps: floor 0.5/s).
Usage:
  python3 c1_robot_vs_sim.py                         fetch the robot log, compare
  python3 c1_robot_vs_sim.py --wait 40 --every 180   fetch every 3 min until >= 3 stand segments of >= 10 s and
                                                     >= 3 straight walks (or 40 min), then compare
  python3 c1_robot_vs_sim.py --set c1s1b                     the bw-c1-s1b set (C1 save in both slots)
  python3 c1_robot_vs_sim.py --robot robot-logs-20261122/duck_wired_log_app1122-184800.jsonl --sim-tag deployed
"""
import argparse
import glob
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

W = os.path.dirname(os.path.abspath(__file__))
MINI_W = "code/robotics/microduck-sim/extensions/battery-walk-20261122"   # relative to the Mac mini home
A7Z_LOG = "/home/radxa/duck-logs/duck_wired_log_c1s1-1122.jsonl"
SLICE_LINES = 60000
SLICE_BYTES = 110_000_000          # ~60000 lines at 1.6-1.8 kB per line
FALL_DEG = 30.0
REF_LOGS = ["robot-logs-20261122/duck_wired_log_app1122-184800.jsonl",
            "robot-logs-20261122/duck_wired_log_app1122-192008.jsonl"]
HIP_P, HIP_R = (7, 2), (8, 3)
NEED_STAND, NEED_STAND_S, NEED_WALK = 3, 10.0, 3
LOOKAHEAD_S = 2.5


# ---------------------------------------------------------------- robot log copy (only tail/stat run on the A7Z)
def a7z_log(set_name):
    return f"/home/radxa/duck-logs/duck_wired_log_{set_name}-1122.jsonl"


def ssh(cmd, out=None):
    return subprocess.run(["ssh", "-o", "ConnectTimeout=10", "a7z", cmd], stdout=out or subprocess.PIPE,
                          stderr=subprocess.PIPE, timeout=300, check=True)


def fetch(local, A7Z_LOG=A7Z_LOG):
    """Append the new bytes of the A7Z log to `local` (full lines only); state in local + '.offset'."""
    os.makedirs(os.path.dirname(local), exist_ok=True)
    off_p = local + ".offset"
    size = int(ssh(f"stat -c %s {A7Z_LOG}").stdout.split()[0])
    off = int(open(off_p).read()) if os.path.exists(off_p) and os.path.exists(local) else None
    t0 = time.time()
    if off is None:
        start = max(0, size - SLICE_BYTES)
        data = ssh(f"nice -n 19 tail -c +{start + 1} {A7Z_LOG} | head -c {size - start}").stdout
        if start:
            data = data[data.find(b"\n") + 1:]
        lines = data.split(b"\n")
        keep = b"\n".join(lines[-(SLICE_LINES + 1):]) if len(lines) > SLICE_LINES + 1 else data
        cut = keep.rfind(b"\n") + 1
        with open(local, "wb") as f:
            f.write(keep[:cut])
        new_off = size - (len(data) - (data.rfind(b"\n") + 1))
    else:
        if size <= off:
            return 0, time.time() - t0
        data = ssh(f"nice -n 19 tail -c +{off + 1} {A7Z_LOG} | head -c {size - off}").stdout
        cut = data.rfind(b"\n") + 1
        with open(local, "ab") as f:
            f.write(data[:cut])
        new_off = off + cut
    with open(off_p, "w") as f:
        f.write(str(new_off))
    return len(data), time.time() - t0


# ---------------------------------------------------------------- shared metric code (traj_cmp.py, logstats.py)
def angles(S):
    gb = np.array([r["gb"] for r in S], float)
    return np.degrees(np.arctan2(gb[:, 0], -gb[:, 2])), np.degrees(np.arctan2(gb[:, 1], -gb[:, 2]))


def fall_dir(p, ro):
    if abs(p) >= abs(ro):
        return "forward" if p > 0 else "backward"
    return "left" if ro > 0 else "right"


def metrics(S):
    t = np.array([r["t"] for r in S], float)
    dur = float(t[-1] - t[0]) + 0.02
    P, Ro = angles(S)
    d = dict(n=len(S), dur=round(dur, 2),
             pitch_mean=float(P.mean()), pitch_sd=float(P.std()), roll_mean=float(Ro.mean()), roll_sd=float(Ro.std()))
    A = [r["action"] for r in S if r.get("action") is not None]
    d["jumps_s"] = float((np.abs(np.diff(np.array(A, float), axis=0)).max(axis=1) > 0.5).sum() / dur) if len(A) > 1 else None
    q = np.array([r["q"][:10] for r in S], float)
    dq = np.array([r["dq"][:10] for r in S], float)
    d["hp_sd"] = [float(q[:, HIP_P[0]].std()), float(q[:, HIP_P[1]].std())]
    d["hr_sd"] = [float(q[:, HIP_R[0]].std()), float(q[:, HIP_R[1]].std())]
    dt = np.diff(t)
    seg = dt < 0.08
    g = np.array([r.get("gyro_body") or [0, 0, 0] for r in S], float)
    ax = np.diff(g, axis=0)[seg].std(0) if seg.sum() > 5 else np.full(3, np.nan)
    d["dg_xyz"] = [float(x) for x in ax]
    d["dg_sd"] = float(np.sqrt(np.mean(ax ** 2)))
    d["leg_rms"] = float(np.sqrt(np.mean(dq ** 2)))
    d["g_ratio"] = d["dg_sd"] / d["leg_rms"] if d["leg_rms"] > 1e-6 else None
    fresh = np.array([bool(r.get("fresh")) for r in S])
    ok = seg & fresh[1:] & fresh[:-1]
    if ok.sum() > 5:
        fd = np.diff(q, axis=0)[ok] / dt[ok][:, None]
        d["dqfd_sd"] = float((dq[1:][ok] - fd).std())
    else:
        d["dqfd_sd"] = None
    d["drop"] = float(1.0 - fresh.mean())
    loop = [r.get("loop_ms") for r in S if r.get("loop_ms")]
    d["tick_ms"] = float(np.median(dt) * 1e3) if len(dt) else None
    d["loop_p95"] = float(np.percentile(loop, 95)) if loop else None
    return d


# ---------------------------------------------------------------- robot segmentation
def robot_rows(path):
    """Every row with a time; non-walk rows break segments and serve the fall look-ahead."""
    with open(path, "rb") as f:
        for raw in f:
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            if r.get("t") is not None:
                yield r


def cls(r):
    c = r.get("cmd") or {}
    vx, vy, vt = c.get("vx") or 0, c.get("vy") or 0, c.get("vtheta") or 0
    if not (vx or vy or vt):
        return "stand"
    if vx > 0 and not vy and not vt:
        return "walk"
    if not vx and not vy and vt:
        return "turn"           # turn in place (gapcheck.py); by_class and counts here leave it out
    return None


MIN_ROWS, MIN_FALL_ROWS = 40, 10    # a segment is kept from 40 ticks (0.8 s); one that ends in a fall from 10 (0.2 s)
# Attempts (Shawn 2026-11-22: he presses the walk key on and off, so one walk that ends in a fall is several command
# segments, and the early ones ended upright and were counted as successes). REST_S: zero-command gaps between presses
# on the robot logs are 0.0-4.8 s (11-04..11-22, 650 mAh and 3000 mAh), then 6.6 s (C1 20:39:56 -> 20:40:03, one
# attempt that fell 5.6 s after its last press) and 10.4 s and longer (650 mAh, separate attempts): REST_S 8 s.
REST_S, STAND_MIN_S, START_TILT_DEG, RESTART_GAP_S = 8.0, 2.0, 15.0, 0.5


def attempts(path):
    """Attempts in one robot log, found tick by tick; IMU tilt alone decides a fall.
    walk:  from the first nonzero command with the trunk upright (tilt <= START_TILT_DEG) through zero-command gaps
           shorter than REST_S; "passed" when the robot rests upright at zero command for REST_S after its last press,
           "fell" on a tilt onset past FALL_DEG (a fall in a break counts too), "stopped" when walk mode is left (or a
           hand holds it) for more than REST_S without a fall, "log end".
    stand: walk mode at zero command before any press (or after a passed walk), upright at the start; ends "held" at
           the first press or a long break when it lasted STAND_MIN_S without a fall, "fell", "short".
    A break (another mode, a hold on the head pads or unloaded feet, an IMU or torque dropout) shorter than REST_S does
    not end an attempt: pitch6 19:13:25 a hand held the stand for 4.1 s and it fell 0.6 s after the release. A log gap
    over RESTART_GAP_S (brain restart) ends it."""
    out, cur, brk, last_t, prev_tilt = [], None, None, None, 0.0

    def finish(outcome, t_end, fall=None):
        nonlocal cur, brk
        a = cur
        if a["kind"] == "walk" and a["held"] and outcome in ("passed", "stopped", "log end"):
            outcome = "caught"     # a hand on the head pads or the feet lifted mid-walk: Shawn caught it
        a.update(outcome=outcome, t1=t_end, dur=round(t_end - a["t0"], 2), fall=fall,
                 policy=max(a["pol"], key=a["pol"].get) if a["pol"] else None)
        out.append(a)
        cur = brk = None

    def stand_outcome(t_end):
        return "held" if t_end - cur["t0"] >= STAND_MIN_S else "short"

    def start(kind, t):
        nonlocal cur
        cur = dict(kind=kind, t0=t, last_press=t if kind == "walk" else None, presses=int(kind == "walk"), pol={},
                   held=False,
                   max_tilt=0.0)

    for r in robot_rows(path):
        t, gb = r["t"], r.get("gb")
        tilt = p = ro = None
        if gb:
            p, ro = math.degrees(math.atan2(gb[0], -gb[2])), math.degrees(math.atan2(gb[1], -gb[2]))
            tilt = math.hypot(p, ro)
        live = gb and r.get("torque") and r.get("mode") not in ("monitor", "off")
        onset = live and tilt > FALL_DEG >= prev_tilt
        if live:
            prev_tilt = tilt
        gap = last_t is not None and t - last_t > RESTART_GAP_S
        last_t = t
        if cur is not None and gap:
            finish("stopped" if cur["kind"] == "walk" else stand_outcome(brk["t"] if brk else t), brk["t"] if brk else t)
        if cur is not None and onset:
            if brk is not None and brk["why"] not in ("mode stand", "imu/torque"):
                # tilting in a hand is being carried or caught, not a fall: a walk was caught, a stand that lasted
                # STAND_MIN_S before the hand came was picked up (650 mAh 11-06: 98-130 s stands ended this way).
                # A fall after the remote started another behaviour (groundpick, sit, kick) is that behaviour's.
                # A fall in Fixed stand or an IMU/torque dropout right after the attempt stays the attempt's.
                if brk["why"] == "hold":
                    cur["held"] = True
                finish(("caught" if brk["why"] == "hold" else "stopped") if cur["kind"] == "walk"
                       else stand_outcome(brk["t"]), brk["t"])
            else:
                finish("fell", t, fall=dict(t=round(t - cur["t0"], 2), dir=fall_dir(p, ro), in_break=brk is not None))
            continue
        h = r.get("hold") or {}
        held = h.get("s", 1.0) < 1.0 or bool(h.get("e", 0))
        walk = r.get("mode") == "walk" and r.get("torque") and r.get("imu_valid") and gb
        if cur is not None and (not walk or held):
            if brk is None:
                brk = dict(t=t, why="hold" if held and walk else "imu/torque" if r.get("mode") == "walk"
                           else f"mode {r.get('mode')}")
            cur["held"] |= held
            if t - brk["t"] > max(REST_S, LOOKAHEAD_S):
                finish("stopped" if cur["kind"] == "walk" else stand_outcome(brk["t"]), brk["t"])
            continue
        if not walk or held:
            continue
        brk = None                 # a short hold or pad touch ends nothing: a fall after the hand lets go counts
                                   # (pitch6 19:13:29); pats on the head pads happen in free 650 mAh stands
        c = r.get("cmd") or {}
        nz = bool((c.get("vx") or 0) or (c.get("vy") or 0) or (c.get("vtheta") or 0))
        if cur is not None:
            cur["max_tilt"] = max(cur["max_tilt"], tilt)
            if r.get("policy"):
                cur["pol"][r["policy"]] = cur["pol"].get(r["policy"], 0) + 1
        if nz:
            if cur is not None and cur["kind"] == "stand":
                finish(stand_outcome(t), t)
            if cur is None and tilt <= START_TILT_DEG:
                start("walk", t)
            if cur is not None:
                if cur["last_press"] is None or t - cur["last_press"] > 0.1:
                    cur["presses"] += 1
                cur["last_press"] = t
        else:
            if cur is not None and cur["kind"] == "walk" and t - cur["last_press"] >= REST_S:
                finish("passed", t)
            if cur is None and tilt <= START_TILT_DEG:
                start("stand", t)
    if cur is not None:
        finish("log end" if cur["kind"] == "walk" else stand_outcome(last_t), last_t)
    return out


def _end_reason(r, gap):
    if r is None:
        return "log end"
    h = r.get("hold") or {}
    if gap:
        return "gap"
    if r.get("mode") != "walk":
        return f"mode {r.get('mode')}"
    if h.get("s", 1.0) < 1.0 or h.get("e", 0):
        return "hold"          # the hold estimator took authority: a hand on the head pads or the feet unloaded
    if not (r.get("torque") and r.get("imu_valid") and r.get("gb")):
        return "imu/torque"
    return "command"


def robot_segments(path, keep_rows=False):
    """Walk-mode segments with one command. Falls are found tick by tick (2026-11-22: the old 40-tick floor dropped a
    0.8 s walk tap whose stop fell 0.08 s later, app1122-184800 18:49:59, and a 0.6 s fragment that fell after a hand
    let go, pitch6 19:13:30): every tilt onset past FALL_DEG outside monitor mode goes to the segment that holds it,
    else to the last segment that ended at most LOOKAHEAD_S before it. A segment that ends in a fall is kept from
    MIN_FALL_ROWS ticks, others from MIN_ROWS. Each segment carries why it ended (end: hold, mode ..., command, gap)."""
    segs, cur, key, last_t, fallen = [], [], None, None, None
    onsets, prev_tilt = [], 0.0

    def close(fall=None, why="command"):
        nonlocal cur
        if len(cur) >= MIN_FALL_ROWS:
            segs.append(dict(cls=key[0], cmd=key[1], rows=cur, fall=fall, end="fall" if fall else why))
        cur = []

    for r in robot_rows(path):
        h = r.get("hold") or {}
        if r.get("gb") and r.get("torque") and r.get("mode") not in ("monitor", "off"):
            gb = r["gb"]
            p_, r_ = math.degrees(math.atan2(gb[0], -gb[2])), math.degrees(math.atan2(gb[1], -gb[2]))
            a_ = math.hypot(p_, r_)
            if a_ > FALL_DEG >= prev_tilt:
                # only walk mode and Fixed stand, not in a hand: a tilt while carried, or in a groundpick, sit or
                # kick the remote started, is not this segment's fall (650 mAh 11-06 15:54, 11-17 19:25)
                if r.get("mode") in ("walk", "stand") and h.get("s", 1.0) >= 1.0 and not h.get("e", 0):
                    onsets.append((r["t"], fall_dir(p_, r_)))
            prev_tilt = a_
        good = r.get("mode") == "walk" and r.get("torque") and r.get("imu_valid") and r.get("gb") and r.get("q") \
            and r.get("dq") and h.get("s", 1.0) >= 1.0 and not h.get("e", 0)
        k = cls(r) if good else None
        c = r.get("cmd") or {}
        kk = (k, (c.get("vx") or 0, c.get("vy") or 0, c.get("vtheta") or 0))
        gap = last_t is not None and r["t"] - last_t > 0.1
        last_t = r["t"]
        if fallen is not None:
            if kk == fallen and not gap:
                continue          # lying after a fall: wait for a new command or a gap
            fallen = None
        if k is None or kk != key or gap:
            close(why=_end_reason(r, gap))
            key = kk
        if k is None:
            continue
        gb = r["gb"]
        p, ro = math.degrees(math.atan2(gb[0], -gb[2])), math.degrees(math.atan2(gb[1], -gb[2]))
        if math.hypot(p, ro) > FALL_DEG:
            if cur:
                fall = dict(t=round(r["t"] - cur[0]["t"], 2), dir=fall_dir(p, ro))
                close(fall)
            fallen, key = kk, None
            continue
        cur.append(r)
    close(why="log end")
    # tick-by-tick falls: an onset inside no kept segment goes to the last one that ended within LOOKAHEAD_S before it
    for t, d in onsets:
        if any(s["rows"][0]["t"] <= t <= s["rows"][-1]["t"] + 0.05 for s in segs if s["fall"]):
            continue
        before = [s for s in segs if s["rows"][-1]["t"] <= t]
        if before and before[-1]["fall"] is None and t - before[-1]["rows"][-1]["t"] <= LOOKAHEAD_S:
            s = before[-1]
            s["fall"] = dict(t=round(t - s["rows"][0]["t"], 2), dir=d, after_exit=round(t - s["rows"][-1]["t"], 2))
    segs = [s for s in segs if len(s["rows"]) >= MIN_ROWS or s["fall"]]
    out = []
    for s in segs:
        pol = [r.get("policy") for r in s["rows"] if r.get("policy")]
        if not pol:
            continue            # walk mode with no policy tick (lying after a fall, IMU frozen)
        m = metrics(s["rows"])
        m.update(cls=s["cls"], cmd=s["cmd"], fall=s["fall"], policy=max(set(pol), key=pol.count),
                 t0=s["rows"][0]["t"], end=s["end"])
        if keep_rows:
            m["rows"] = s["rows"]
        out.append(m)
    return out


# ---------------------------------------------------------------- sim runs
def sim_runs(d):
    res = {"stand": [], "walk": []}
    for kind in res:
        for p in sorted(glob.glob(f"{d}/{kind}_s*.jsonl"), key=lambda s: int(s.rsplit("_s", 1)[1].split(".")[0])):
            T = [json.loads(l) for l in open(p) if l.startswith("{")]
            T = [r for r in T if r.get("mode") == "walk" and r.get("gb") and r.get("q")]
            if kind == "walk":
                T = [r for r in T if 1.0 <= r["t"] < 26.0]
            if len(T) < 10:
                continue
            P, Ro = angles(T)
            k = np.nonzero(np.hypot(P, Ro) > FALL_DEG)[0]
            T = T[:int(k[0])] if len(k) else T
            fin = None
            op = p[:-6] + ".out"
            if os.path.exists(op):
                for line in reversed(open(op).read().splitlines()):
                    if line.startswith("{"):
                        try:
                            fin = json.loads(line)
                            break
                        except ValueError:
                            pass
            m = metrics(T)
            fa = (fin or {}).get("fell_at")
            m["fall"] = dict(t=round(fa - (1.0 if kind == "walk" else 0.0), 2), dir=fin.get("fall_dir")) if fa is not None else None
            m["policy"] = "stand" if kind == "stand" else "walk"
            res[kind].append(m)
    return res


def ensure_sim(tag):
    d = os.path.join(W, "repro_cand_fit", tag)
    if not glob.glob(f"{d}/walk_s*.jsonl"):
        os.makedirs(d, exist_ok=True)
        r = subprocess.run(["rsync", "-a", f"mac-mini:{MINI_W}/repro_cand_fit/{tag}/", d + "/"],
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if r.returncode or not glob.glob(f"{d}/walk_s*.jsonl"):
            sys.exit(f"no sim tick logs for {tag} here or on the Mac mini: run on the Mac mini\n  nohup zsh "
                     f"repro_cand_fit.sh --models <set> --tag {tag} < /dev/null > /dev/null 2>&1 &")
    return d


# ---------------------------------------------------------------- summary
SCAL = ["jumps_s", "pitch_mean", "pitch_sd", "roll_mean", "roll_sd", "hp_sd", "hr_sd", "dg_sd", "leg_rms", "g_ratio",
        "dqfd_sd", "drop"]


def med(ms, k):
    v = [m[k] for m in ms if m.get(k) is not None]
    if not v:
        return None
    if isinstance(v[0], list):
        a = np.array(v, float)
        return [float(np.nanmedian(a[:, i])) for i in range(a.shape[1])]
    return float(np.nanmedian(v))


def falls(ms):
    f = [m["fall"] for m in ms if m.get("fall")]
    dirs = {}
    for x in f:
        dirs[x["dir"]] = dirs.get(x["dir"], 0) + 1
    ts = [x["t"] for x in f]
    return f"{len(f)}/{len(ms)}" + (f" {dirs} med {np.median(ts):.1f}s" if f else "")


def fmt(v):
    if v is None:
        return "-"
    if isinstance(v, list):
        return "/".join(f"{x:.3f}" if abs(x) < 10 else f"{x:.1f}" for x in v)
    return f"{v:.3f}" if abs(v) < 10 else f"{v:.1f}"


def diff_flag(k, r, s):
    if r is None or s is None:
        return ""
    rs, ss = (np.array(r, float), np.array(s, float))
    if k in ("pitch_mean", "roll_mean"):
        tol = np.maximum(0.3 * np.abs(ss), 1.0)
    elif k == "jumps_s":
        tol = np.maximum(0.3 * np.abs(ss), 0.5)
    elif k == "drop":
        tol = np.maximum(0.3 * np.abs(ss), 0.005)
    else:
        tol = 0.3 * np.abs(ss) + 1e-9
    bad = np.abs(rs - ss) > tol
    if not np.any(bad):
        return "match"
    rel = (rs - ss) / np.where(np.abs(ss) > 1e-9, np.abs(ss), 1e-9)
    return "DIFF " + "/".join(f"{x:+.0%}" for x in np.atleast_1d(rel))


def seg_line(m):
    f = (f" FALL {m['fall']['dir']} at {m['fall']['t']}s" + (f" ({m['fall']['after_exit']}s after leaving the segment)"
         if m['fall'].get('after_exit') is not None else "")) if m.get("fall") else ""
    return (f"  {m['cls']:5s} {m['policy'] or '-':5s} cmd {m['cmd']} dur {m['dur']:5.1f}s{f} | jumps/s {fmt(m['jumps_s'])} "
            f"pitch {m['pitch_mean']:.1f}+-{m['pitch_sd']:.1f} roll {m['roll_mean']:.1f}+-{m['roll_sd']:.1f} hp_sd {fmt(m['hp_sd'])} "
            f"hr_sd {fmt(m['hr_sd'])} dg {fmt(m['dg_sd'])} leg {fmt(m['leg_rms'])} ratio {fmt(m['g_ratio'])} "
            f"dqfd {fmt(m['dqfd_sd'])} drop {fmt(m['drop'])} tick {fmt(m['tick_ms'])}ms")


def summary(cols, title):
    """cols: list of (name, {class: [metrics]}); the first two are compared."""
    print(f"\n== {title}")
    for c, lab in (("stand", "balance stand (zero command, stand61)"), ("walk", "straight walk")):
        print(f"-- {lab}: columns " + " | ".join(n for n, _ in cols) + " | robot vs sim")
        print(f"   {'segments/runs':12s} " + " | ".join(str(len(d.get(c, []))) for _, d in cols))
        print(f"   {'falls':12s} " + " | ".join(falls(d.get(c, [])) for _, d in cols))
        for k in SCAL:
            vals = [med(d.get(c, []), k) for _, d in cols]
            print(f"   {k:12s} " + " | ".join(fmt(v) for v in vals) + f" | {diff_flag(k, vals[0], vals[1])}")
        vals = [med(d.get(c, []), "dg_xyz") for _, d in cols]
        print(f"   {'dg_xyz':12s} " + " | ".join(fmt(v) for v in vals) + f" | {diff_flag('dg_xyz', vals[0], vals[1])}")


def by_class(segs, stand_policy="stand", min_stand=0.0):
    return {"stand": [m for m in segs if m["cls"] == "stand" and m["policy"] == stand_policy and m["dur"] >= min_stand],
            "walk": [m for m in segs if m["cls"] == "walk"]}


def counts(segs):
    st = [m for m in segs if m["cls"] == "stand" and m["dur"] >= NEED_STAND_S]
    wk = [m for m in segs if m["cls"] == "walk" and m["dur"] >= 1.0]
    return len(st), len(wk)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", help="local robot log instead of the A7Z copy")
    ap.add_argument("--set", default="c1s1", help="policy set: A7Z log duck_wired_log_<set>-1122.jsonl, local slice "
                    "c1-robot/duck_wired_log_<set>-1122.slice.jsonl, sim tag <set> (each overridable)")
    ap.add_argument("--log", help="A7Z log path (default from --set)")
    ap.add_argument("--local", help="local slice path (default from --set)")
    ap.add_argument("--sim-tag", help="sim tag (default --set)")
    ap.add_argument("--ref", nargs="*", default=REF_LOGS, help="walk61 robot logs (relative to this folder)")
    ap.add_argument("--ref-sim-tag", default="deployed")
    ap.add_argument("--wait", type=float, default=0, help="minutes to poll for enough segments before comparing")
    ap.add_argument("--every", type=float, default=180, help="poll period, s")
    ap.add_argument("--min-stand", type=float, default=2.0, help="shortest stand segment in the summary, s")
    a = ap.parse_args()
    a.log = a.log or a7z_log(a.set)
    a.local = a.local or os.path.join(W, "c1-robot", f"duck_wired_log_{a.set}-1122.slice.jsonl")
    a.sim_tag = a.sim_tag or a.set
    T0 = time.time()
    log = a.robot or a.local
    if not a.robot:
        deadline = time.time() + a.wait * 60
        while True:
            n, dt = fetch(a.local, a.log)
            segs = robot_segments(a.local)
            ns, nw = counts(segs)
            print(f"{time.strftime('%H:%M:%S')} fetched {n / 1e6:.1f} MB in {dt:.1f}s; stand segments >= {NEED_STAND_S:.0f}s: "
                  f"{ns}, straight walks: {nw}", flush=True)
            if (ns >= NEED_STAND and nw >= NEED_WALK) or time.time() + a.every > deadline:
                break
            time.sleep(a.every)
    segs = robot_segments(log)
    print(f"\n== robot segments: {os.path.basename(log)}")
    for m in segs:
        print(seg_line(m))
    ref = []
    for p in a.ref:
        pp = p if os.path.isabs(p) else os.path.join(W, p)
        if os.path.exists(pp) and os.path.abspath(pp) != os.path.abspath(log):
            ref += robot_segments(pp)
    sim = sim_runs(ensure_sim(a.sim_tag))
    rsim = sim_runs(ensure_sim(a.ref_sim_tag)) if a.ref_sim_tag else {}
    cols = [("robot " + a.sim_tag, by_class(segs, min_stand=a.min_stand)), ("sim " + a.sim_tag, sim)]
    if ref:
        cols.append(("robot walk61", by_class(ref, min_stand=a.min_stand)))
    if rsim:
        cols.append(("sim " + a.ref_sim_tag, rsim))
    summary(cols, f"medians (robot over segments, sim over seeds); fitted cell; flags compare the first two columns")
    zw = [m for m in segs if m["cls"] == "stand" and m["policy"] == "walk"]
    if zw:
        print(f"-- zero command on walk61 after walking (no sim run of this case): {len(zw)} segments, falls {falls(zw)}, "
              f"jumps/s {fmt(med(zw, 'jumps_s'))}, pitch_sd {fmt(med(zw, 'pitch_sd'))}, dg {fmt(med(zw, 'dg_sd'))}")
    print(f"\nelapsed {time.time() - T0:.1f}s")


if __name__ == "__main__":
    main()
