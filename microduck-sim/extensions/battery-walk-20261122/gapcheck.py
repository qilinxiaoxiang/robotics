"""MicroDuck sim-vs-robot gap check: is the fitted sim cell close enough to the robot to start the next training?

    python3 gapcheck.py                   the policy set the robot's brain runs now (A7Z ps), its log
    python3 gapcheck.py --set bw-c1-s1b   that set (A7Z ~/policies/<name>; walk61 / deployed = runtime-overlay models);
                                          log: the running brain's if it runs the set, else the newest A7Z
                                          duck_wired_log_<compact name>-*.jsonl (bw-c1-s1b -> c1s1b), or --log
    python3 gapcheck.py --set NAME --sim-only        fill the sim cache only
    python3 gapcheck.py --local-log FILE --set NAME  a robot log already on this Mac

Stages (wall time of each printed and appended to gapcheck-runs.jsonl):
 1 robot  A7Z ps args (--models, --log), sha256 of walk61/stand61, the robot's zero offsets and yaw trim file; the
          log is copied by byte range into c1-robot/<log>.slice.jsonl (c1_robot_vs_sim.fetch: only stat and tail run
          on the A7Z, later runs append new bytes) and split into segments (c1_robot_vs_sim.robot_segments): stand
          (zero command, stand61, >= 2 s), walk (vx 0.25 straight, >= 0.8 s), turnL / turnR (turn in place at
          +-0.5 rad/s), and stand mode (the open-loop stand pose the robot starts in, upright and unheld).
 2 sim    cache key = set (walk61 + stand61 sha256) + condition hash (sha256 over every local module jitter_sim.py
          imports, found by an import scan, plus the model pointer, mass manifest, MJCF files, repro_cand_fit.sh and the
          run schedule), hashed on the Mac mini, the machine that runs the sims. Cache = repro_cand_fit/gc-<key>/ (tick
          logs, gitignored) with cache.json. Miss: the set's two onnx files go to the Mac mini and repro_cand_fit.sh runs
          there detached (fitted cell: 10 seeds stand 15 s, 10 walk 15 s, 3 turnL, 3 turnR, 3 stand mode; 4 sims at once), polled
          until DONE, tick logs copied back. A Mac mini file that differs from this Mac is named (stale mirror).
 3 score  robot value = median over segments, sim = median over seeds, the sim window cut to the robot's median
          segment length (robot walks are 1.5-2 s app taps; a 25 s sim average would mix in steady state).

Tolerance: PASS when |robot - sim| <= max(30 % of |sim|, floor). 30 % is the segment-to-segment spread of the
robot's own medians for one policy on one night (jumps/s, pitch sd, gyro ratio; c1_robot_vs_sim.py tables). Floors
for numbers near zero: angle means 1.5 deg (the brain's IMU pitch trim was never measured independently and the cell's
IMU pitch was fit in 1 deg steps), angle sd 0.5 deg, jumps 1.0/s, yaw over 2 s 8 deg (sim seed spread at 2 s is about
13 deg), turn rate 5 deg/s, gyro/leg ratio 0.03 (robot range 0.32-0.46 over 11-02..11-22), dq spread 0.05 rad/s,
read drops 1 point, fall time 0.5 s. Falls: per robot segment, the sim's chance of falling within that segment's
length (for a robot fall: within its fall time plus the fall-time tolerance), summed over segments = expected falls;
PASS when |robot falls - expected| <= max(1, 30 % of segments) (binomial sd <= 1.1 for 5 segments).
Conditions: robot walking supply median inside the cell's supply range (repro_cand_fit.sh VOLT_RANGE, each seed draws
its volts from it; 0.3 V margin); robot yaw trim at walk start within
0.05 rad/s of the sim's 0 (2.9 deg/s, 6 deg over 2 s, under the yaw floor); robot zero offsets equal to the cell's.
"gap small enough: yes" needs every check to pass and >= 2 robot stand and >= 2 robot walk segments.

Stand steadiness (Shawn 2026-11-22: a stand that struggles is not a stand, however long it stays up). Per stand
segment: action jumps/s, leg joint rms speed, peak-to-peak (2-98 %) of hip pitch, hip roll, ankle and knee (worse
leg), trunk pitch/roll sd, sway frequency (peak of the pitch+roll spectrum, 0.3-15 Hz), time to settle (start of the
first 1 s window where actions and joints are still) and the share of 1 s windows that are still. "stand steady"
thresholds come from walk61/stand61 on the 650 mAh pack (11-04..11-17, steady on the robot) against tonight's
stands; see STEADY below and stand_reference.json (stand_reference.py). Only balance stands are scored (stand61 on,
trunk upright, IMU advancing: stand_label); one that falls in or just after the segment, or that is flagged possibly
supported, is not steady. The logs cannot tell a stand propped on furniture from a free one.

Known limits: the venv's patched bam package and the meshes are not in the condition hash; the cell starts walk mode
from the stand pose (--stand-s 0), the stand-mode lead-in is scored in its own column.
"""
import argparse
import ast
import glob
import hashlib
import json
import math
import os
import posixpath
import shlex
import subprocess
import sys
import time

import numpy as np

W = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, W)
import c1_robot_vs_sim as C  # noqa: E402
import c1_walk_yaw as Y  # noqa: E402

ROB = os.path.normpath(os.path.join(W, "..", "..", ".."))
MSIM = os.path.join(ROB, "microduck-sim")
MAC = os.path.join(MSIM, "guide", "firmware", "mac")
WHOLE = os.path.join(MSIM, "hardware-design-20260912", "whole-robot-20260912")
RL = os.path.join(MSIM, "microduck_rl")
MINI_W = "code/robotics/microduck-sim/extensions/battery-walk-20261122"   # relative to the Mac mini home
A7Z_DEFAULT_MODELS = "/home/radxa/rt/microduck-sim/hardware-design-20260912/whole-robot-20260912/runtime-overlay/models"
KINDS = "stand walk turnl turnr standmode"
SEEDS = "0 1 2 3 4 5 6 7 8 9"
SHORT_SEEDS = "0 1 2"
TURN_VT = 0.5
WALK_S = 15         # robot walks are 1.5-2 s app taps and at most about 13 s (walk61, 11-22); 15 s cuts a cache miss by a fifth
WALK_VX = 0.25
# kind: (window start s, window length s, tick mode)
SIMK = {"stand": (0.0, 15.0, "walk"), "walk": (1.0, float(WALK_S), "walk"), "turnl": (1.0, 10.0, "walk"),
        "turnr": (1.0, 10.0, "walk"), "standmode": (0.0, 6.0, "stand")}
COLS = [("stand", "stand61 0cmd"), ("walk", "walk 0.25"), ("turnl", "turnL 0.5"), ("turnr", "turnR 0.5"),
        ("standmode", "standmode")]
ROWS = {"stand": ["falls", "t_fall", "pitch_mean", "pitch_sd", "roll_mean", "roll_sd", "jumps_s", "g_ratio", "dqfd_sd",
                  "drop", "leg_rms", "still_frac", "settle_s"],
        "walk": ["falls", "t_fall", "pitch_mean", "pitch_sd", "roll_mean", "roll_sd", "jumps_s", "yaw2s", "g_ratio",
                 "dqfd_sd", "drop"],
        "turnl": ["falls", "t_fall", "pitch_mean", "pitch_sd", "roll_mean", "roll_sd", "jumps_s", "yaw_rate"],
        "turnr": ["falls", "t_fall", "pitch_mean", "pitch_sd", "roll_mean", "roll_sd", "jumps_s", "yaw_rate"],
        "standmode": ["falls", "t_fall", "pitch_mean", "pitch_sd", "roll_mean", "roll_sd"]}
ORDER = ["falls", "t_fall", "pitch_mean", "pitch_sd", "roll_mean", "roll_sd", "jumps_s", "yaw2s", "yaw_rate", "g_ratio",
         "dqfd_sd", "drop", "leg_rms", "still_frac", "settle_s"]
TOL = {"pitch_mean": (0.3, 1.5), "roll_mean": (0.3, 1.5), "pitch_sd": (0.3, 0.5), "roll_sd": (0.3, 0.5),
       "jumps_s": (0.3, 1.0), "yaw2s": (0.3, 8.0), "yaw_rate": (0.3, 5.0), "g_ratio": (0.3, 0.03),
       "dqfd_sd": (0.3, 0.05), "drop": (0.3, 0.01), "t_fall": (0.3, 0.5), "leg_rms": (0.3, 0.05),
       "still_frac": (0.0, 0.2), "settle_s": (0.3, 1.0)}
VOLT_TOL, TRIM_TOL = 0.3, 0.05

# ---------------------------------------------------------------- stand steadiness
# joint groups in servo ID order (0-4 right ankle, knee, hip_pitch, hip_roll, hip_yaw; 5-9 left)
GROUPS = {"hp": (2, 7), "hr": (3, 8), "ank": (0, 5), "knee": (1, 6)}
STILL_WIN = 50            # ticks (1 s)
STILL_STEP = 5
# Thresholds from stand_reference.py (stand_reference.txt, 2026-11-22): 18 stand61 segments >= 3 s on the 650 mAh pack
# (11-04..11-17) against 8 tonight on the 3000 mAh pack.
# A 1 s window is still when no action changes by more than STILL_DA rad between ticks and the mean leg rms speed stays
# under STILL_SP rad/s: 650 mAh windows p90 0.009 rad and 0.020 rad/s, tonight's struggling windows p75 0.51 and 0.58,
# so both limits sit about 10x above the steady stands and 2-5x under the struggle.
STILL_DA, STILL_SP = 0.10, 0.25
# A segment is steady when all four hold. 650 mAh p90 (p10 for still): jumps 0.19/s, leg rms 0.22 rad/s, still 81 %,
# settle 0.62 s; tonight's struggling stands: jumps 2.9-14.4/s, leg rms 0.66-1.96, still 0-69 %, settle 3.4 s or never.
STEADY = {"jumps_s": 1.0, "leg_rms": 0.30, "still_frac": 0.75, "settle_s": 2.0}
# The set stands steady when at least this share of its stand segments is steady (650 mAh: 16 of 18 = 89 %; tonight's
# bw-c1-s1b: 3 of 5).
STEADY_SHARE = 0.8

# ---------------------------------------------------------------- balance-stand classifier
# Shawn 2026-11-22 on bw-c1-s1b, counted 3 of 5 steady here: "C1每次都倒 ... 我印象里它没有任何一次站住的". A robot
# stand segment (walk mode, zero command, torque on, IMU valid, >= 2 s, from robot_segments) is a balance stand only
# when stand61 ran on >= POLICY_SHARE of its ticks, the trunk is upright (tilt <= UPRIGHT_DEG on >= 95 % of ticks) and
# the IMU frame number advances on >= IMU_ADV of ticks: 2026-11-22 20:39:34 the IMU stopped for 10 s after a fall with
# imu_valid and fresh still true, and a frozen IMU reads as a perfectly still stand. A balance stand that falls in the
# segment or within LOOKAHEAD_S after it (the robot left it for Fixed stand or a hold) is never steady: C1 20:39:26
# stood 6 s, went to Fixed stand and fell forward 2.1 s later, and was counted steady because falls were not counted.
POLICY_SHARE, UPRIGHT_DEG, IMU_ADV = 0.9, 15.0, 0.9
# The unit that passes or fails is the attempt (c1_robot_vs_sim.attempts): a stand segment is steady only when its stand
# attempt "held" (no fall in it or in a break shorter than REST_S after it). Possibly supported: head pads engaged (hold
# e >= hold.py GATE_LO 0.1) or the trunk turning at a hand's rate (hold.py: 0.25-1.0 rad/s in a hand) while the policy
# is quiet. Not used: the feet load share (the 650 mAh free stands read 0.31-0.71 against its calibration) and a stand
# ending in a hold (that is also how Shawn picks the robot up after a good stand, 650 mAh 11-06 eight of ten).
# A sofa or wall the robot leans on, or a hand held still
# on the body, cannot be seen: pads, gyro and currents read as in a free stand (650 mAh free stands and C1's quiet
# stands both 0.001-0.02 rad/s, 100 % still), so a steady count is an upper bound until the operator tags the run.
SUPPORT_E, HAND_GYRO = 0.1, 0.25


def stand_label(s):
    """(label, flags) of one robot stand segment from robot_segments(keep_rows=True). label is "balance" or why not:
    "policy <name>", "tilted", "imu frozen"; flags are "possibly supported: ..." reasons."""
    R = s["rows"]
    pol = [r.get("policy") for r in R]
    if sum(p == "stand" for p in pol) < POLICY_SHARE * len(R):
        return f"policy {s.get('policy')}", []
    P, Ro = C.angles(R)
    if np.mean(np.hypot(P, Ro) <= UPRIGHT_DEG) < 0.95:
        return "tilted", []
    seq = [r.get("imu_seq") for r in R]
    if any(x is not None for x in seq):
        adv = sum(1 for a, b in zip(seq, seq[1:]) if a is not None and b != a) / max(1, len(seq) - 1)
        if adv < IMU_ADV:
            return "imu frozen", []
    flags = []
    H = [r.get("hold") or {} for r in R]
    e = max((h.get("e") or 0.0) for h in H)
    if e >= SUPPORT_E:
        flags.append(f"possibly supported: head pads e {e:.2f}")
    t = np.array([r["t"] for r in R], float)
    g = np.array([r.get("gyro_body") or [0, 0, 0] for r in R], float)[t - t[0] >= 1.0]
    if len(g) and float(np.sqrt((g ** 2).sum(1).mean())) >= HAND_GYRO and (s.get("jumps_s") or 0.0) <= STEADY["jumps_s"]:
        flags.append(f"possibly supported: trunk rate {np.sqrt((g ** 2).sum(1).mean()):.2f} rad/s with a quiet policy")
    return "balance", flags


def steady(R):
    """Steadiness numbers of one stand stretch (rows in time order, walk mode, zero command)."""
    t = np.array([r["t"] for r in R], float)
    q = np.array([r["q"][:10] for r in R], float)
    dq = np.array([r["dq"][:10] for r in R], float)
    A = [r.get("action") for r in R]
    da = np.zeros(len(R))
    last = None
    for i, a in enumerate(A):
        if a is not None and last is not None:
            da[i] = float(np.max(np.abs(np.array(a, float) - last)))
        if a is not None:
            last = np.array(a, float)
    sp = np.sqrt(np.mean(dq ** 2, axis=1))
    out = dict(dur=round(float(t[-1] - t[0]) + 0.02, 2), leg_rms=float(np.sqrt(np.mean(dq ** 2))))
    k = t - t[0] >= 1.0 if t[-1] - t[0] > 2.0 else np.ones(len(t), bool)   # leave the hand-over second out
    for g, (i, j) in GROUPS.items():
        out["p2p_" + g] = float(max(np.percentile(q[k, i], 98) - np.percentile(q[k, i], 2),
                                    np.percentile(q[k, j], 98) - np.percentile(q[k, j], 2)))
    P, Ro = C.angles(R)
    out["pitch_sd"], out["roll_sd"] = float(P.std()), float(Ro.std())
    out["sway_hz"] = sway_hz(t, P, Ro)
    still, starts = [], []
    for s in range(0, max(1, len(R) - STILL_WIN + 1), STILL_STEP):
        e = min(len(R), s + STILL_WIN)
        if e - s < STILL_WIN // 2:
            break
        still.append(bool(da[s + 1:e].max(initial=0.0) <= STILL_DA and sp[s:e].mean() <= STILL_SP))
        starts.append(t[s] - t[0])
    out["still_frac"] = float(np.mean(still)) if still else None
    first = [s for s, ok in zip(starts, still) if ok]
    out["settle_s"] = round(float(first[0]), 2) if first else None
    out["da_p50"], out["sp_p50"] = float(np.median(da[1:])) if len(da) > 1 else None, float(np.median(sp))
    return out


def sway_hz(t, P, Ro):
    if len(t) < 64:
        return None
    tu = np.arange(t[0], t[-1], 0.02)
    x = np.interp(tu, t, P - P.mean())
    y = np.interp(tu, t, Ro - Ro.mean())
    w = np.hanning(len(tu))
    f = np.fft.rfftfreq(len(tu), 0.02)
    pw = np.abs(np.fft.rfft(x * w)) ** 2 + np.abs(np.fft.rfft(y * w)) ** 2
    b = (f >= 0.3) & (f <= 15.0)
    return float(f[b][np.argmax(pw[b])]) if b.any() else None


def seg_steady(s):
    """(steady, reasons) for one segment's steadiness dict."""
    bad = []
    if s.get("fall"):
        bad.append("ended in a fall")
    elif s.get("attempt") not in (None, "held"):
        bad.append(f"stand attempt {s['attempt']}")
    bad += [f.replace("possibly supported: ", "supported? ") for f in s.get("flags") or []]
    for k, lim in STEADY.items():
        v = s.get(k)
        if k == "settle_s" and v is None:
            bad.append("never settles")
        elif v is None:
            bad.append(f"{k} n/a")
        elif k == "still_frac" and v < lim:
            bad.append(f"still {v:.0%}")
        elif k != "still_frac" and v > lim:
            bad.append(f"{k.replace('_s', '').replace('_', ' ')} {v:.1f}")
    return not bad, bad


def steady_verdict(segs):
    """The set stands steady when >= STEADY_SHARE of its stand segments are steady."""
    if not segs:
        return None, ["no stand segment"]
    ok = [seg_steady(s)[0] for s in segs]
    share = float(np.mean(ok))
    if share >= STEADY_SHARE:
        return True, [f"{sum(ok)}/{len(ok)} segments steady"]
    return False, [f"{sum(ok)}/{len(ok)} segments steady, need {STEADY_SHARE:.0%}"]


def steady_line(name, s):
    st = f"{s['settle_s']:.1f}s" if s.get("settle_s") is not None else "never"
    f = s.get("fall")
    return (f"  {name:10s} {s['dur']:5.1f}s jumps/s {s['jumps_s']:4.1f} leg rms {s['leg_rms']:.2f} p2p hp/hr/ank/knee "
            f"{s['p2p_hp']:.3f}/{s['p2p_hr']:.3f}/{s['p2p_ank']:.3f}/{s['p2p_knee']:.3f} pitch/roll sd "
            f"{s['pitch_sd']:.1f}/{s['roll_sd']:.1f} sway {s['sway_hz'] or 0:.1f}Hz settle {st} still "
            f"{(s['still_frac'] or 0) * 100:3.0f}%" + (f" FALL {f['t']}s" if f else "")
            + (" | " + ("steady" if seg_steady(s)[0] else "STRUGGLE: " + ", ".join(seg_steady(s)[1]))
               if "jumps_s" in s else ""))


# ---------------------------------------------------------------- remote helpers
def ssh(host, cmd, timeout=60, check=True):
    r = subprocess.run(["ssh", "-o", "ConnectTimeout=8", "-o", "LogLevel=ERROR", host, cmd], capture_output=True,
                       text=True, timeout=timeout)
    if check and r.returncode:
        raise RuntimeError(f"ssh {host}: {cmd[:80]} failed: {r.stderr.strip()[-300:]}")
    return r.stdout


def run(cmd, timeout=300):
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if r.returncode:
        raise RuntimeError(f"{' '.join(cmd[:3])} failed: {r.stderr.strip()[-300:]}")
    return r.stdout


def find_brain():
    """(models dir, log path, cmdline) of the walk_wired.py brain running on the A7Z, or None."""
    out = ssh("a7z", 'for p in $(ps -eo pid=,args= | grep "[w]alk_wired[.]py" | awk \'{print $1}\'); do '
                     'echo "PID $p $(readlink /proc/$p/cwd)"; tr "\\0" "\\n" < /proc/$p/cmdline; echo END; done')
    for blk in out.split("END"):
        lines = [x for x in blk.strip().splitlines() if x]
        if not lines or not lines[0].startswith("PID"):
            continue
        cwd = lines[0].split(" ", 2)[2]
        args = lines[1:]
        if not any(a.endswith("walk_wired.py") for a in args):
            continue
        val = lambda k, d: args[args.index(k) + 1] if k in args and args.index(k) + 1 < len(args) else d  # noqa: E731
        models = val("--models", posixpath.join(cwd, "..", "..", "..", "hardware-design-20260912",
                                                "whole-robot-20260912", "runtime-overlay", "models"))
        if not models.startswith("/"):
            models = posixpath.join(cwd, models)
        log = val("--log", "/tmp/duck_wired_log.jsonl")
        if not log.startswith("/"):
            log = posixpath.join(cwd, log)
        return posixpath.normpath(models), log, " ".join(args)
    return None


def a7z_info(models, log_glob=None):
    """sha256 of walk61/stand61 in the A7Z models dir, zero offsets, yaw trim file, newest log matching log_glob."""
    q = shlex.quote
    cmd = (f"cd {q(models)} && sha256sum walk61.onnx stand61.onnx; echo '#ZERO'; cat ~/duck-zero-offset.json; "
           f"echo; echo '#TRIM'; cat ~/.duck_yaw_trim.json; echo")
    if log_glob:
        cmd += f"; echo '#LOG'; ls -t ~/duck-logs/{log_glob} 2>/dev/null | head -1"
    out = ssh("a7z", cmd)
    sha, sec, info = {}, None, {"zero": None, "trim": None, "log": None}
    for line in out.splitlines():
        if line.startswith("#"):
            sec = line[1:]
            continue
        if sec is None and line.strip():
            h, f = line.split()
            sha[f.replace(".onnx", "")] = h
        elif sec in ("ZERO", "TRIM") and line.strip():
            try:
                info["zero" if sec == "ZERO" else "trim"] = json.loads(line)
            except ValueError:
                pass
        elif sec == "LOG" and line.strip():
            info["log"] = line.strip()
    return sha, info


def local_sha(d):
    return {k: hashlib.sha256(open(os.path.join(d, k + ".onnx"), "rb").read()).hexdigest() for k in ("walk61", "stand61")}


def set_key(sha):
    return f"w{sha['walk61'][:8]}-s{sha['stand61'][:8]}"


# ---------------------------------------------------------------- sim condition hash
SEARCH = [MAC, os.path.join(MAC, "jitter-20261018"), os.path.join(MSIM, "guide", "firmware", "pi"),
          os.path.join(WHOLE, "dynamics", "realgap-20261014"), os.path.join(WHOLE, "delay-repair-20260912"),
          os.path.join(RL, "cmu", "model")]


def _resolve(mod, here):
    parts = mod.split(".")
    for root in [here] + SEARCH:
        p = os.path.join(root, *parts)
        if os.path.isfile(p + ".py"):
            return p + ".py"
        if os.path.isfile(os.path.join(p, "__init__.py")):
            return os.path.join(p, "__init__.py")
    return None


def sim_files():
    """Every local file the fitted-cell sim reads as code or model data (relative to the robotics checkout)."""
    seen, todo = set(), [os.path.join(MAC, "jitter-20261018", "jitter_sim.py")]
    while todo:
        f = os.path.normpath(todo.pop())
        if f in seen:
            continue
        seen.add(f)
        try:
            tree = ast.parse(open(f).read())
        except (SyntaxError, UnicodeDecodeError):
            continue
        here = os.path.dirname(f)
        for n in ast.walk(tree):
            mods = []
            if isinstance(n, ast.Import):
                mods = [a.name for a in n.names]
            elif isinstance(n, ast.ImportFrom) and n.module and not n.level:
                mods = [n.module] + [f"{n.module}.{a.name}" for a in n.names]
            for m in mods:
                ps = m.split(".")
                for i in range(1, len(ps) + 1):
                    p = _resolve(".".join(ps[:i]), here)
                    if p:
                        todo.append(p)
    cur = json.load(open(os.path.join(RL, "cmu", "model", "current.json")))
    data = [os.path.join(RL, "cmu", "model", "current.json"), os.path.join(RL, cur["mass_manifest"]),
            os.path.join(RL, cur["visual"]), os.path.join(W, "repro_cand_fit.sh"), os.path.join(W, "repro_cand_sum.py")]
    data += sorted(glob.glob(os.path.join(RL, "src", "mjlab_microduck", "robot", "microduck", "*.xml")))
    return sorted(os.path.relpath(p, ROB) for p in seen | set(data) if os.path.isfile(p))


def schedule():
    return f"kinds={KINDS} seeds={SEEDS} short={SHORT_SEEDS} turn_vt={TURN_VT} walk_s={WALK_S}"


def cond_hash(files, shas):
    h = hashlib.sha256(("\n".join(f"{f} {shas.get(f)}" for f in files) + "\n" + schedule()).encode())
    return h.hexdigest()[:10]


def sim_condition():
    """Condition hash as the Mac mini sees it (the two battery-walk scripts are synced there first)."""
    files = sim_files()
    loc = {f: hashlib.sha256(open(os.path.join(ROB, f), "rb").read()).hexdigest() for f in files}
    note = None
    try:
        run(["rsync", "-c", os.path.join(W, "repro_cand_fit.sh"), os.path.join(W, "repro_cand_sum.py"),
             f"mac-mini:{MINI_W}/"], timeout=60)
        out = ssh("mac-mini", "cd ~/code/robotics && shasum -a 256 " + " ".join(shlex.quote(f) for f in files)
                  + " 2>/dev/null; true", timeout=60)
        rem = {}
        for line in out.splitlines():
            h, f = line.split(None, 1)
            rem[f.strip()] = h
        diff = [f for f in files if rem.get(f) != loc[f]]
        if diff:
            note = f"Mac mini mirror differs from this Mac in {len(diff)} file(s): " + ", ".join(diff[:4])
        return cond_hash(files, rem), files, rem, note, True
    except (RuntimeError, subprocess.TimeoutExpired) as e:
        return cond_hash(files, loc), files, loc, f"Mac mini unreachable ({str(e)[:80]}); local hash", False


# ---------------------------------------------------------------- sim cache
def sim_dir(tag):
    return os.path.join(W, "repro_cand_fit", tag)


def ensure_sim(tag, key, sha, models_src, cond, files, shas, mini_ok, log):
    """Return (state, seconds): 'hit', 'copied' (done on the Mac mini earlier) or 'ran'."""
    d = sim_dir(tag)
    cj = os.path.join(d, "cache.json")
    if os.path.exists(cj):
        return "hit", 0.0
    if not mini_ok:
        raise RuntimeError(f"sim cache miss for {tag} and the Mac mini is unreachable")
    t0 = time.time()
    rd = f"{MINI_W}/repro_cand_fit/{tag}"
    hb = ssh("mac-mini", f"tail -1 {rd}/heartbeat.txt 2>/dev/null; true").strip()
    state = "copied"
    if not hb.endswith("DONE"):
        if not hb or "FAILED" in hb or not recent(hb):
            # at most 4 sims at once on the Mac mini: wait while any other repro_cand_fit.sh run (4 sims) is live
            while ssh("mac-mini", "pgrep -f 'repro_cand_fit[.]sh' | head -1; true").strip():
                if time.time() - t0 > 900:
                    raise RuntimeError("another repro_cand_fit.sh run has held the Mac mini for 15 min")
                log(f"  mini busy with another repro_cand_fit.sh run, waiting ({time.time() - t0:.0f}s)")
                time.sleep(5)
            mm = f"{MINI_W}/gapcheck-cache/models/{key}"
            ssh("mac-mini", f"mkdir -p {mm}")
            src = models_src if isinstance(models_src, list) else [os.path.join(models_src, f) for f in
                                                                     ("walk61.onnx", "stand61.onnx")]
            run(["rsync", "-a"] + src + [f"mac-mini:{mm}/"], timeout=120)
            got = ssh("mac-mini", f"cd {mm} && shasum -a 256 walk61.onnx stand61.onnx")
            for line in got.splitlines():
                h, f = line.split()
                if h != sha[f.replace(".onnx", "")]:
                    raise RuntimeError(f"model copy on the Mac mini has the wrong sha256 for {f}")
            ssh("mac-mini", f"cd {MINI_W} && nohup zsh repro_cand_fit.sh --models $HOME/{mm} --tag {tag} "
                            f"--kinds {shlex.quote(KINDS)} --seeds {shlex.quote(SEEDS)} --short-seeds "
                            f"{shlex.quote(SHORT_SEEDS)} --turn-vt {TURN_VT} --walk-s {WALK_S} < /dev/null > /dev/null 2>&1 &")
            log(f"sim cache miss: started repro_cand_fit.sh on the Mac mini, tag {tag}")
        last = None
        while True:
            hb = ssh("mac-mini", f"tail -1 {rd}/heartbeat.txt 2>/dev/null; true").strip()
            if hb != last:
                log(f"  mini {time.time() - t0:5.0f}s {hb[20:110]}")
                last = hb
            if hb.endswith("DONE"):
                break
            if "FAILED" in hb:
                raise RuntimeError(f"sim run failed on the Mac mini: {hb}")
            if time.time() - t0 > 900:
                raise RuntimeError("sim run not done after 15 min")
            time.sleep(3)
        state = "ran"
    os.makedirs(d, exist_ok=True)
    run(["rsync", "-a", f"mac-mini:{rd}/", d + "/"], timeout=300)
    json.dump(dict(tag=tag, set=key, walk61=sha["walk61"], stand61=sha["stand61"], cond=cond, schedule=schedule(),
                   files=shas, created=time.strftime("%Y-%m-%dT%H:%M:%S"), wall_s=round(time.time() - t0, 1)),
              open(cj, "w"), indent=1)
    return state, time.time() - t0


def recent(hb, s=900):
    try:
        return time.time() - time.mktime(time.strptime(hb[:19], "%Y-%m-%dT%H:%M:%S")) < s
    except ValueError:
        return False


# ---------------------------------------------------------------- sim runs
def tilt(r):
    gb = r["gb"]
    return math.hypot(math.degrees(math.atan2(gb[0], -gb[2])), math.degrees(math.atan2(gb[1], -gb[2])))


def sim_runs(tag, kind):
    t0, L, mode = SIMK[kind]
    out = []
    for p in sorted(glob.glob(os.path.join(sim_dir(tag), f"{kind}_s*.jsonl"))):
        T = [json.loads(x) for x in open(p) if x.startswith("{")]
        T = [r for r in T if r.get("mode") == mode and r.get("gb") and r.get("q") and t0 <= r["t"] < t0 + L]
        fall = None
        for i, r in enumerate(T):
            if tilt(r) > C.FALL_DEG:
                fall, T = round(r["t"] - t0, 2), T[:i]
                break
        if fall is None:
            fin = final_json(p[:-6] + ".out")
            fa = (fin or {}).get("fell_at")
            if fa is not None and fa - t0 < L:
                fall = round(max(0.0, fa - t0), 2)
        for r in T:
            r["rel"] = r["t"] - t0
        out.append(dict(rows=T, fall=fall, L=L))
    return out


def final_json(path):
    if not os.path.exists(path):
        return None
    for line in reversed(open(path).read().splitlines()):
        if line.startswith("{"):
            try:
                return json.loads(line)
            except ValueError:
                return None
    return None


# ---------------------------------------------------------------- robot side
def robot_classes(path):
    segs = C.robot_segments(path, keep_rows=True)
    out = {k: [] for k, _ in COLS}
    out["_stand_other"] = []
    other = 0
    for s in segs:
        c = s["cls"]
        vx, vy, vt = s["cmd"]
        if c == "stand" and s["dur"] >= 2.0:
            s["label"], s["flags"] = stand_label(s)
            (out["stand"] if s["label"] == "balance" else out["_stand_other"]).append(s)
        elif c == "walk" and abs(vx - WALK_VX) < 1e-6 and s["dur"] >= 0.8:
            out["walk"].append(s)
        elif c == "turn" and abs(abs(vt) - TURN_VT) < 1e-6:
            out["turnl" if vt > 0 else "turnr"].append(s)
        elif c in ("walk", "turn"):
            other += 1
    out["standmode"] = standmode_segments(path)
    out["_attempts"] = A = C.attempts(path)
    for s in out["stand"]:
        a = [x for x in A if x["kind"] == "stand" and x["t0"] - 0.1 <= s["t0"] <= x["t1"]]
        s["attempt"] = a[0]["outcome"] if a else None
    return out, other, segs


def attempt_line(A):
    """Attempt counts: walk passed/n, stand61 held/n (stand attempts whose policy is stand61)."""
    W_ = [a for a in A if a["kind"] == "walk"]
    S_ = [a for a in A if a["kind"] == "stand" and a["policy"] == "stand" and a["outcome"] != "short"]
    ok_w = sum(a["outcome"] == "passed" for a in W_)
    ok_s = sum(a["outcome"] == "held" for a in S_)
    by = lambda L: ", ".join(f"{k} {sum(a['outcome'] == k for a in L)}" for k in sorted({a["outcome"] for a in L}))  # noqa
    return (f"attempts: walk {ok_w}/{len(W_)} passed ({by(W_)}) | stand61 {ok_s}/{len(S_)} held ({by(S_)}); "
            f"a walk attempt merges presses less than {C.REST_S:.0f} s apart and passes on a {C.REST_S:.0f} s upright rest")


def standmode_segments(path):
    segs, cur, last = [], [], None

    def close(fall=None):
        if len(cur) >= 40:
            segs.append(dict(rows=list(cur), fall=fall, dur=round(cur[-1]["t"] - cur[0]["t"] + 0.02, 2)))
        cur.clear()

    for r in C.robot_rows(path):
        h = r.get("hold") or {}
        good = r.get("mode") == "stand" and r.get("torque") and r.get("imu_valid") and r.get("gb") and r.get("q") \
            and h.get("s", 1.0) >= 1.0 and not h.get("e", 0)
        gap = last is not None and r["t"] - last > 0.1
        last = r["t"]
        if not good or gap:
            close()
        if not good:
            continue
        a = tilt(r)
        if not cur and a > 15.0:
            continue                  # lying or being set down: the stand has not started
        if a > C.FALL_DEG:
            close(dict(t=round(r["t"] - cur[0]["t"], 2)) if cur else None)
            continue
        cur.append(r)
    close()
    return segs


def seg_metrics(R, kind):
    if len(R) < 10:
        return None
    m = C.metrics(R)
    out = {k: m[k] for k in ("pitch_mean", "pitch_sd", "roll_mean", "roll_sd", "jumps_s", "g_ratio", "dqfd_sd", "drop",
                             "leg_rms")}
    if kind == "walk":
        out["yaw2s"] = Y.summ(R)[0]
    if kind.startswith("turn"):
        g = np.array([r.get("gyro_body") or [0, 0, 0] for r in R], float)
        out["yaw_rate"] = float(np.degrees(g[:, 2].mean()))
    if kind == "stand":
        st = steady(R)
        st["jumps_s"] = m["jumps_s"] or 0.0
        out.update(still_frac=st["still_frac"], settle_s=st["settle_s"] if st["settle_s"] is not None else st["dur"])
        out["steady"] = st
    if kind == "standmode":
        for k in ("jumps_s", "g_ratio", "dqfd_sd", "drop", "leg_rms"):
            out[k] = None
    return out


# ---------------------------------------------------------------- scoring
def med(v):
    v = [x for x in v if x is not None]
    return float(np.median(v)) if v else None


def check(k, r, s):
    if r is None or s is None:
        return None
    rel, floor = TOL[k]
    return abs(r - s) <= max(rel * abs(s), floor)


def fall_check(rsegs, sruns):
    n = len(rsegs)
    F = sum(1 for s in rsegs if s.get("fall"))
    E = 0.0
    for s in rsegs:
        f = s.get("fall")
        hz = max(1.3 * f["t"], f["t"] + 0.5) if f else s["dur"]
        E += float(np.mean([r["fall"] is not None and r["fall"] < min(hz, r["L"]) for r in sruns])) if sruns else 0.0
    ok = abs(F - E) <= max(1.0, 0.3 * n) if n and sruns else None
    return F, n, E, ok


def score(rob, sim):
    """Per column: dict metric -> (robot, sim, ok)."""
    card = {}
    for kind, _ in COLS:
        rs, ss = rob.get(kind, []), sim.get(kind, [])
        col = {}
        if not rs or not ss:
            card[kind] = col
            continue
        H = float(np.clip(np.median([s["dur"] for s in rs]), 1.0, SIMK[kind][1]))
        rm = [seg_metrics(s["rows"], kind) for s in rs]
        sm = [seg_metrics([r for r in x["rows"] if r["rel"] < H], kind) for x in ss]
        rm, sm = [m for m in rm if m], [m for m in sm if m]
        F, n, E, ok = fall_check(rs, ss)
        col["falls"] = (f"{F}/{n}", f"{E:.1f}", ok)
        rf = [s["fall"]["t"] for s in rs if s.get("fall")]
        sf = [x["fall"] for x in ss if x["fall"] is not None]
        col["t_fall"] = (med(rf), med(sf), check("t_fall", med(rf), med(sf)) if rf and sf else None)
        for k in ROWS[kind][2:]:
            r_, s_ = med([m.get(k) for m in rm]), med([m.get(k) for m in sm])
            col[k] = (r_, s_, check(k, r_, s_))
        col["_H"] = H
        col["_steady_r"] = [dict(m["steady"], fall=s.get("fall"), flags=s.get("flags") or [], t0=s.get("t0"),
                                 attempt=s.get("attempt"))
                            for m, s in zip(rm, rs)] if kind == "stand" else []
        col["_steady_s"] = [m["steady"] for m in sm] if kind == "stand" else []
        card[kind] = col
    return card


def cell(k, v):
    if v is None:
        return "-"
    r, s, ok = v
    if k == "falls":
        txt = f"{r}|{s}"
    else:
        f = (lambda x: "-" if x is None else (f"{x:.0%}" if k in ("drop", "still_frac") else
                                              f"{x:.2f}" if k in ("g_ratio", "dqfd_sd", "leg_rms") else f"{x:+.1f}"
                                              if k in ("pitch_mean", "roll_mean", "yaw2s", "yaw_rate") else f"{x:.1f}"))
        txt = f"{f(r)}|{f(s)}"
    return txt + ("" if ok is None else " ok" if ok else " X")


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--set", help="policy set name (default: the one the running brain uses)")
    ap.add_argument("--log", help="robot log on the A7Z (default: the running brain's)")
    ap.add_argument("--local-log", help="robot log already on this Mac")
    ap.add_argument("--models-dir", help="local dir with walk61.onnx and stand61.onnx when the A7Z has no copy")
    ap.add_argument("--sim-only", action="store_true", help="fill the sim cache for the set, no robot part")
    a = ap.parse_args()
    T0 = time.time()
    stages, lines = [], []
    last = [T0]

    def mark(name):
        now = time.time()
        stages.append((name, round(now - last[0], 2)))
        last[0] = now

    def log(s):
        print(s, flush=True)

    # 1 which set and log
    brain = None
    try:
        brain = find_brain()
    except (RuntimeError, subprocess.TimeoutExpired) as e:
        log(f"A7Z unreachable: {str(e)[:120]}")
    name, models, rlog, info, sha, models_src = a.set, None, a.log, {}, None, None
    if brain and (not a.set or posixpath.basename(brain[0]) == a.set
                  or (a.set in ("walk61", "deployed") and brain[0] == A7Z_DEFAULT_MODELS)):
        models, blog = brain[0], brain[1]
        rlog = rlog or blog
        name = name or ("deployed (runtime-overlay)" if models == A7Z_DEFAULT_MODELS else posixpath.basename(models))
    elif a.set:
        models = A7Z_DEFAULT_MODELS if a.set in ("walk61", "deployed") else f"/home/radxa/policies/{a.set}"
    if a.models_dir:
        sha, models_src = local_sha(a.models_dir), a.models_dir
    elif models:
        compact = (a.set or name or "").replace("bw-", "").replace("-", "")
        glob_ = None if (rlog or a.local_log or a.sim_only or not compact) else f"duck_wired_log_{compact}-*.jsonl"
        try:
            sha, info = a7z_info(models, glob_)
            models_src = [f"a7z:{models}/walk61.onnx", f"a7z:{models}/stand61.onnx"]
            rlog = rlog or info.get("log")
        except (RuntimeError, subprocess.TimeoutExpired):
            loc = os.path.join(RL, "cmu", "deploy", "runs", a.set or "", "models")
            if a.set in ("walk61", "deployed"):
                loc = os.path.join(WHOLE, "runtime-overlay", "models")
            if not os.path.exists(os.path.join(loc, "walk61.onnx")):
                sys.exit(f"cannot read the set {a.set or name}: A7Z unreachable and no {loc}")
            sha, models_src = local_sha(loc), loc
    if sha is None:
        sys.exit("no policy set: the brain is not running; pass --set NAME")
    if isinstance(models_src, list):     # pull the two files here first: rsync cannot copy A7Z -> Mac mini directly
        lc = os.path.join(W, "gapcheck-cache", "models", set_key(sha))
        if not all(os.path.exists(os.path.join(lc, f)) for f in ("walk61.onnx", "stand61.onnx")) or local_sha(lc) != sha:
            os.makedirs(lc, exist_ok=True)
            run(["rsync", "-a"] + models_src + [lc + "/"], timeout=120)
        models_src = lc
    key = set_key(sha)
    mark("find set")

    # 2 robot
    rob, other, path = {}, 0, None
    if not a.sim_only:
        if a.local_log:
            path = a.local_log
        elif rlog:
            path = os.path.join(W, "c1-robot", os.path.basename(rlog).replace(".jsonl", ".slice.jsonl"))
            n, dt = C.fetch(path, rlog)
            log(f"robot log {rlog}: +{n / 1e6:.1f} MB in {dt:.1f}s")
        else:
            sys.exit(f"no robot log for {name}: pass --log or --local-log (or --sim-only)")
        mark("copy log")
        rob, other, _ = robot_classes(path)
        mark("robot segments")

    # 3 sim
    cond, files, shas, note, mini_ok = sim_condition()
    tag = f"gc-{key}-{cond}"
    mark("sim condition hash")
    state, _ = ensure_sim(tag, key, sha, models_src, cond, files, shas, mini_ok, log)
    mark(f"sim cache {state}")
    sim = {k: sim_runs(tag, k) for k, _ in COLS}
    mark("sim tick logs")
    if a.sim_only:
        log(f"sim cache {state}: {tag} ({', '.join(f'{k} {len(v)}' for k, v in sim.items())})" + (f"; {note}" if note else ""))
        log("timing: " + ", ".join(f"{n} {s:.1f}s" for n, s in stages) + f"; total {time.time() - T0:.1f}s")
        return

    # 4 score
    card = score(rob, sim)
    fails = []
    for kind, lab in COLS:
        for k, v in card[kind].items():
            if not k.startswith("_") and v[2] is False:
                fails.append(f"{lab.split()[0]} {k}")   # "<column> <metric>"
    cond_lines = []
    wrows = [r for kind in ("walk", "turnl", "turnr") for s in rob.get(kind, []) for r in s["rows"]
             if r.get("battery_dv")]
    vlo, vhi = cell_volt()
    if wrows:
        v = np.array([r["battery_dv"] / 10.0 for r in wrows])
        ok = vlo - VOLT_TOL <= float(np.median(v)) <= vhi + VOLT_TOL
        cell = f"{vlo}" if vlo == vhi else f"{vlo}-{vhi} V range"
        cond_lines.append(f"supply {np.median(v):.2f} V (min {v.min():.1f}) vs cell {cell} {'ok' if ok else 'X'}")
        if not ok:
            fails.append("supply")
    trims = [s["rows"][0].get("yaw_trim") for s in rob.get("walk", []) if s["rows"][0].get("yaw_trim") is not None]
    if trims:
        tr = float(np.median(trims))
        ok = abs(tr) <= TRIM_TOL
        cond_lines.append(f"yaw trim at walk start {tr:+.2f} rad/s vs sim 0 {'ok' if ok else 'X'}")
        if not ok:
            fails.append("yaw_trim")
    zc = cell_zero()
    if info.get("zero") is not None:
        zr = {k: float(v) for k, v in info["zero"].items() if float(v)}
        ok = zr == zc
        cond_lines.append(f"zero offsets {'match' if ok else 'robot ' + json.dumps(zr) + ' cell ' + json.dumps(zc)}"
                          f" {'ok' if ok else 'X'}")
        if not ok:
            fails.append("zero_offsets")
    enough = len(rob.get("stand", [])) >= 2 and len(rob.get("walk", [])) >= 2
    sr = card["stand"].get("_steady_r", [])
    ss = card["stand"].get("_steady_s", [])
    st_r, why_r = steady_verdict(sr)
    st_s, why_s = steady_verdict(ss)
    mark("score")

    yes = enough and not fails
    top = f"gap small enough: {'yes' if yes else 'NO'}"
    if fails:
        grp = {}
        for f_ in fails:
            c_, _, m_ = f_.partition(" ")
            if not m_:
                c_, m_ = "conditions", f_
            grp.setdefault(c_, []).append(m_)
        top += f" | {len(fails)} failing: " + "; ".join(f"{c_}: {' '.join(v)}" for c_, v in grp.items())
    if not enough:
        top += (f" | not enough robot data ({len(rob.get('stand', []))} stand, {len(rob.get('walk', []))} walk "
                f"segments; need 2 each)")
    out = [top,
           f"stand steady: robot {'-' if st_r is None else 'yes' if st_r else 'NO'}"
           + (f" ({'; '.join(why_r)})" if st_r is False else "")
           + f" | sim {'-' if st_s is None else 'yes' if st_s else 'NO'}" + (f" ({'; '.join(why_s)})" if st_s is False else "")
           + " [steady segment: jumps <= {jumps_s}/s, leg rms <= {leg_rms} rad/s, still >= {sf:.0%}, settle <= {settle_s} s;"
           " no fall in or within {la} s after it; not flagged possibly supported; set: >= {sh:.0%} of segments; robot count"
           " is an upper bound: a stand propped on furniture reads as a free one]".format(
               sf=STEADY["still_frac"], sh=STEADY_SHARE, la=C.LOOKAHEAD_S, **STEADY),
           attempt_line(rob.get("_attempts", [])),
           f"set {name}  walk61 {sha['walk61'][:8]} stand61 {sha['stand61'][:8]} | robot {os.path.basename(path)} "
           + " ".join(f"{lab.split()[0]} {len(rob.get(k, []))}" for k, lab in COLS)
           + (f" (+{other} other commands, not compared)" if other else "")
           + f" | sim {tag} {state} ({'/'.join(str(len(sim[k])) for k, _ in COLS)} seeds)",
           "metric (robot|sim) " + "".join(f"{lab:21s}" for _, lab in COLS)]
    for k in ORDER:
        if not any(k in ROWS[kind] for kind, _ in COLS):
            continue
        out.append(f"{k:18s} " + "".join(f"{cell(k, card[kind].get(k)) if k in ROWS[kind] else '':21s}"
                                         for kind, _ in COLS))
    out.append("sim window = robot median segment length: " + ", ".join(
        f"{lab.split()[0]} {card[k]['_H']:.1f}s" for k, lab in COLS if "_H" in card[k]))
    if sr:
        out.append("stand segments, robot (p2p in rad, worse leg):")
        out += [steady_line(f"robot #{i + 1}", s)
                + (f" @{time.strftime('%H:%M:%S', time.localtime(s['t0']))}" if s.get("t0") else "")
                for i, s in enumerate(sr)]
    for s in rob.get("_stand_other", []):
        out.append(f"  not a balance stand: {time.strftime('%H:%M:%S', time.localtime(s['t0']))} {s['dur']:.1f}s "
                   f"({s['label']})")
    if ss:
        agg = {k: med([s.get(k) for s in ss]) for k in ss[0] if k != "fall"}
        agg["sway_hz"] = agg.get("sway_hz")
        out.append(steady_line(f"sim median", agg) + f" (of {len(ss)} seeds)")
    if cond_lines:
        out.append("conditions: " + " | ".join(cond_lines))
    out.append("known gap, not scored: the cell starts walk mode from the stand pose (--stand-s 0); the robot's "
               "stand-mode lead-in is the stand mode column")
    if note:
        out.append("note: " + note)
    total = time.time() - T0
    out.append("timing: " + ", ".join(f"{n} {s:.1f}s" for n, s in stages) + f"; total {total:.1f}s")
    print("\n".join(out))
    rec = dict(ts=time.strftime("%Y-%m-%dT%H:%M:%S"), set=name, walk61=sha["walk61"], stand61=sha["stand61"],
               log=rlog or path, sim_tag=tag, sim_state=state, gap_small=yes, enough=enough, fails=fails,
               stand_steady_robot=st_r, stand_steady_sim=st_s, stages=stages, total_s=round(total, 2), note=note)
    with open(os.path.join(W, "gapcheck-runs.jsonl"), "a") as f:
        f.write(json.dumps(rec) + "\n")


def cell_volt():
    import re
    """(lo, hi) of the cell's supply: repro_cand_fit.sh draws each seed's volts from VOLT_RANGE unless VOLT_FIX is set."""
    src = open(os.path.join(W, "repro_cand_fit.sh")).read()
    fix = re.search(r'^VOLT_RANGE="[0-9. ]+"; VOLT_FIX="([0-9.]*)"', src, re.M)
    if fix and fix.group(1):
        return float(fix.group(1)), float(fix.group(1))
    m = re.search(r'^VOLT_RANGE="([0-9.]+) ([0-9.]+)"', src, re.M)
    return (float(m.group(1)), float(m.group(2))) if m else (None, None)


def cell_zero():
    import re
    return {k: float(v) for k, v in re.findall(r"--zero (\w+) (-?[0-9.]+)", open(os.path.join(W, "repro_cand_fit.sh")).read())}


if __name__ == "__main__":
    main()
