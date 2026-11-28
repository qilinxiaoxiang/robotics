#!/usr/bin/env python3
"""Q1 pick judge (battery-walk-20261122, line Q): the Q0 replay (q0-20261127/q0_pick_replay.py) turned into a scorer for
any pick save. It runs a 61-input, 14-output ONNX file in the seepick61 slot through a whole pick in the brain sim, on the
current 918 g model, with S3 (bw-s3-wh2-skills) as the stand slot.

Changes from Q0 (the rest is Q0's code and Q0's output lines, so results compare line by line):
  - head rule: a floor contact on body jaw_soft (the as-built head body; its unnamed collision geom touches the floor
    46-52 mm behind the mouth tip while the jaw closes) counts as a head strike only at JAW_SOFT_HARD_N (10 N) or more;
    any other head geom counts over 1 N. Q0 stored 169 first contacts in the bite window (1.5-1.9 s): 168 under 6 N.
    The probe now watches every tick up to a fall (Q0 stopped at the first contact over 1 N), so a hard hit after a soft
    bite is caught; it also stores the peak jaw_soft force and Q0's first-contact fields (old rule beside the new one).
  - --policy NAME=PATH (repeatable): the file judged in the seepick61 slot; default seepick61 = the runtime overlay's.
    NAME groundpick61 keeps Q0's zeroed body slots 55:61.
  - cells: 918 g only; trims 0, 2, 6, 10, 14, lean011 (lean 0.11 rad with the matching 6.3 deg IMU offset), each at the
    trained spot (x 0.085, |y| <= 0.03) and in the far band (x U[0.11, 0.15], |y| <= 0.04), plus
    <NAME>_w918_leanonly: lean 0.11 rad with the IMU pitch offset left at its default (trim 0), trained spot.
  - --bam-friction-scale X: the servo friction scale for every cell (default Q0's 1.25 from sim_suite.base_flags),
    stored in each cell JSON (bam_friction_scale) and printed in the result header; a run folder never mixes scales.
  - --imu-pitch DEG: the sim IMU's mount angle for every cell (brain_sim_check --imu-pitch; default not passed = 0.0;
    the brain's trim stays MICRODUCK_IMU_PITCH_TRIM 4.0), stored in each cell JSON (imu_pitch_deg) and printed in the
    result header; a run folder never mixes angles.
  - control cells, run only when named in --only, each with Q0's own policy file and Q0's body and conditions:
    groundpick61_b650_t0, groundpick61_b650_t0_far, seepick61_b650_t0, seepick61_b650_t0_far (650 mAh body
    battery-20261104-w-20261124, as q0_pick_replay.flags_for) and groundpick61_w918_t0.
  - --skill-gyro-table PATH (default off): in seepick mode the gyro noise sd per axis comes from the table (robot bend
    logs, bend-conditions/skill_gyro_table.json) by skill phase (sp_phase descent < 0.34 <= hold < 0.40 <= rise) and
    leg rms speed bin, instead of noisy_check's walking model; recorded in each cell JSON and the result header.
    --trace N: per-tick JSONL of the first N episodes of each cell beside the cell file.
  - --episodes (default 64), --seeds dev|heldout, --seed-base N. dev starts at 1000 (Q0's seeds 1000-1031 first);
    heldout starts at 500000, which no Q0 run used. dev is for choosing a save, heldout for the verdict.

Q0's description of the harness follows; it is unchanged.

Harness (reused, not rewritten):
  microduck_rl/cmu/simcheck/noisy_check.py -> cmu/mac/brain_sim_check.py, the seeing-pick replay of
  extensions/flight-20261110/train/accept_seepick.py (walk mode at zero command from 1 s, the pick switched in, wired
  guards, elliptic cone, impratio 10, 12 mm ball), with the robot-condition flags of cmu/simcheck/sim_suite.py
  (base_flags + variant_flags: volt, servo-read drops, sensor noise, BAM friction from cmu/robot-condition.json).
  The fixed pitch trim is skill_yardstick.pitch_trim (KT): the skill policy's inputs 0:3 and 3:6 rotated about y by the
  trim, the stand slot untouched. Positive trim = the policy reads the trunk that much less nose-down.
Per episode (one brain_sim_check run):
  S3 (walk61 = stand61 = bw-s3-wh2-skills, sha fae3bfae) at zero command from 0 to --sp-at 3 s; then the brain's
  seepick mode: phase 0 -> 1 at 1/4 per s, the trained jaw timeline (open 0.02-0.10, close 0.34-0.40, then grip at
  150 mA), the ball (diameter 12 mm, mass and friction drawn per seed from the training ranges) placed at x 0.085 m
  (SP_LANDING_XY 0.087 + dx -0.002) and y uniform in [-0.03, 0.03] per seed; hand-back to walk mode at zero command
  (S3) at phase 0.9 (walk_wired SP_DONE_PHASE); 5 s simulated after the hand-back.
  groundpick61 runs in the same slot and on the same clock and jaw timeline; its body slots 55:61 are zeroed (it was
  trained with them zero, without a jaw or an object).
  Ankle lean: +LEAN rad on the right ankle, -LEAN on the left (model sign, + = body leans forward; bend_feasibility.py),
  added to the skill's goals and hidden from it (its ankle readings and last actions minus the lean, as walk_brain
  hides yaw_off), with the matching IMU offset: trim + degrees(LEAN), so the policy reads the stance it was trained in.
Episode classes (exclusive, in this order): fell_before_skill, fell_back, fell_forward, fell_side (trunk tilt over
60 deg, the KY fall line, after the switch; direction from trunk pitch / roll at that tick), brain_stop (wired guard,
no fall), head_strike (Q1: jaw_soft at 10 N or more, another head geom over 1 N; Q0 was any over 1 N), no_handback, dropped
(ball not between the beak halves at the end: brain_sim_check held = jaw and upper beak both touching, off the floor,
lifted over 1 cm), unsteady (no 1 s window within 2 deg of the pre-switch stance tilt and |gyro| < 0.3 after the
hand-back), completed.

  python3 q1_pick_judge.py --smoke [--policy NAME=PATH]      2 episodes, <NAME>_w918_t0
  python3 q1_pick_judge.py --sweep --policy NAME=PATH [--policy ...] [--seeds dev|heldout] [--episodes 64]
                           [--only CELL,...] [--workers 8]   13 cells per policy, then the combine
  python3 q1_pick_judge.py --combine out/<run>               the table (q1_result.txt / .json in the run folder)
"""
import argparse
import contextlib
import io
import json
import math
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIM = HERE.parents[2]  # microduck-sim
REPO = Path(os.environ.get("Q0_REPO", SIM / "microduck_rl")).resolve()  # AWS: the unpacked team repo
CMU = REPO / "cmu"
MAC = CMU / "mac"
S3_DIR = Path(os.environ.get("Q0_S3_DIR", CMU / "deploy/runs/bw-s3-wh2-skills/models"))
OVERLAY = CMU / "whole/runtime-overlay/models"
LEAN = 0.11
TRIMS = (0, 2, 6, 10, 14)
EPISODES = 64
SEED_SETS = {"dev": 1000, "heldout": 500000}  # dev: Q0 used 1000-1031; heldout: never used by Q0
Q0_SEEDS = (1000, 1031)
JAW_SOFT_BODY = "jaw_soft"
JAW_SOFT_HARD_N = 10.0  # rescore_q0.py: Q0 bite-window first contacts 168/169 under 6 N; late hits (>= 2.4 s) 12-59 N
DEFAULT_POLICY = "seepick61"
SP_AT = 3.0
SP_AFTER = 5.0
BALL_X = 0.085
Y_JITTER = 0.03
FALL_DEG = 60.0
HEAD_FORCE_N = 1.0
BEAK_R = 0.03  # m from the mouth_tip site: head-mesh floor contacts nearer than this are the beak, not a head strike
SP_FLAGS = ["--stand-s", "0", "--walk-at", "1", "--walk-s", "0", "--wired-guards", "--sp-at", str(SP_AT),
            "--sp-cone", "elliptic", "--sp-impratio", "10", "--sp-shape", "ball", "--sp-size", "0.012",
            "--sp-after", str(SP_AFTER)]
CLASSES = ("fell_before_skill", "fell_back", "fell_forward", "fell_side", "brain_stop", "head_strike", "no_handback",
           "dropped", "unsteady", "completed")


PLACES = ("near", "far")  # near: x 0.085, |y| <= 0.03; far: approach.py's real stops, x U[0.11, 0.15], y U[-0.04, 0.04]
FAR_X, FAR_Y = (0.11, 0.15), 0.04  # 2026-11-27 live arrivals x 0.113-0.149, y -0.037..+0.028 (approach_stops_20261127.json)


CONTROL_VARIANT = "battery-20261104-w-20261124"  # Q0's 650 mAh control body (q0_pick_replay.py)
# Q0's old-body control cells and its 918 g groundpick61 control, each with Q0's own policy file (runtime overlay);
# run only when named in --only
CONTROL_CELLS = [dict(name=f"{pol}_b650_t0{sfx}", policy=pol, body="b650", trim=0.0, lean=0.0, place=place, control=True)
                 for place, sfx in (("near", ""), ("far", "_far")) for pol in ("groundpick61", "seepick61")] + [
    dict(name="groundpick61_w918_t0", policy="groundpick61", body="w918", trim=0.0, lean=0.0, place="near", control=True)]


def cells(policies=(DEFAULT_POLICY,), controls=False):
    out = []
    for place in PLACES:
        sfx = "" if place == "near" else "_far"
        for pol in policies:
            for t in TRIMS:
                out.append(dict(name=f"{pol}_w918_t{t}{sfx}", policy=pol, body="w918", trim=float(t), lean=0.0,
                                place=place))
            out.append(dict(name=f"{pol}_w918_lean011{sfx}", policy=pol, body="w918",
                            trim=round(math.degrees(LEAN), 3), lean=LEAN, place=place))
            if place == "near":  # the lean alone, IMU pitch offset at its default: separates lean011's two parts
                out.append(dict(name=f"{pol}_w918_leanonly", policy=pol, body="w918", trim=0.0, lean=LEAN, place=place))
    if controls:
        names = {c["name"] for c in out}
        out += [dict(c) for c in CONTROL_CELLS if c["name"] not in names]
    return out


def add_control_policies(pols, todo):
    """Control cells judge Q0's own files (runtime overlay <policy>.onnx); a --policy of the same name must be that file."""
    for c in todo:
        if not c.get("control"):
            continue
        src = (OVERLAY / f"{c['policy']}.onnx").resolve()
        if c["policy"] in pols and pols[c["policy"]] != src:
            raise SystemExit(f"control cell {c['name']} needs {c['policy']}={src} (Q0's file); --policy gave "
                             f"{pols[c['policy']]}: run the controls in a separate call")
        pols.setdefault(c["policy"], src)
    return pols


def parse_policies(specs):
    """--policy NAME=PATH -> {NAME: Path}; no spec = the Q0 seepick61 file."""
    pols = {}
    for s in specs or [f"{DEFAULT_POLICY}={OVERLAY / 'seepick61.onnx'}"]:
        name, sep, path = s.partition("=")
        if not sep or not name or not path:
            raise SystemExit(f"--policy {s!r}: expected NAME=PATH")
        if not name.replace("_", "").replace("-", "").isalnum():
            raise SystemExit(f"--policy {s!r}: NAME may hold letters, digits, - and _ only (it names cells and folders)")
        if name in pols:
            raise SystemExit(f"--policy {name} given twice")
        p = Path(path).expanduser().resolve()
        if not p.is_file():
            raise SystemExit(f"--policy {name}: no file {p}")
        pols[name] = p
    return pols


def check_onnx(name, path):
    """The seepick61 slot takes 61 inputs and gives 14 outputs (walk_brain's 61-input layout)."""
    try:
        import onnxruntime as ort
    except ImportError:
        raise SystemExit("onnxruntime is needed to check --policy files; run with the microduck_rl venv python")
    sess = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    ins, outs = sess.get_inputs(), sess.get_outputs()
    n_in = ins[0].shape[-1] if ins and ins[0].shape else None
    n_out = outs[0].shape[-1] if outs and outs[0].shape else None
    if len(ins) != 1 or n_in != 61 or n_out != 14:
        raise SystemExit(f"--policy {name}={path}: inputs {[(i.name, i.shape) for i in ins]}, outputs "
                         f"{[(o.name, o.shape) for o in outs]}; the seepick61 slot needs one input of 61 and 14 outputs")
    return dict(inputs=[i.shape for i in ins], outputs=[o.shape for o in outs])


def seed_range(a):
    base = a.seed_base if a.seed_base is not None else SEED_SETS[a.seeds]
    lo, hi = base, base + a.episodes - 1
    if a.seeds == "heldout" and not (hi < Q0_SEEDS[0] or lo > Q0_SEEDS[1]):
        raise SystemExit(f"heldout seeds {lo}-{hi} overlap Q0's {Q0_SEEDS[0]}-{Q0_SEEDS[1]}")
    dev_lo = SEED_SETS["dev"]
    if a.seeds == "heldout" and not (hi < dev_lo or lo > dev_lo + 100000):
        raise SystemExit(f"heldout seeds {lo}-{hi} fall inside the dev band {dev_lo}-{dev_lo + 100000}")
    return lo, hi


# ------------------------------------------------------------------------------------------------------ skill gyro noise
# --skill-gyro-table: noisy_check.main's per-tick wrapper draws the gyro noise as nrng.normal(0, gsd, 3) with
# gsd = math.hypot(gyro_noise, gyro_noise_dq * rms) (microduck_rl cmu/simcheck/noisy_check.py, tick()). The judge swaps
# noisy_check's module global `math` for a proxy whose hypot, when called from that wrapper for gsd (the first hypot of
# the tick: `gsd` not yet bound in the caller's frame) while the brain is in seepick mode, returns the table's sd for the
# skill phase and the wrapper's own `rms` (true leg rms speed). Every other call, and every call outside the skill, is
# math.hypot. The draw count per tick is unchanged (3 normals), so the noise stream stays aligned with a plain run.
# Mode and phase are the brain's state when the tick starts (the previous tick's result): the switch tick and the
# hand-back tick each keep the earlier mode's noise.
SKILL_HOLD = (0.34, 0.40)  # seepick sp_phase: the jaw closes at the bottom (walk_brain SP_JAW close 0.34-0.40)


def skill_phase_name(sp_phase):
    """seepick sp_phase -> the robot-log phase whose noise applies: descent / hold / rise."""
    if sp_phase < SKILL_HOLD[0]:
        return "descent"
    return "hold" if sp_phase < SKILL_HOLD[1] else "rise"


def table_sd(table, sp_phase, rms):
    """The table's gyro sd (rad/s per axis) for a seepick phase and a leg rms speed."""
    edges, row = table["bin_edges"], table["sd"][skill_phase_name(sp_phase)]
    for k in range(len(row)):
        if rms < edges[k + 1]:
            return float(row[k])
    return float(row[-1])


def make_skill_math(table, real_math, tick_file, note=None):
    """A stand-in for noisy_check's `math` module: hypot() as described above, everything else from real_math.
    tick_file: noisy_check.__file__ (the caller frame must be its `tick`). note(sd) is called with each table sd."""
    import types

    proxy = types.ModuleType("math_skill_gyro")
    proxy.__dict__.update({k: v for k, v in vars(real_math).items() if not k.startswith("__")})
    tick_file = os.path.realpath(tick_file)

    def hypot(*xs):
        fr = sys._getframe(1)
        co = fr.f_code
        if co.co_name == "tick" and os.path.realpath(co.co_filename) == tick_file:
            loc = fr.f_locals
            brain = loc.get("self")
            if "gsd" not in loc and "rms" in loc and getattr(brain, "mode", None) == "seepick":
                sd = table_sd(table, float(brain.sp_phase), float(loc["rms"]))
                if note is not None:
                    note(sd)
                return sd
        return real_math.hypot(*xs)

    proxy.hypot = hypot
    return proxy


TRACE_JOINTS = ("right_hip_pitch", "right_knee", "right_ankle", "left_hip_pitch", "left_knee", "left_ankle")


# ------------------------------------------------------------------------------------------------------ worker side
def worker(job):
    """One episode in this process: patch the brain's skill call and add the per-tick probe, then run noisy_check."""
    import numpy as np
    try:  # walk_wired imports pyserial for the robot's port; the sim never opens one (the AWS venv lacks it)
        if os.environ.get("Q0_STUB_SERIAL"):
            raise ImportError
        import serial  # noqa: F401
    except ImportError:
        import types
        sys.modules["serial"] = types.ModuleType("serial")
    sys.path.insert(0, str(MAC))
    import walk_brain
    import brain_sim_check as bsc
    sys.path.insert(0, str(CMU / "simcheck"))
    import noisy_check

    order = walk_brain.OBSERVATION_DOF_ORDER
    ra, la = order.index("right_ankle"), order.index("left_ankle")
    c, s = math.cos(math.radians(job["trim"])), math.sin(math.radians(job["trim"]))
    lean, zero_body = job["lean"], job["policy"] == "groundpick61"
    orig = walk_brain.Brain.run_policy

    def run_policy(self, policy, obs):
        if policy != "seepick":
            return orig(self, policy, obs)
        o = np.array(obs, dtype=np.float32).copy()
        if zero_body:
            o[55:61] = 0.0
        if job["trim"]:
            for i in (0, 3):
                x, z = float(o[i]), float(o[i + 2])
                o[i], o[i + 2] = c * x + s * z, -s * x + c * z
        if lean:
            o[6 + ra] -= lean
            o[6 + la] += lean
            o[34 + ra] -= lean
            o[34 + la] += lean
        a = np.array(orig(self, policy, o), dtype=np.float32).copy()
        if lean:
            a[ra] += lean
            a[la] -= lean
        return a

    walk_brain.Brain.run_policy = run_policy

    class Probe:
        done = False

        def setup(self, m, d, sp, args, trunk):
            import mujoco
            self.m, self.d, self.trunk, self.sp = m, d, trunk, sp
            self.floor = m.geom("floor").id
            beak = {m.geom("jaw_plate_collision").id, m.geom("upper_beak_collision").id}
            self.head = set(sp.head_geoms) - beak
            self.head_names = sorted({m.geom(g).name or f"g{g}" for g in self.head})
            soft = m.body(JAW_SOFT_BODY).id
            self.soft = {g for g in self.head if int(m.geom_bodyid[g]) == soft}
            self.f6 = np.zeros(6)
            self.mj = mujoco
            self.t60 = self.dir60 = self.pitch60 = None
            self.strike_t, self.strike_geom, self.strike_n = None, None, 0.0
            # Q0's first contact (any head geom over 1 N, beyond BEAK_R): kept so the old rule can be read beside the new
            self.any_t, self.any_geom, self.any_n, self.any_tip_mm = None, None, 0.0, None
            self.soft_peak_n, self.soft_peak_t, self.soft_ticks = 0.0, None, 0
            self.max_tilt_skill = 0.0
            self.pitch_min = 99.0
            self.tip = m.site("mouth_tip").id
            self.min_tip_r, self.strike_tip_mm = 9.9, None

        def want(self, t, want, brain):
            return want

        def after(self, t, brain, info, tilt):
            if t < SP_AT - 1e-9:
                if tilt > FALL_DEG and self.t60 is None:
                    self.t60, self.dir60 = round(t - SP_AT, 2), "before_skill"
                return
            R = self.d.xmat[self.trunk].reshape(3, 3)
            pitch = -math.degrees(math.asin(max(-1.0, min(1.0, float(R[2, 0])))))
            roll = math.degrees(math.atan2(float(R[2, 1]), float(R[2, 2])))
            if self.t60 is None:
                self.max_tilt_skill = max(self.max_tilt_skill, tilt)
                self.pitch_min = min(self.pitch_min, pitch)
                if tilt > FALL_DEG:
                    self.t60, self.pitch60 = round(t - SP_AT, 2), round(pitch, 1)
                    self.dir60 = "side" if abs(roll) > abs(pitch) else ("backward" if pitch < 0 else "forward")
                    self.mode60 = brain.mode
            if self.t60 is None:  # Q1: every tick up to a fall (Q0 stopped at the first contact over 1 N)
                d = self.d
                soft_tick = False
                for i in range(d.ncon):
                    g1, g2 = d.contact[i].geom1, d.contact[i].geom2
                    if (g1 == self.floor and g2 in self.head) or (g2 == self.floor and g1 in self.head):
                        self.mj.mj_contactForce(self.m, d, i, self.f6)
                        # the head mesh's own front is the beak: a contact within BEAK_R of the mouth tip is the beak
                        # scooping the ball, not a strike (forehead / head shell is farther back)
                        tip_r = float(np.linalg.norm(d.contact[i].pos - d.site_xpos[self.tip]))
                        self.min_tip_r = min(self.min_tip_r, tip_r)
                        fn = float(self.f6[0])
                        if fn <= HEAD_FORCE_N or tip_r <= BEAK_R:
                            continue
                        g = g2 if g1 == self.floor else g1
                        tag = f"{self.m.geom(g).name or 'g%d' % g}@{self.m.body(int(self.m.geom_bodyid[g])).name}"
                        ts = round(t - SP_AT, 2)
                        if self.any_t is None:
                            self.any_t, self.any_geom, self.any_n = ts, tag, round(fn, 2)
                            self.any_tip_mm = round(tip_r * 1000, 1)
                        if g in self.soft:
                            soft_tick = True
                            if fn > self.soft_peak_n:
                                self.soft_peak_n, self.soft_peak_t = fn, ts
                        hard = fn >= JAW_SOFT_HARD_N if g in self.soft else True
                        if hard and self.strike_t is None:
                            self.strike_tip_mm = round(tip_r * 1000, 1)
                            self.strike_t, self.strike_geom, self.strike_n = ts, tag, round(fn, 2)
                self.soft_ticks += soft_tick

    probe = Probe()
    bsc.STORY = probe
    if job.get("skill_gyro_table"):
        noisy_check.math = make_skill_math(job["skill_gyro_table"], math, noisy_check.__file__)
    trace = [] if job.get("trace_path") else None
    if trace is not None:  # read-only wrapper inside noisy_check's (installed first, so noisy's `orig` is this one)
        brain_tick = walk_brain.Brain.tick
        jix = [walk_brain.NAMES.index(n) for n in TRACE_JOINTS]

        def traced_tick(self, *args, **kw):
            # The trace must never change or break the episode: the brain's own tick runs first with the caller's
            # arguments untouched, and any error while recording is kept as one trace row instead of being raised.
            mode0, ph0 = self.mode, float(getattr(self, "sp_phase", 0.0))
            out = brain_tick(self, *args, **kw)
            try:
                record_tick(self, mode0, ph0, out, *args)
            except Exception as err:  # noqa: BLE001
                if not trace or "trace_error" not in trace[-1]:
                    trace.append(dict(trace_error=f"{type(err).__name__}: {err}"))
            return out

        def record_tick(self, mode0, ph0, out, want, t, pos_t, vel_t, quat, gyro, imu_valid, *rest):
            nz = sys._getframe(2).f_locals  # noisy_check tick: rms, gsd
            bs = sys._getframe(3).f_locals  # brain_sim_check main: g_sensor = the gyro before the noise
            goal, kp, info = out
            d, m = probe.d, probe.m
            R = d.xmat[probe.trunk].reshape(3, 3)
            true_q = []
            for n in TRACE_JOINTS:
                try:
                    true_q.append(round(float(d.qpos[m.joint(n).qposadr[0]]), 4))
                except (KeyError, IndexError):
                    true_q.append(None)
            g = goal or {}
            trace.append(dict(
                t=round(float(t), 3), mode=mode0, mode_after=self.mode, sp_phase=round(ph0, 4),
                skill_phase=skill_phase_name(ph0) if mode0 == "seepick" else None,
                gyro_true=[round(float(x), 5) for x in bs.get("g_sensor", (np.nan,) * 3)],
                gyro_noisy=[round(float(x), 5) for x in gyro], gyro_sd=round(float(nz.get("gsd", np.nan)), 5),
                leg_rms=round(float(nz.get("rms", np.nan)), 4),
                grav=[round(float(x), 5) for x in (info.get("gb") or (np.nan,) * 3)],
                trunk_pitch_deg=round(-math.degrees(math.asin(max(-1.0, min(1.0, float(R[2, 0]))))), 2),
                servo_fresh=bool(imu_valid),  # brain_sim_check passes the servo-read flag in this slot
                joints=list(TRACE_JOINTS),
                goal=[round(float(g[n]), 4) if n in g else None for n in TRACE_JOINTS],
                pos_read=[round(float(walk_brain.to_model(n, pos_t[k])), 4) for n, k in zip(TRACE_JOINTS, jix)],
                pos_true=true_q))

        walk_brain.Brain.tick = traced_tick
    rng = np.random.default_rng(job["seed"])
    if job.get("place", "near") == "far":
        bx, dy = float(rng.uniform(*FAR_X)), float(rng.uniform(-FAR_Y, FAR_Y))
    else:
        bx, dy = BALL_X, float(rng.uniform(-Y_JITTER, Y_JITTER))
    sys.argv = [str(CMU / "simcheck/noisy_check.py")] + job["flags"] + [
        "--models", job["models"], "--seed", str(job["seed"]), "--sp-offset", f"{bx - 0.087:.4f}", f"{dy:.4f}"]
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        noisy_check.main()
    row = json.loads([x for x in buf.getvalue().splitlines() if x.strip()][-1])
    sp = row.get("seepick") or {}
    post = sp.get("post_handback") or {}
    end = sp.get("at_end") or {}
    hb_t = sp.get("handback_from_switch_s")
    fell_t = row.get("fell_at")
    e = dict(seed=job["seed"], ball_x=round(bx, 4), dy=round(dy, 4), t60=probe.t60, dir60=probe.dir60, pitch60=probe.pitch60,
             mode60=getattr(probe, "mode60", None), sim_fell_at=fell_t, sim_fall_dir=row.get("fall_dir"),
             guard_stop=row.get("guard_stop_at"), guard_why=row.get("guard_why"), handback_s=hb_t,
             held_handback=bool((sp.get("at_handback") or {}).get("held")), held_end=bool(end.get("held")),
             end_lift_m=end.get("lift_m"), stable_after_s=post.get("stable_after_s"), peak_tilt_post=post.get("peak_tilt"),
             max_tilt_skill=round(probe.max_tilt_skill, 1), pitch_min=round(probe.pitch_min, 1),
             head_strike_t=probe.strike_t, head_strike_geom=probe.strike_geom, head_strike_n=probe.strike_n, head_strike_tip_mm=probe.strike_tip_mm,
             head_floor_min_tip_mm=round(probe.min_tip_r * 1000, 1) if probe.min_tip_r < 9 else None,
             head_any_t=probe.any_t, head_any_geom=probe.any_geom, head_any_n=probe.any_n, head_any_tip_mm=probe.any_tip_mm,
             jaw_soft_peak_n=round(probe.soft_peak_n, 2), jaw_soft_peak_t=probe.soft_peak_t,
             jaw_soft_ticks=probe.soft_ticks, jaw_soft_hard_n=JAW_SOFT_HARD_N,
             first_pinched_t=(sp.get("events") or {}).get("first_pinched_t"),
             beak_floor_max_n=(sp.get("events") or {}).get("beak_floor_force_max_n"),
             body=row.get("model"), head_geoms=probe.head_names)
    if e["t60"] is None and fell_t is not None:  # down by trunk height without passing 60 deg
        e["t60"], e["dir60"] = round(fell_t - SP_AT, 2), {"backward": "backward", "forward": "forward"}.get(
            row.get("fall_dir"), "side")
    if e["dir60"] == "before_skill" or (e["t60"] is not None and e["t60"] < 0):
        cls = "fell_before_skill"
    elif e["t60"] is not None:
        cls = {"backward": "fell_back", "forward": "fell_forward"}.get(e["dir60"], "fell_side")
    elif e["guard_stop"] is not None:
        cls = "brain_stop"
    elif e["head_strike_t"] is not None:
        cls = "head_strike"
    elif hb_t is None:
        cls = "no_handback"
    elif not e["held_end"]:
        cls = "dropped"
    elif e["stable_after_s"] is None:
        cls = "unsteady"
    else:
        cls = "completed"
    e["cls"] = cls
    # the same test with head contact left out (the head-mesh floor contacts sit 43-51 mm behind the mouth tip at the
    # pinch, smoke 2026-11-27: chin or forehead, not resolved), reported beside the strict count
    e["completed_no_head_rule"] = cls == "completed" or (cls == "head_strike" and hb_t is not None and e["held_end"]
                                                          and e["stable_after_s"] is not None)
    # Q0's rule (any head contact over 1 N is a strike), for the line-by-line comparison with q0_result.txt
    e["completed_q0_rule"] = cls == "completed" and e["head_any_t"] is None
    e["fall_in_skill"] = e["t60"] is not None and e["t60"] >= 0 and (hb_t is None or e["t60"] <= hb_t)
    if trace is not None:
        try:  # a trace that cannot be written never costs the episode its result
            with open(job["trace_path"], "w") as f:
                for x in trace:
                    f.write(json.dumps(x, default=str) + "\n")
            e["trace"] = os.path.basename(job["trace_path"])
        except Exception as err:  # noqa: BLE001
            e["trace_error"] = f"{type(err).__name__}: {err}"
    print(json.dumps(e))


# ------------------------------------------------------------------------------------------------------ driver side
def q0_bam_friction_scale():
    """The BAM friction scale Q0 ran with: what sim_suite.base_flags puts after --bam-friction-scale (1.25 today)."""
    sys.path.insert(0, str(CMU / "simcheck"))
    import sim_suite
    base = sim_suite.base_flags(str(CMU / "robot-condition.json"))
    return float(base[base.index("--bam-friction-scale") + 1])


def cell_imu_pitch(rec):
    """The sim IMU mount angle (deg) a cell record was run at; a record without the key was run at 0.0."""
    return float(rec.get("imu_pitch_deg", 0.0))


def imu_mount_phrase(deg):
    return f"sim IMU mounted at {float(deg):g} deg pitch (brain trim 4.0)"


def flags_for(body, out, bam_friction_scale=None, imu_pitch=None):
    """brain_sim_check flags: Q0's (q0_pick_replay.flags_for) for the 918 g body and the 650 mAh control body; with
    bam_friction_scale set, its value replaces sim_suite's --bam-friction-scale (every other flag unchanged); with
    imu_pitch set, --imu-pitch <deg> is added (not set = no flag, brain_sim_check's 0.0)."""
    sys.path.insert(0, str(CMU / "simcheck"))
    import sim_suite
    base = sim_suite.base_flags(str(CMU / "robot-condition.json"))
    if bam_friction_scale is not None:
        base[base.index("--bam-friction-scale") + 1] = str(float(bam_friction_scale))
    if body == "w918":
        var = sim_suite.variant_flags("current")
    elif body == "b650":  # exactly as q0_pick_replay.flags_for
        var = sim_suite.variant_flags(CONTROL_VARIANT)
        # the KY rebuilt 650 mAh manifest carries no visual_variant; its pack is the 2026-11-04 650 mAh backpack, so a
        # copy with visual_variant battery-20261104 (masses unchanged) goes to the run folder
        i = var.index("--manifest")
        man = json.loads(Path(var[i + 1]).read_text())
        man["visual_variant"] = "battery-20261104"
        cp = out / "manifests" / f"{CONTROL_VARIANT}.json"
        cp.parent.mkdir(parents=True, exist_ok=True)
        cp.write_text(json.dumps(man, indent=1))
        var[i + 1] = str(cp)
        i = var.index("--historical-model")
        var[i + 1] = "Q0 control cell: the 650 mAh body the robot held its bend and pick on (2026-11-02..11-17)"
    else:
        raise SystemExit(f"body {body}: q1_pick_judge runs the current 918 g model and the 650 mAh control body only")
    ip = [] if imu_pitch is None else ["--imu-pitch", str(float(imu_pitch))]
    return ["--model", "asbuilt"] + var + base + SP_FLAGS + ip


def models_dir(out, policy, src):
    d = out / "models" / policy
    d.mkdir(parents=True, exist_ok=True)
    for slot in ("walk61.onnx", "stand61.onnx"):
        shutil.copyfile(S3_DIR / "walk61.onnx", d / slot)
    shutil.copyfile(src, d / "seepick61.onnx")
    return d


def sha8(p):
    import hashlib
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()[:8]


def summarise(eps):
    s = {k: sum(e["cls"] == k for e in eps) for k in CLASSES}
    back = sorted(e["t60"] for e in eps if e["cls"] == "fell_back")
    back_skill = [e for e in eps if e["cls"] == "fell_back" and e["fall_in_skill"]]
    s.update(n=len(eps), backward_falls=len(back), backward_skill_falls=len(back_skill),
             backward_fall_t_median=back[len(back) // 2] if back else None,
             backward_fall_t_range=[back[0], back[-1]] if back else None,
             held_at_handback=sum(e["held_handback"] for e in eps), held_at_end=sum(e["held_end"] for e in eps),
             head_strikes=sum(e["head_strike_t"] is not None for e in eps),
             completed_no_head_rule=sum(e["completed_no_head_rule"] for e in eps),
             completed_q0_rule=sum(e["completed_q0_rule"] for e in eps),
             head_contacts_q0_rule=sum(e["head_any_t"] is not None for e in eps),
             jaw_soft_peak_n_max=max((e["jaw_soft_peak_n"] for e in eps), default=0.0),
             jaw_soft_below_hard=sum(0 < e["jaw_soft_peak_n"] < JAW_SOFT_HARD_N for e in eps),
             handback_s_median=sorted(e["handback_s"] for e in eps if e["handback_s"] is not None)[
                 sum(e["handback_s"] is not None for e in eps) // 2] if any(e["handback_s"] is not None for e in eps)
             else None)
    return s


def heartbeat(out, state, done, total, note):
    (out / "heartbeat.json").write_text(json.dumps(dict(state=state, cells_done=done, cells_total=total, note=note,
                                                        updated=time.strftime("%Y-%m-%dT%H:%M:%S%z"))))


def run_cells(a, todo, out, pols):
    py = sys.executable
    env = dict(os.environ, MICRODUCK_IMU_PITCH_TRIM="4.0", PYTHONUNBUFFERED="1")
    (out / "cells").mkdir(parents=True, exist_ok=True)
    (out / "logs").mkdir(parents=True, exist_ok=True)
    seed_lo, seed_hi = seed_range(a)
    mdirs = {p: models_dir(out, p, pols[p]) for p in {c["policy"] for c in todo}}
    pinfo = {p: dict(path=str(pols[p]), sha256_8=sha8(pols[p])) for p in mdirs}
    bfs = q0_bam_friction_scale() if a.bam_friction_scale is None else float(a.bam_friction_scale)
    ipd = 0.0 if a.imu_pitch is None else float(a.imu_pitch)
    sgt = None  # --skill-gyro-table: path, sha256 and the table itself (sent to every worker)
    if a.skill_gyro_table:
        import hashlib
        p = Path(a.skill_gyro_table).expanduser().resolve()
        tab = json.loads(p.read_text())
        if len(tab["bin_edges"]) - 1 != len(tab["sd"]["descent"]) or set(tab["sd"]) != {"descent", "hold", "rise"} or \
                any(len(v) != len(tab["sd"]["descent"]) for v in tab["sd"].values()):
            print(f"FAILED: {p} needs sd.descent / hold / rise with one value per bin of bin_edges", flush=True)
            return 1
        sgt = dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest(), table=tab)
    heartbeat(out, "RUNNING", 0, len(todo), "started")
    t_all = time.time()
    for k, c in enumerate(todo):
        path = out / "cells" / f"{c['name']}.json"
        if path.exists() and not a.redo:
            old = json.loads(path.read_text())
            if old.get("seeds") != [seed_lo, seed_hi] or (old.get("policy") or {}).get("sha256_8") != \
                    pinfo[c["policy"]]["sha256_8"]:
                print(f"FAILED {c['name']}: {path} holds seeds {old.get('seeds')} / policy {old.get('policy')}, not "
                      f"{[seed_lo, seed_hi]} / {pinfo[c['policy']]}; use another --run or --redo", flush=True)
                return 1
            if float(old.get("bam_friction_scale", q0_bam_friction_scale())) != bfs:
                print(f"FAILED {c['name']}: {path} was run at BAM friction scale {old.get('bam_friction_scale')}, not "
                      f"{bfs}; use another --run or --redo", flush=True)
                return 1
            if cell_imu_pitch(old) != ipd:
                print(f"FAILED {c['name']}: {path} was run with the sim IMU at {cell_imu_pitch(old):g} deg pitch, not "
                      f"{ipd:g}; use another --run or --redo", flush=True)
                return 1
            if (old.get("skill_gyro_table") or {}).get("sha256") != (sgt or {}).get("sha256"):
                print(f"FAILED {c['name']}: {path} was run with skill gyro table {old.get('skill_gyro_table')}, not "
                      f"{None if sgt is None else {k: sgt[k] for k in ('path', 'sha256')}}; use another --run or --redo",
                      flush=True)
                return 1
            continue
        flags = flags_for(c["body"], out, bfs, a.imu_pitch)
        jobs = [dict(c, seed=seed_lo + i, flags=flags, models=str(mdirs[c["policy"]])) for i in range(a.episodes)]
        for i, job in enumerate(jobs):
            if sgt is not None:
                job["skill_gyro_table"] = sgt["table"]
            if i < a.trace:
                job["trace_path"] = str(out / "cells" / f"{c['name']}_trace_s{job['seed']}.jsonl")
        t0 = time.time()

        def one(job):
            r = subprocess.run([py, str(Path(__file__).resolve()), "--worker", json.dumps(job)], capture_output=True,
                               text=True, env=env, cwd=str(REPO))
            with open(out / "logs" / f"{c['name']}_s{job['seed']}.err", "w") as f:
                f.write(r.stderr[-4000:])
            try:
                return json.loads(r.stdout.strip().splitlines()[-1])
            except (IndexError, ValueError):
                return dict(seed=job["seed"], cls="error", error=(r.stderr or r.stdout)[-800:])

        with ThreadPoolExecutor(a.workers) as ex:
            eps = list(ex.map(one, jobs))
        bad = [e for e in eps if e.get("cls") == "error"]
        if bad:
            heartbeat(out, "FAILED", k, len(todo), f"{c['name']}: {len(bad)} episodes failed: {bad[0]['error'][-300:]}")
            print(f"FAILED {c['name']}: {bad[0]['error']}", flush=True)
            return 1
        rec = dict(cell=c, flags=flags, sp_at=SP_AT, sp_after=SP_AFTER, seeds=[seed_lo, seed_hi],
                   seed_set=a.seeds if a.seed_base is None else f"custom:{a.seed_base}", policy=pinfo[c["policy"]],
                   jaw_soft_hard_n=JAW_SOFT_HARD_N, bam_friction_scale=bfs,
                   bam_friction_scale_source="--bam-friction-scale" if a.bam_friction_scale is not None
                   else "sim_suite.base_flags (Q0)", imu_pitch_deg=ipd, episodes=eps, summary=summarise(eps),
                   wall_s=round(time.time() - t0, 1), time=time.strftime("%Y-%m-%dT%H:%M:%S"))
        if sgt is not None:  # keys only with the option, so a plain run's cell JSON keeps its old form
            rec["skill_gyro_table"] = dict(option=a.skill_gyro_table, path=sgt["path"], sha256=sgt["sha256"],
                                           hold_phase=list(SKILL_HOLD))
        if a.trace:
            rec["trace_episodes"] = min(a.trace, a.episodes)
        path.write_text(json.dumps(rec, indent=1))
        s = rec["summary"]
        print(f"{time.strftime('%H:%M:%S')} {c['name']}: completed {s['completed']}/{s['n']}, backward falls "
              f"{s['backward_falls']} (median {s['backward_fall_t_median']} s), classes "
              f"{ {x: s[x] for x in CLASSES if s[x]} } ({rec['wall_s']} s)", flush=True)
        heartbeat(out, "RUNNING", k + 1, len(todo), f"{c['name']} done")
    heartbeat(out, "DONE", len(todo), len(todo), f"all cells, {round(time.time() - t_all)} s")
    return 0


def combine(d, out_txt, out_json):
    recs = {json.loads(p.read_text())["cell"]["name"]: json.loads(p.read_text()) for p in sorted(Path(d).glob(
        "cells/*.json"))}
    pols = list(dict.fromkeys(r["cell"]["policy"] for r in recs.values() if not r["cell"].get("control")))
    seeds = sorted({(tuple(r["seeds"]), r.get("seed_set")) for r in recs.values()})
    pinfo = {r["cell"]["policy"]: r.get("policy") for r in recs.values()}
    bfs = sorted({r.get("bam_friction_scale", q0_bam_friction_scale()) for r in recs.values()})
    bodies = sorted({r["cell"].get("body", "w918") for r in recs.values()})
    imu_mount = ", ".join(imu_mount_phrase(x) for x in sorted({cell_imu_pitch(r) for r in recs.values()}) or [0.0])
    lines = [f"Q1 pick judge ({time.strftime('%Y-%m-%d %H:%M')}), {d}: pick policies in the seepick61 slot {pinfo}, brain "
             f"sim (noisy_check -> brain_sim_check seepick mode), robot conditions, {imu_mount}, BAM friction scale "
             f"{bfs} (Q0: "
             f"{q0_bam_friction_scale():g}), S3 stand slot, bodies {bodies} (w918 = current 918 g, b650 = {CONTROL_VARIANT}), ball near "
             f"x {BALL_X} |y| <= {Y_JITTER} / far x {FAR_X} |y| <= {FAR_Y}, {SP_AFTER} s under S3 after the hand-back; "
             f"seeds {seeds}; head rule: {JAW_SOFT_BODY} >= {JAW_SOFT_HARD_N:g} N, other head geoms > {HEAD_FORCE_N:g} N; "
             f"classes in order: {', '.join(CLASSES)}"]
    sgts = sorted({json.dumps(r.get("skill_gyro_table"), sort_keys=True) for r in recs.values()})
    if any(s != "null" for s in sgts):  # header unchanged for runs without the option
        lines[0] += ("; skill gyro noise (seepick mode, sp_phase descent < 0.34 <= hold < 0.40 <= rise): "
                     + ", ".join("walking model" if s == "null" else
                                 f"--skill-gyro-table {json.loads(s)['option']} sha256 {json.loads(s)['sha256']}"
                                 for s in sgts))
    rows = []
    for c in cells(pols, controls=True):
        r = recs.get(c["name"])
        if r is None:
            if not c.get("control"):  # control cells are listed only when run
                lines.append(f"{c['name']:26s} MISSING")
            continue
        s = r["summary"]
        rows.append(dict(name=c["name"], cell=c, summary=s))
        cls = " ".join(f"{x}={s[x]}" for x in CLASSES if s[x])
        lines.append(f"{c['name']:26s} trim {c['trim']:+5.2f} lean {c['lean']:.2f}: completed {s['completed']:2d}/"
                     f"{s['n']}, backward falls {s['backward_falls']:2d}/{s['n']} (in skill {s['backward_skill_falls']}),"
                     f" median {s['backward_fall_t_median']} s range {s['backward_fall_t_range']}; held at hand-back "
                     f"{s['held_at_handback']}, at end {s['held_at_end']}; head strikes {s['head_strikes']} (completed without the head "
                     f"rule {s['completed_no_head_rule']}); {cls}"
                     f" | Q0 head rule: completed {s.get('completed_q0_rule')}, head contacts {s.get('head_contacts_q0_rule')};"
                     f" jaw_soft peak max {s.get('jaw_soft_peak_n_max')} N, episodes with soft contact only "
                     f"{s.get('jaw_soft_below_hard')}")
    get = lambda n: (recs.get(n) or {}).get("summary")  # noqa: E731
    verdict = dict()
    for pol in pols:
        key = {k: get(f"{pol}_w918_{k}") for k in ("t0", "t0_far", "lean011", "lean011_far", "leanonly")}
        pv = {k: (None if s is None else dict(completed=s["completed"], n=s["n"], backward=s["backward_falls"],
                                              held_end=s["held_at_end"])) for k, s in key.items()}
        best = {}
        for place in PLACES:
            b = max((r for r in rows if r["cell"]["policy"] == pol and r["cell"].get("place", "near") == place),
                    key=lambda r: (r["summary"]["completed"], -r["summary"]["backward_falls"]), default=None)
            best[place] = None if b is None else dict(name=b["name"], completed=b["summary"]["completed"],
                                                      backward=b["summary"]["backward_falls"])
        verdict[pol] = dict(key_cells=pv, best_cell=best)
        lines.append(f"{pol}: " + "; ".join(f"{k} " + ("MISSING" if v is None else f"completed {v['completed']}/{v['n']}"
                                                         f" back {v['backward']} held at end {v['held_end']}")
                                           for k, v in pv.items()) + f"; best cell by completed then fewest backward "
                     f"falls: {best}")
    Path(out_txt).write_text("\n".join(lines) + "\n")
    Path(out_json).write_text(json.dumps(dict(dir=str(d), imu_mount=imu_mount, verdict=verdict, rows=rows), indent=1))
    print("\n".join(lines))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--worker", default=None, help=argparse.SUPPRESS)
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--combine", default=None)
    ap.add_argument("--policy", action="append", default=[], metavar="NAME=PATH",
                    help="ONNX file (61 inputs, 14 outputs) judged in the seepick61 slot; repeatable; default "
                         "seepick61=<runtime overlay>/seepick61.onnx")
    ap.add_argument("--only", default="", help="comma-separated cell names")
    ap.add_argument("--episodes", type=int, default=EPISODES, help=f"episodes per cell (default {EPISODES})")
    ap.add_argument("--seeds", choices=sorted(SEED_SETS), default="dev",
                    help="dev: from 1000 (Q0's 1000-1031 first), for choosing a save; heldout: from 500000 (never used "
                         "by Q0), for the verdict")
    ap.add_argument("--seed-base", type=int, default=None, help="first seed, overriding the set's base")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--run", default=None, help="run folder name (default bw-q1-<seeds>)")
    ap.add_argument("--redo", action="store_true")
    ap.add_argument("--bam-friction-scale", type=float, default=None, metavar="X",
                    help="BAM friction scale for every cell (brain_sim_check --bam-friction-scale: Coulomb, Stribeck and "
                         "load friction of every servo times X); default = Q0's value from sim_suite.base_flags (1.25); "
                         "recorded in each cell JSON and the result header. Rise replay fit: "
                         "q0-20261127/rise-replay/fit.txt")
    ap.add_argument("--imu-pitch", type=float, default=None, metavar="DEG",
                    help="sim IMU mount angle for every cell (brain_sim_check --imu-pitch DEG); default not passed = 0.0; "
                         "the brain trim stays 4.0; recorded in each cell JSON (imu_pitch_deg) and the result header")
    ap.add_argument("--skill-gyro-table", default=None, metavar="PATH",
                    help="while the brain is in seepick mode, gyro noise sd per axis from this table (phase of the skill "
                         "x leg rms speed bin; bend-conditions/skill_gyro_table.json = the robot's bend logs) instead of "
                         "noisy_check's walking model; before the switch and after the hand-back the walking model; "
                         "path and sha256 go into each cell JSON and the result header; default off")
    ap.add_argument("--trace", type=int, default=0, metavar="N",
                    help="per-tick trace (JSONL beside the cell file, cells/<cell>_trace_s<seed>.jsonl) of the first N "
                         "episodes of each cell: time, mode, skill phase, true and noisy gyro, injected gyro sd, gravity "
                         "reading, trunk pitch, leg rms speed, hip pitch / knee / ankle goals, read and true positions")
    ap.add_argument("--out-root", default=str(HERE / "out"), help="where out/<run> goes (AWS: $OUT)")
    a = ap.parse_args()
    if a.trace < 0:
        ap.error("--trace must be 0 or more")
    if a.worker:
        return worker(json.loads(a.worker))
    if a.combine:
        return combine(Path(a.combine), Path(a.combine) / "q1_result.txt", Path(a.combine) / "q1_result.json")
    if a.episodes < 1:
        ap.error("--episodes must be at least 1")
    run = a.run or f"bw-q1-{a.seeds}"
    if a.smoke or a.sweep:
        pols = parse_policies(a.policy)
        for name, p in pols.items():
            check_onnx(name, p)
        checked = list(pols)
    if a.smoke:
        out = Path(a.out_root) / f"{run}-smoke"
        a.episodes = 2
        first = next(iter(pols))
        name = f"{first}_w918_t0"
        rc = run_cells(a, [c for c in cells(list(pols)) if c["name"] == name], out, pols)
        r = json.loads((out / f"cells/{name}.json").read_text()) if rc == 0 else None
        if r:
            print(json.dumps(r["summary"]))
            for e in r["episodes"]:
                print({k: e[k] for k in ("seed", "dy", "cls", "t60", "dir60", "pitch60", "mode60", "guard_stop",
                                         "handback_s", "held_end", "head_strike_geom", "head_any_geom",
                                         "jaw_soft_peak_n", "body")})
        return rc
    if a.sweep:
        out = Path(a.out_root) / run
        # control cells (Q0's old-body controls and its 918 g groundpick61 control) only when --only names them
        todo = [c for c in cells(list(pols), controls=bool(a.only)) if not a.only or c["name"] in a.only.split(",")]
        if not todo:
            ap.error(f"--only {a.only!r} names no cell of {[c['name'] for c in cells(list(pols), controls=True)]}")
        new = set(add_control_policies(pols, todo)) - set(checked)
        for name in new:
            check_onnx(name, pols[name])
        rc = run_cells(a, todo, out, pols)
        if rc == 0:
            combine(out, out / "q1_result.txt", out / "q1_result.json")
        return rc
    ap.error("one of --smoke, --sweep, --combine")


if __name__ == "__main__":
    sys.exit(main() or 0)
