"""Stage B2I of ../TRAIN-CONTRACT.json: the runtime simulation's servo friction fitted to the robot's 2026-10-15 small-step
probes (step A), then the fitted simulation at the robot's own walk gain 200 against robot facts the fit did not use
(step B). No training, Mac mini only, 0 USD.

  python3 train/b2i_score.py chain [--dry]   MacBook: contract check, push, start train/b2i_score.sh chain detached on the
                                             Mac mini (parent pid 1); --dry prints the plan and starts nothing
  python3 train/b2i_score.py status          MacBook: one line from the mini's status file and heartbeat
  python3 train/b2i_score.py pull            MacBook: copy train/out/b2i_score/ back
  $PY train/b2i_score.py _check              Mac mini (zsh train/mini.sh run): the two checks before the batch (HANDOVER 0.2)
  $PY train/b2i_score.py _drive              Mac mini (b2i_score.sh): step A chunks, the fit, step B chunks, the verdict
  $PY train/b2i_score.py _runA <k>           Mac mini: step A chunk k (inside mini_lock.sh run)
  $PY train/b2i_score.py _runB <k>           Mac mini: step B chunk k (inside mini_lock.sh run)
  $PY train/b2i_score.py _verdict            Mac mini or MacBook: fit.json and summary.json from the result files

The friction knobs (contract method.tool_to_write (ii)). Three knobs, applied by one function, friction_knobs(), to the
model and BAM actuator that evaluate_delay.load returns, in the order and arithmetic of the cmu brain_sim_check.py
main() block (lines 1073 to 1083): --stiction-hard F (joint friction constraint solimp/solref of dofs 6:), then
--bam-friction-scale S (all eight BAM friction terms), then the new load scale L (only the six load_friction_* terms;
applied after S, so the two multiply). microduck_rl is read only here, so the knobs are not added to brain_sim_check.py:
this script wraps evaluate_delay.load in its own worker processes and applies friction_knobs() after every load, for the
episodes (step B) and for the probe replay (step A) alike. With every knob at its default (S 1, L 1, F off) the wrapper
changes nothing (check (a) reproduces b2y_score's episodes), and with L 1 it equals the existing flags (check (a2):
S 2, F 10 through the wrapper against --bam-friction-scale 2 --stiction-hard 10 on the same seed).

The probe replay (method.tool_to_write (i), (iii); method.step_A_model, attempt 2). cmu stance_switch.run_sim's
simulation of the 2026-10-15 sequence (stance_poses_small.json, copied here as b2i_stance_poses_small.json and checked
against the guide copy: STAND, ankle_back03, STAND, hip_back, STAND, knee_back, STAND, head_p15, STAND, hold 1.5 s, no
ramp; its STAND equals NEUTRAL_POSE of commit 8a1f1434 stand_pose.py, neck_pitch 0.3491), on the model of the build the
probes were taken on: static_gap.cfg(0.09, model="asbuilt", kp, voltage), i.e. cmu/whole/dynamics/asbuilt-20261015/
asbuilt.config.json with its own asbuilt-mass-manifest.json, as the 2026-10-18 stance_switch.run_sim loaded it
(historical model, reason: B2I step A replays the 2026-10-15 probe on the build it was taken on). Stand gain P 200,
400, 800 or 1200, voltage 7.1 V (fit) or 7.4 V (the check), the knobs. The lifted variant holds the trunk 0.10 m above
its standing height, feet off the floor: its free joint is put back to the held pose and velocity 0 after every
physics step. Upright: the trunk tilt never rises 8 deg or more above its value at the start of the sequence (the
script's own abort limit), and the 1 s settle before the sequence adds less than 8 deg.

The step fraction (method.step_fraction). The robot's 2026-10-15 logs are gone; the robot side is the recorded ranges of
the contract block. For a step from STAND to a pose, on the joint that steps (goal change >= 0.02 rad): (encoder mean
over the last 0.3 s of the 1.5 s hold - encoder mean over the last 0.3 s before the step) / goal step. Bands apply to
these out-steps; the return steps (pose to STAND) are reported.

Check before the grid (method.step_A_check_first), knobs off on the step A model: (i) upright through the whole
sequence at P 400, 800 and 1200, at 7.4 V and at 7.1 V; (ii) at 7.4 V the loaded P 400 out-step fractions of the fit
joints are 0.75 to 1.15; the 7.1 V numbers are printed beside. If (i) or (ii) fails, step A's grid and step B do not run.

Step A (method.step_A_fit). Grid 3 x 6 x 2 = 36 settings at 7.1 V, each replayed loaded at P 400, 800, 1200 and lifted at
P 400, 200. Fit joints: both hip_pitch, right_knee, left_ankle; right_ankle and left_knee are reported only. FITS (out-
steps): loaded P 400 right knee <= 0.20, left ankle <= 0.30, hips <= 0.35; loaded P 1200 each fit joint >= 0.80; lifted
P 400 hips >= 0.80, right knee >= 0.70, left ankle >= 0.80; head (neck_pitch and head_pitch, the joints head_p15 moves)
>= 0.60 standing at P 400, the gain of the robot's 73 to 106 % record; upright through the loaded P 400 and P 1200
sequences. Choice: the fitting setting with the smallest sum, over the fit out-steps above, of |fraction - robot range
midpoint| (P 400 knee 0, left ankle 0.075, hips 0.135, head 0.895; P 1200 0.995; lifted hips 0.98, right knee 0.875,
left ankle 0.97); ties by grid order. Probe checks for the chosen setting, not used in the choice: loaded P 800 hips >=
0.45 and left ankle <= 0.50, lifted P 200 hips >= 0.50 (the P 800 sequence upright as well). No fit: the attempt fails at
step A and step B does not run. A fit whose probe check misses fails the stage; step B still runs and is reported.

Step B (method.step_B_held_out). b2y_score's episode and counts (flight_eval.episode, manifests/flightpack-none.json,
--volt 7.6 = CURRENT-STATE.json servo_rail_v, walk case: stand mode to 0.3 s, zero command to 2.0 s, command 2.0 to 17.0
s, zero command to 20.0 s; stand case: the same with vx 0), KP_RL reset to the robot's 200 before every episode and
asserted after it, no --kp-rl, 60 episodes per cell, seeds 8000 to 8059 (walk61 walking also 8100 to 8159; attempt 2,
method.attempt_2_rule), every cell
with the chosen setting ("fitted") and with both knobs at 1 and hardness off ("control"). Window falls: fell_at <= 6.0 s
(walk) or 12.0 s (stand), b0_yardstick WINDOW; falls inside the walk command: 2.0 <= fell_at < 17.0. Lines (1) to (7)
of pass.threshold on the fitted cells; the controls, ft3, speed, quartiles, the two left-out joints and walk61's joint
amplitude ratio (std of the leg encoder angle over std of its goal) and lag (cross-correlation peak, ticks) over the
upright walk window are reported. Heartbeat train/logs/b2i_score_heartbeat.txt (DONE / FAILED), status
train/logs/b2i_score_status.json, log train/logs/b2i_score.log; results train/out/b2i_score/.
"""
import argparse
import hashlib
import json
import os
import statistics
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
EFF = HERE.parent
sys.path.insert(0, str(HERE))
import b2y_score as y  # noqa: E402  (the episode count, the gain reset, neck_default)

CONTRACT = EFF / "TRAIN-CONTRACT.json"
STAGE = "B2I"
OUT = HERE / "out" / "b2i_score"
SUMMARY = OUT / "summary.json"
FITF = OUT / "fit.json"
FROZEN = OUT / "contract_frozen.json"
HB = HERE / "logs" / "b2i_score_heartbeat.txt"
STATUS = HERE / "logs" / "b2i_score_status.json"
MIRROR = y.MIRROR
LOCK = y.LOCK
RL = (HERE / "../../../microduck_rl").resolve()
OVERLAY = y.OVERLAY
NONE = y.NONE
POSES = HERE / "b2i_stance_poses_small.json"
POSES_GUIDE = (HERE / "../../../guide/firmware/mac/stance_poses_small.json").resolve()  # not on the mirror
B2Y_REF = HERE / "out/b2y_score/walk61_s5000__gain400.json"

KP_ROBOT = y.KP_ROBOT
VOLT_A = 7.1
VOLT_CHECK = (7.4, 7.1)  # method.step_A_check_first: (ii) at the first, both printed
UPRIGHT_DEG = 8.0
FRAC_TICKS = 15  # 0.3 s at 50 Hz, method.step_fraction
HIST_REASON = "B2I step A replays the 2026-10-15 probe on the build it was taken on"
NEUTRAL_8A1F = {"right_hip_yaw": 0.0, "right_hip_roll": 0.0873, "right_hip_pitch": 0.4579, "right_knee": 0.0049,
                "right_ankle": -0.4530, "left_hip_yaw": 0.0, "left_hip_roll": -0.0873, "left_hip_pitch": -0.4579,
                "left_knee": -0.0049, "left_ankle": 0.4530, "neck_pitch": 0.3491, "head_pitch": 0.3491,
                "head_yaw": 0.0, "head_roll": 0.0}  # git show 8a1f1434:microduck-sim/guide/firmware/pi/stand_pose.py NEUTRAL_POSE
ATTEMPT = 2
LIFT_M = 0.10
FALL_DEG = 30.0
MIN_JOINT_STEP = 0.02
PRE_ROWS = 5
FRICTION_ALL = ("friction_base", "friction_stribeck", "load_friction_base", "load_friction_stribeck", "load_friction_motor",
                "load_friction_external", "load_friction_motor_stribeck", "load_friction_external_stribeck")
FRICTION_LOAD = tuple(p for p in FRICTION_ALL if p.startswith("load_friction_"))
assert len(FRICTION_LOAD) == 6
GRID = [dict(fs=fs, lfs=lfs, hard=hard) for fs in (1, 2, 3) for lfs in (1, 2, 3, 4, 6, 8) for hard in (None, 10)]
OFF = dict(fs=1, lfs=1, hard=None)
REPLAYS = {"loaded400": (400, False), "loaded800": (800, False), "loaded1200": (1200, False),
           "lifted400": (400, True), "lifted200": (200, True)}
FIT_JOINTS = ("left_hip_pitch", "right_hip_pitch", "right_knee", "left_ankle")
LEFT_OUT = ("right_ankle", "left_knee")
HEAD = ("neck_pitch", "head_pitch")
LEG_STEPPING = ("left_hip_pitch", "right_hip_pitch", "left_knee", "right_knee", "left_ankle", "right_ankle")
HIPS = ("left_hip_pitch", "right_hip_pitch")
# (replay, joints, op, bound, robot midpoint): the fit conditions of method.step_A_fit
FIT_RULES = [("loaded400", ("right_knee",), "<=", 0.20, 0.0), ("loaded400", ("left_ankle",), "<=", 0.30, 0.075),
             ("loaded400", HIPS, "<=", 0.35, 0.135), ("loaded400", HEAD, ">=", 0.60, 0.895),
             ("loaded1200", FIT_JOINTS, ">=", 0.80, 0.995),
             ("lifted400", HIPS, ">=", 0.80, 0.98), ("lifted400", ("right_knee",), ">=", 0.70, 0.875),
             ("lifted400", ("left_ankle",), ">=", 0.80, 0.97)]
PROBE_RULES = [("loaded800", HIPS, ">=", 0.45), ("loaded800", ("left_ankle",), "<=", 0.50), ("lifted200", HIPS, ">=", 0.50)]
STAY_UP_FIT = ("loaded400", "loaded1200")
CHECK_FIRST = (0.75, 1.15)
A_CHUNK = 12  # settings per step A chunk (60 replays)

POL = {"walk61": OVERLAY / "models", "s2r6_4": HERE / "ckpt/s2r6_4", "t2b": HERE / "ckpt/ref_t2b", "t1": HERE / "ckpt/ref_t1",
       "ft3": OVERLAY / "models-ft3-it999"}
# label: (policy, case, neck pitch or None, vx or None, seed0, in the lines)
CELLS = {"s2r6_4_stand": ("s2r6_4", "stand", None, None, 8000, True),
         "deployed_stand": ("walk61", "stand", None, None, 8000, True),
         "walk61_s8000": ("walk61", "walk", None, 0.25, 8000, True),
         "walk61_s8100": ("walk61", "walk", None, 0.25, 8100, True),
         "t2b_head": ("t2b", "walk", None, 0.25, 8000, True),
         "t2b_neck": ("t2b", "walk", -0.4, 0.25, 8000, True),
         "t1_neck_vx010": ("t1", "walk", -0.4, 0.10, 8000, True),
         "t1_head": ("t1", "walk", None, 0.25, 8000, True),
         "ft3_head": ("ft3", "walk", None, 0.25, 8000, False)}
CONDS = ("fitted", "control")
SEEDS = 60
WINDOW = {"walk": 6.0, "stand": 12.0}  # b0_yardstick.WINDOW
WIN0, WIN1 = y.WIN0, y.WIN1
EP_END = y.EP_END
WORKERS = 7
CHUNK_CELLS = 4
WAIT_H = 6
WALL_H = 4.0
RULE_QUOTES = {  # verbatim pieces of the B2I block; every one must be found or nothing runs
    ("method", "step_A_check_first"): ["(i) the robot stays upright through the whole sequence at P 400, 800 and 1200 (trunk tilt "
                                       "from its start under 8 deg", "at 7.4 V and at 7.1 V",
                                       "(ii) at 7.4 V", "the loaded P 400 out-step fractions of the fit joints are 0.75 to 1.15"],
    ("method", "step_A_model"): ["cmu/whole/dynamics/asbuilt-20261015/asbuilt.config.json with its own asbuilt-mass-manifest.json",
                                 "commit 8a1f1434 stand_pose.py: NEUTRAL with neck_pitch 0.3491", "Step B is unchanged: the current as-built model"],
    ("method", "step_fraction"): ["(encoder mean over the last 0.3 s of the hold minus encoder mean over the last 0.3 s before the step) "
                                  "divided by the goal step", "Bands apply to these out-steps; the return steps are reported"],
    ("method", "attempt_2_rule"): ["8000 to 8059 and 8100 to 8159"],
    ("method", "step_A_fit"): ["7.1 V", "Grid: --bam-friction-scale 1, 2, 3 x --bam-load-friction-scale 1, 2, 3, 4, 6, 8 x "
                               "--stiction-hard off, 10 (36 settings, deterministic)", "the right ankle", "the left knee",
                               "loaded P 400 right knee at most 0.20, left ankle at most 0.30, hips at most 0.35",
                               "loaded P 1200 each at least 0.80",
                               "lifted P 400 hips at least 0.80, right knee at least 0.70, left ankle at least 0.80",
                               "head at least 0.60 standing", "the robot stays up through the standing sequences",
                               "smallest summed distance to the robot's range midpoints",
                               "If none fits, the attempt fails at step A and step B does not run"],
    ("method", "step_A_probe_checks_not_used_in_the_choice"): ["loaded P 800 hips at least 0.45", "left ankle at most 0.50",
                                                                "lifted P 200 hips at least 0.50"],
    ("method", "step_B_held_out"): ["KP_RL 200", "60 episodes per cell", "Seeds 7000 to 7059, and for walk61 walking a second set 7100 to 7159",
                                    "s2r6_4 standing; deployed set standing; walk61 walking (two sets); t2b walking default head; "
                                    "t2b walking neck -0.4; T1 walking at 0.10 m/s neck -0.4; T1 walking default head",
                                    "Reported only: ft3 walking", "Every cell also runs with both knobs at 1 and hardness off, as the control"],
    ("method", "tool_to_write"): ["--bam-load-friction-scale, multiplying only the six load_friction_* terms"],
    ("pass", "threshold"): ["(1) s2r6_4 standing at least 31 window falls of 60 and median jumps at least 50 per 10 s",
                            "(2) deployed set standing at most 6 window falls and median jumps at most 2",
                            "(3) walk61 walking, each seed set at most 6 window falls and at most 9 falls inside the walk command of 60, Wf between 10 and 40",
                            "the two medians less than 0.5 x Wf apart",
                            "(4) t2b default head at most 9 falls inside the walk command and median at most 1.5 x Wf",
                            "(5) t2b neck -0.4 at most 9 falls inside the walk command and median at least 3 x its default-head median",
                            "(6) T1 neck -0.4 at 0.10 m/s at most 9 falls inside the walk command and median at least 3 x Wf",
                            "(7) T1 default head at least 31 falls inside the walk command or median at least 3 x Wf"],
}


def sha16(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()[:16]


def now():
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def hb(msg):
    HB.parent.mkdir(parents=True, exist_ok=True)
    with open(HB, "a") as f:
        f.write(now() + " " + msg + "\n")


def status_write(**kw):
    st = json.loads(STATUS.read_text()) if STATUS.is_file() else {}
    st.update(kw, updated=now())
    STATUS.parent.mkdir(parents=True, exist_ok=True)
    STATUS.write_text(json.dumps(st, indent=1))


def kname(k):
    return f"fs{k['fs']}_lfs{k['lfs']}_hard{k['hard'] or 'off'}"


# --------------------------------------------------------------------------------------------- contract assertion
def block():
    c = json.loads(CONTRACT.read_text())
    for line in c["lines"]:
        for s in line.get("stages", []):
            if s.get("id") == STAGE:
                return s, sha16(CONTRACT)
    sys.exit(f"{CONTRACT}: no stage {STAGE}")


def assert_contract(s, need_open):
    bad = []
    for (a, b), quotes in RULE_QUOTES.items():
        text = s[a][b] if isinstance(s[a][b], str) else json.dumps(s[a][b], ensure_ascii=False)
        bad += [f"{a}.{b}: {q!r}" for q in quotes if q not in text]
    bu = s["budget"]
    if bu.get("usd") != 0 or bu.get("gpu_hours") != 0 or bu.get("wall_hours") != WALL_H:
        bad.append(f"budget {bu} is not 0 USD, 0 GPU hours, {WALL_H} wall hours")
    att = s.get("attempts", [])
    if len(att) > bu["max_attempts"]:
        bad.append(f"{len(att)} attempts, more than {bu['max_attempts']}")
    if need_open and len(att) != ATTEMPT:
        bad.append(f"this script runs attempt {ATTEMPT} (seeds 8000/8100, method.attempt_2_rule); {len(att)} attempts written")
    if need_open:
        if s.get("status") != "running" or not att or att[-1].get("verdict") != "running":
            bad.append(f"no open attempt (status {s.get('status')}, attempts {len(att)})")
        elif not any("b2i_score" in m for m in att[-1].get("launch_match", [])):
            bad.append("the open attempt's launch_match does not name b2i_score")
    if bad:
        print("REFUSED: the contract's B2I block does not say what this script runs:\n  " + "\n  ".join(bad), file=sys.stderr)
        sys.exit(2)
    return dict(attempt_n=len(att), attempt_verdict=att[-1].get("verdict") if att else None, max_attempts=bu["max_attempts"])


def freeze_contract():
    s, h = block()
    info = assert_contract(s, need_open=True)
    OUT.mkdir(parents=True, exist_ok=True)
    FROZEN.write_text(json.dumps(dict(source="TRAIN-CONTRACT.json", sha256_16=h, frozen=now(), stage=s), indent=1, ensure_ascii=False))
    return info, h


def frozen_contract():
    """on the mini: the block the MacBook checked, checked again here"""
    if CONTRACT.is_file():
        s, h = block()
    else:
        f = json.loads(FROZEN.read_text())
        s, h = f["stage"], f["sha256_16"]
    return assert_contract(s, need_open=True), h


# ------------------------------------------------------------------------------------------------ friction knobs
KNOBS = dict(OFF)  # the setting the wrapped evaluate_delay.load applies in this worker process


def friction_knobs(m, bam, fs=1, lfs=1, hard=None):
    """brain_sim_check.main's --stiction-hard and --bam-friction-scale block, same order and arithmetic, then the load
    scale on the six load_friction_* terms; returns the BAM terms the actuator has, after the change"""
    if hard is not None:
        dmin = 1.0 - (1.0 - 0.99) / hard
        m.dof_solimp[6:, 0], m.dof_solimp[6:, 1] = dmin, 1.0 - (1.0 - dmin) / 100
        m.dof_solref[6:, 1] = -200.0 * hard
    if fs != 1.0:
        for pname in FRICTION_ALL:
            prm = getattr(bam, pname, None)
            if prm is not None:
                prm.value = prm.value * fs
    if lfs != 1.0:
        for pname in FRICTION_LOAD:
            prm = getattr(bam, pname, None)
            if prm is not None:
                prm.value = prm.value * lfs
    return {p: float(getattr(bam, p).value) for p in FRICTION_ALL if getattr(bam, p, None) is not None}


def bsc():
    """the cmu brain_sim_check (the module flight_eval.episode runs), with evaluate_delay.load wrapped once per process"""
    import flight_eval  # noqa: F401  (puts the cmu stack on the path as the episodes do)
    sys.path.insert(0, str(RL / "cmu/mac"))
    import brain_sim_check as b
    ev = b.ev
    if not hasattr(ev, "_b2i_orig_load"):
        ev._b2i_orig_load = ev.load

        def load(config):
            m, d, c, names, bam = ev._b2i_orig_load(config)
            KNOBS["applied"] = friction_knobs(m, bam, KNOBS["fs"], KNOBS["lfs"], KNOBS["hard"])
            return m, d, c, names, bam
        ev.load = load
    return b


def set_knobs(k):
    KNOBS.clear()
    KNOBS.update(fs=k["fs"], lfs=k["lfs"], hard=k["hard"])


# --------------------------------------------------------------------------------------------- step A: the replay
def replay(job):
    """(setting name, replay name, result): the 2026-10-15 sequence in simulation, cmu stance_switch.run_sim with the
    stand gain, 7.1 V, the knobs and (lifted) the trunk held in the air"""
    kn, rname, k, volt = job
    import math
    import mujoco
    import numpy as np
    b = bsc()
    import stance_switch as ss
    import walk_brain
    from walk_brain import STAND
    for mod in (ss, walk_brain, b):  # the cmu copies the episodes run, never the guide copies
        assert Path(mod.__file__).resolve().parent == (RL / "cmu/mac").resolve(), mod.__file__
    kp, lifted = REPLAYS[rname]
    set_knobs(k)
    spec = ss.load_poses(str(POSES), STAND)
    plan = ss.schedule(spec)
    assert all(abs(spec["poses"]["STAND"][n] - v) < 1e-9 for n, v in NEUTRAL_8A1F.items()), "STAND is not 8a1f1434 NEUTRAL_POSE"
    cfg = b.cfg(0.09, model="asbuilt", kp=kp, voltage=volt)  # the 2026-10-18 run_sim call: the 2026-10-15 build (historical)
    assert cfg["mass_manifest"].endswith("asbuilt-20261015/asbuilt-mass-manifest.json"), cfg["mass_manifest"]
    m, d, c, names, bam = b.ev.load(cfg)
    applied = dict(KNOBS["applied"])
    pose = {n: plan[0][2][n] for n in names}
    Rt = b.feet_flat_rot(m, d, names, pose)
    qt = np.zeros(4)
    mujoco.mju_mat2Quat(qt, Rt.ravel())
    ji = b.setup(m, d, names, pose, qt)
    zmin = np.vstack(b.sole_points(m, d))[:, 2].min()
    d.qpos[2] -= zmin - 0.0005
    if lifted:
        d.qpos[2] += LIFT_M
    mujoco.mj_forward(m, d)
    held = d.qpos[:7].copy()
    mj_step = getattr(mujoco, "_flight_orig_step", mujoco.mj_step)  # never flight_eval's episode wrapper (bookkeeping only)

    def step():
        c.update()
        mj_step(m, d)
        if lifted:
            d.qpos[:7] = held
            d.qvel[:6] = 0.0

    qa = m.jnt_qposadr[ji]
    c.q_target = np.array([pose[n] for n in names])
    sub = round(ss.PERIOD / m.opt.timestep)
    trunk = m.body("trunk_base").id
    tilt_pre = math.degrees(math.acos(min(1.0, d.xmat[trunk][8])))
    for _ in range(int(1.0 / ss.PERIOD) * sub):  # settle on the first pose
        step()
    rows, tilt, trace, first = [], 0.0, [], {}
    prev = c.q_target.copy()
    tilt0 = math.degrees(math.acos(min(1.0, d.xmat[trunk][8])))
    for ts, name, g in plan:
        rows.append(dict(t=ts, pose=name, goal=g, q=dict(zip(names, d.qpos[qa].tolist()))))
        if len(rows) == 1 or rows[-2]["pose"] != name:
            trace.append((ts, name, round(math.degrees(math.acos(min(1.0, d.xmat[trunk][8]))), 2)))
        c.q_target, prev = prev, np.array([g[n] for n in names])  # one-tick action delay, as brain_sim_check
        for _ in range(sub):
            step()
        now_tilt = math.degrees(math.acos(min(1.0, d.xmat[trunk][8])))
        tilt = max(tilt, now_tilt)
        for th in (5, 10, 30):
            if th not in first and now_tilt - tilt0 >= th:
                first[th] = (ts, name)
    min_floor = None
    if lifted:  # the feet must stay off the floor for the whole hold
        min_floor = float(np.vstack(b.sole_points(m, d))[:, 2].min())
    upright = (tilt0 - tilt_pre) < UPRIGHT_DEG and (tilt - tilt0) < UPRIGHT_DEG
    return kn, rname, dict(kp=kp, lifted=lifted, volt=volt, model="asbuilt-20261015", historical_model=HIST_REASON,
                           knobs=dict(k), bam_terms=applied, fell=not upright, fell_30deg=tilt > FALL_DEG, upright=upright,
                           max_tilt_deg=round(tilt, 2), tilt_before_settle_deg=round(tilt_pre, 2),
                           max_tilt_gain_deg=round(tilt - tilt0, 2), tilt_start_deg=round(tilt0, 2), tilt_at_pose_starts=trace,
                           first_tilt_gain_5_10_30_deg=first, sole_min_z_end=min_floor, steps=fractions(rows))


def fractions(rows):
    """per joint, method.step_fraction for each switch: (encoder mean over the last 0.3 s of the hold - encoder mean over
    the last 0.3 s before the step) / goal step; out = a step from STAND to a pose (the bands), back = reported"""
    import numpy as np
    cuts = [i for i in range(1, len(rows)) if rows[i]["pose"] != rows[i - 1]["pose"]]
    out = {}
    for i0, i1 in zip(cuts, cuts[1:] + [len(rows)]):
        frm, to = rows[i0 - 1]["pose"], rows[i0]["pose"]
        for n in rows[0]["goal"]:
            stp = rows[i1 - 1]["goal"][n] - rows[i0 - 1]["goal"][n]
            if abs(stp) < MIN_JOINT_STEP:
                continue
            x = np.array([r["q"][n] for r in rows])
            x0 = float(np.mean(x[max(0, i0 - FRAC_TICKS):i0]))
            x1 = float(np.mean(x[i1 - FRAC_TICKS:i1]))
            out.setdefault(n, []).append(dict(switch=f"{frm}->{to}", out=frm == "STAND", step=round(stp, 4),
                                              frac=round((x1 - x0) / stp, 4)))
    return out


def fracs(res, joints, out=True):
    return [s_["frac"] for j in joints for s_ in res["steps"].get(j, []) if s_["out"] == out]


def holds(v, op, bound):
    return all(x <= bound for x in v) if op == "<=" else all(x >= bound for x in v)


def judge_setting(rs):
    """fit, distance and probe checks of one setting's five replays"""
    rules, dist, ok = [], 0.0, True
    for rname, joints, op, bound, mid in FIT_RULES:
        v = fracs(rs[rname], joints)
        met = bool(v) and holds(v, op, bound)
        ok &= met
        dist += sum(abs(x - mid) for x in v)
        rules.append(dict(replay=rname, joints=list(joints), rule=f"{op} {bound}", midpoint=mid, values=v, met=met))
    up = {r: not rs[r]["fell"] for r in STAY_UP_FIT}
    ok &= all(up.values())
    probes, pok = [], True
    for rname, joints, op, bound in PROBE_RULES:
        v = fracs(rs[rname], joints)
        met = bool(v) and holds(v, op, bound)
        pok &= met
        probes.append(dict(replay=rname, joints=list(joints), rule=f"{op} {bound}", values=v, met=met))
    p800_up = not rs["loaded800"]["fell"]
    pok &= p800_up
    reported = {r: dict(out={j: fracs(rs[r], (j,)) for j in LEFT_OUT + ("left_knee", "right_knee") + HEAD},
                        back={j: fracs(rs[r], (j,), out=False) for j in LEG_STEPPING + HEAD},
                        upright=rs[r]["upright"], max_tilt_gain_deg=rs[r]["max_tilt_gain_deg"]) for r in REPLAYS}
    return dict(fits=ok, distance=round(dist, 4), rules=rules, stays_up=up, probe_checks=probes, loaded800_stays_up=p800_up,
                probe_checks_met=pok, reported=reported)


CHECK_REPLAYS = [(rn, v) for v in VOLT_CHECK for rn in ("loaded400", "loaded800", "loaded1200")]


def check_first(res):
    """method.step_A_check_first from the six knobs-off replays {(replay, volt): result}"""
    up = {f"{rn}@{v}V": dict(upright=res[(rn, v)]["upright"], tilt_gain=res[(rn, v)]["max_tilt_gain_deg"],
                             settle_gain=round(res[(rn, v)]["tilt_start_deg"] - res[(rn, v)]["tilt_before_settle_deg"], 2),
                             pose_starts=res[(rn, v)]["tilt_at_pose_starts"]) for rn, v in CHECK_REPLAYS}
    ok_i = all(x["upright"] for x in up.values())
    lo, hi = CHECK_FIRST
    fr = {f"{v}V": {j: fracs(res[("loaded400", v)], (j,)) for j in LEG_STEPPING + HEAD} for v in VOLT_CHECK}
    back = {f"{v}V": {j: fracs(res[("loaded400", v)], (j,), out=False) for j in LEG_STEPPING} for v in VOLT_CHECK}
    v0 = f"{VOLT_CHECK[0]}V"
    ok_ii = all(fr[v0][j] and all(lo <= x <= hi for x in fr[v0][j]) for j in FIT_JOINTS)
    return dict(met=ok_i and ok_ii, i_upright=dict(met=ok_i, replays=up),
                ii_fractions=dict(met=ok_ii, rule=f"fit joints, loaded P 400 out-steps at {VOLT_CHECK[0]} V within {CHECK_FIRST}",
                                  out=fr, back=back))


def run_check_first():
    from concurrent.futures import ProcessPoolExecutor
    f = OUT / "A_check_first.json"
    jobs = [(kname(OFF), rn, OFF, v) for rn, v in CHECK_REPLAYS]
    with ProcessPoolExecutor(min(WORKERS, len(jobs))) as ex:
        got = {(rn, v): r for (_, rn, r), (_, _, _, v) in zip(ex.map(replay, jobs), jobs)}
    cf = check_first(got)
    OUT.mkdir(parents=True, exist_ok=True)
    f.write_text(json.dumps(dict(poses_sha256_16=sha16(POSES), check=cf,
                                 replays={f"{rn}@{v}V": r for (rn, v), r in got.items()}), indent=1, default=str))
    hb(f"CHECK FIRST {'met' if cf['met'] else 'FAILED'}: upright {cf['i_upright']['met']} "
       + " ".join(f"{k} {x['tilt_gain']}" for k, x in cf['i_upright']['replays'].items())
       + f"; fractions at {VOLT_CHECK[0]} V {cf['ii_fractions']['met']} "
       + " ".join(f"{j} {cf['ii_fractions']['out'][f'{VOLT_CHECK[0]}V'][j]}" for j in FIT_JOINTS))
    return cf


def a_chunks():
    return [GRID[i:i + A_CHUNK] for i in range(0, len(GRID), A_CHUNK)]


def run_a(k):
    from concurrent.futures import ProcessPoolExecutor
    frozen_contract()
    ch = a_chunks()
    assert 1 <= k <= len(ch), f"step A chunk {k} of {len(ch)}"
    OUT.mkdir(parents=True, exist_ok=True)
    if k == 1:
        cf = run_check_first()
        if not cf["met"]:
            hb("step A grid not run: the check before the grid failed (method.step_A_check_first)")
            return
    elif not json.loads((OUT / "A_check_first.json").read_text())["check"]["met"]:
        hb(f"step A chunk {k} not run: the check before the grid failed")
        return
    jobs = []
    for kk in ch[k - 1]:
        f = OUT / f"A_{kname(kk)}.json"
        try:
            old = json.loads(f.read_text())
            if old["knobs"] == kk and set(old["replays"]) == set(REPLAYS) and old["poses_sha256_16"] == sha16(POSES) \
                    and all(r.get("model") == "asbuilt-20261015" for r in old["replays"].values()):
                continue
        except (OSError, ValueError, KeyError):
            pass
        jobs += [(kname(kk), r, kk, VOLT_A) for r in REPLAYS]
    hb(f"START step A chunk {k}/{len(ch)} pid {os.getpid()}: {len(jobs)} replays, {WORKERS} workers")
    got, t0 = {}, time.time()
    with ProcessPoolExecutor(WORKERS) as ex:
        for kn, rname, res in ex.map(replay, jobs):
            got.setdefault(kn, {})[rname] = res
            if len(got[kn]) == len(REPLAYS):
                kk = got[kn][rname]["knobs"]
                j = judge_setting(got[kn])
                (OUT / f"A_{kn}.json").write_text(json.dumps(dict(knobs=kk, poses_sha256_16=sha16(POSES), replays=got[kn], judged=j),
                                                             indent=1, default=str))
                hb(f"A {kn}: fits {j['fits']} distance {j['distance']} probes {j['probe_checks_met']}; P400 "
                   + " ".join(f"{n} {fracs(got[kn]['loaded400'], (n,))}" for n in FIT_JOINTS) + f"; {time.time() - t0:.0f} s")
    hb(f"END step A chunk {k}/{len(ch)}: {len(jobs)} replays in {time.time() - t0:.0f} s")


def fit():
    """fit.json from the 36 setting files: the check first, the fitting settings, the choice, its probe checks"""
    cff = OUT / "A_check_first.json"
    cf = json.loads(cff.read_text())["check"] if cff.is_file() else None
    res = {}
    for kk in GRID:
        f = OUT / f"A_{kname(kk)}.json"
        if f.is_file():
            res[kname(kk)] = json.loads(f.read_text())
    missing = [kname(kk) for kk in GRID if kname(kk) not in res]
    out = dict(stage=STAGE, attempt=ATTEMPT, written=now(), grid=[kname(kk) for kk in GRID], missing=missing, volt=VOLT_A, lift_m=LIFT_M,
               model="asbuilt-20261015 (static_gap.cfg(0.09, model='asbuilt')), historical: " + HIST_REASON, upright_deg=UPRIGHT_DEG,
               poses=str(POSES.name), poses_sha256_16=sha16(POSES), fit_joints=FIT_JOINTS, left_out=LEFT_OUT,
               fraction="method.step_fraction: (encoder mean over the last 0.3 s of the hold - encoder mean over the last 0.3 s "
                        "before the step) / goal step; bands on out-steps (STAND to pose), return steps reported",
               robot_logs="the 2026-10-15 robot logs are gone; robot side = the contract block's recorded ranges",
               check_first=cf)
    if cf is None:
        out["verdict"] = "INCOMPLETE"
        FITF.write_text(json.dumps(out, indent=1, default=str))
        return out
    if not cf["met"]:
        out["verdict"] = "CHECK_FIRST_FAILED"
        FITF.write_text(json.dumps(out, indent=1, default=str))
        return out
    if missing:
        out["verdict"] = "INCOMPLETE"
        FITF.write_text(json.dumps(out, indent=1, default=str))
        return out
    table = {kn: dict(fits=r["judged"]["fits"], distance=r["judged"]["distance"], probe_checks_met=r["judged"]["probe_checks_met"],
                      p400={j: fracs(r["replays"]["loaded400"], (j,)) for j in FIT_JOINTS + HEAD},
                      p1200={j: fracs(r["replays"]["loaded1200"], (j,)) for j in FIT_JOINTS},
                      lifted400={j: fracs(r["replays"]["lifted400"], (j,)) for j in FIT_JOINTS},
                      upright={rn: r["replays"][rn]["upright"] for rn in REPLAYS},
                      missed=[f"{x['replay']} {','.join(x['joints'])} {x['rule']}" for x in r["judged"]["rules"] if not x["met"]]
                      + [f"{rn} not upright" for rn, u in r["judged"]["stays_up"].items() if not u])
             for kn, r in res.items()}
    out["table"] = table
    fitting = [kn for kn in out["grid"] if table[kn]["fits"]]
    out["fitting"] = fitting
    if not fitting:
        out["verdict"] = "NO_FIT"
    else:
        best = min(fitting, key=lambda kn: (table[kn]["distance"], out["grid"].index(kn)))
        out["chosen"] = dict(name=best, knobs=res[best]["knobs"], distance=table[best]["distance"], judged=res[best]["judged"],
                             bam_terms=res[best]["replays"]["loaded400"]["bam_terms"],
                             bam_terms_off=res[kname(OFF)]["replays"]["loaded400"]["bam_terms"])
        out["verdict"] = "FIT" if res[best]["judged"]["probe_checks_met"] else "PROBE_CHECK_MISSED"
    FITF.write_text(json.dumps(out, indent=1, default=str))
    return out


# ---------------------------------------------------------------------------------------------- step B: episodes
def extra_for(cell, log):
    pol, case, neck, vx, s0, _ = CELLS[cell]
    return ([] if vx is None else ["--vx", str(vx)]) + ([] if neck is None else ["--neck-pitch", str(neck)]) + ["--tick-log", log]


def amp_lag(rows, fell_at):
    """per leg joint over the upright walk window: std(encoder) / std(goal), and the encoder's lag behind the goal in
    ticks (stance_switch.xcorr_lag)"""
    import numpy as np
    import stance_switch as ss
    from walk_brain import IDS, NAMES, to_model
    end = WIN1 if fell_at is None else min(WIN1, fell_at)
    sel = [r for r in rows if WIN0 <= r["t"] < end and r.get("goal_tick") and r.get("pos_tick")]
    if len(sel) < 75:
        return None
    out = {}
    for i, n in zip(IDS, NAMES):
        if not any(k in n for k in ("hip", "knee", "ankle")):
            continue
        ok = [r for r in sel if r["pos_tick"][i - 1] is not None and r["goal_tick"].get(str(i)) is not None]
        q = np.array([to_model(n, r["pos_tick"][i - 1]) for r in ok])
        g = np.array([to_model(n, r["goal_tick"][str(i)]) for r in ok])
        if g.std() < 1e-6:
            continue
        lag, corr = ss.xcorr_lag(g, q)
        out[n] = dict(ratio=round(float(q.std() / g.std()), 3), lag_ticks=round(lag, 2), corr=round(corr, 3))
    return out


def one(job):
    cell, cond, k, seed, kp_expect, cond_flags = job
    for v in ("FLIGHT_THRUST", "FLIGHT_GYRO_NOISE_DQ"):  # as b0_yardstick.one: no thrust, no gyro noise
        os.environ.pop(v, None)
    import flight_eval as fe
    b = bsc()
    set_knobs(k)
    pol, case, neck, vx, s0, _ = CELLS[cell]
    models = str(POL[pol])
    log = f"/tmp/b2i_{os.getpid()}_{cell}_{cond}_{seed}.jsonl"
    t0 = time.time()
    wb = sys.modules.get("walk_brain")  # b2y_score.one: the gain is reset before every episode and asserted after it
    found = None if wb is None else int(wb.KP_RL)
    if wb is not None:
        wb.KP_RL = KP_ROBOT
    r = fe.episode((models, NONE, case, seed, 0.0, 8.0, False, list(cond_flags) + extra_for(cell, log)))
    kp = int(sys.modules["walk_brain"].KP_RL)
    assert kp == kp_expect, f"{cell} {cond} seed {seed}: ran at walk gain {kp}, not {kp_expect}"
    assert KNOBS.get("applied") is not None, "the wrapped load did not run"
    if b.tick_log is not None:  # the probe never closes its tick log
        b.tick_log.close()
        b.tick_log = None
    rows = [json.loads(x) for x in open(log)]
    os.remove(log)
    whole, win, up = y.count(rows, r["fell_at"])
    assert whole == r["action_jumps"], f"{cell} {cond} seed {seed}: log recount {whole} != probe action_jumps {r['action_jumps']}"
    e = {x: r.get(x) for x in ("seed", "fell_at", "fall_dir", "max_tilt", "speed", "action_jumps")}
    e.update(kp_rl=kp, kp_rl_found_on_entry=found, knobs=dict(k),
             whole_per10=round(r["action_jumps"] / max(r["fell_at"] if r["fell_at"] is not None else EP_END, 0.5) * 10, 1),
             win_jumps=win, win_upright_s=round(up, 3), win_per10=round(win / up * 10, 2) if up >= y.MIN_UP else None,
             secs=round(time.time() - t0, 2))
    if pol == "walk61" and case == "walk":
        e["amp_lag"] = amp_lag(rows, r["fell_at"])
    if neck is not None:
        k_ = list(sys.modules["walk_brain"].HEAD_JOINTS).index("neck_pitch")
        d0 = y.neck_default(models)
        v = [d0 + x["head_cmd"][k_] for x in rows if x.get("head_cmd") and 2.5 <= x["t"] < WIN1]
        e["neck_cmd_abs"] = [round(min(v), 3), round(statistics.median(v), 3), round(max(v), 3)] if v else None
    return cell, cond, e


def pairs():
    return [(lb, c) for c in CONDS for lb in CELLS]


def b_chunks():
    p = pairs()
    return [p[i:i + CHUNK_CELLS] for i in range(0, len(p), CHUNK_CELLS)]


def chosen_knobs():
    f = json.loads(FITF.read_text())
    assert f.get("verdict") in ("FIT", "PROBE_CHECK_MISSED"), f"step B needs a fitting setting: fit.json verdict {f.get('verdict')}"
    return f["chosen"]["knobs"]


def key(lb, cond, kn):
    pol, case, neck, vx, s0, _ = CELLS[lb]
    return dict(cell=lb, cond=cond, policy=pol, files=y.sha16(POL[pol] / "walk61.onnx"), case=case, neck_pitch=neck, vx=vx,
                seeds=[s0, SEEDS], knobs=kn, kp_rl=KP_ROBOT)


def summarise(lb, cond, eps):
    case = CELLS[lb][1]
    s = y.summarise(lb, cond, eps)
    falls = s["fall_times"]
    s["falls_in_window"] = sum(1 for f in falls if f <= WINDOW[case])  # b0_yardstick WINDOW for the case
    s["window_s"] = WINDOW[case]
    if case == "stand":
        s["speed_mean_upright"] = None
    al = [e["amp_lag"] for e in eps if e.get("amp_lag")]
    if al:
        js = sorted({j for a in al for j in a})
        per = {j: dict(ratio=round(statistics.median(a[j]["ratio"] for a in al if j in a), 3),
                       lag_ticks=round(statistics.median(a[j]["lag_ticks"] for a in al if j in a), 2)) for j in js}
        s["amp_lag_leg"] = dict(per_joint=per, ratio_range=[min(v["ratio"] for v in per.values()), max(v["ratio"] for v in per.values())],
                                lag_range=[min(v["lag_ticks"] for v in per.values()), max(v["lag_ticks"] for v in per.values())],
                                robot_ratio=[0.17, 0.45], robot_lag_ticks=[4, 5], episodes=len(al))
    return s


def run_b(k):
    from concurrent.futures import ProcessPoolExecutor
    frozen_contract()
    kn = chosen_knobs()
    ch = b_chunks()
    assert 1 <= k <= len(ch), f"step B chunk {k} of {len(ch)}"
    knobs = {"fitted": kn, "control": dict(OFF)}
    todo = []
    for lb, cond in ch[k - 1]:
        kk = key(lb, cond, knobs[cond])
        try:
            old = json.loads((OUT / f"B_{lb}__{cond}.json").read_text())
            s0 = CELLS[lb][4]
            if old["key"] == json.loads(json.dumps(kk)) and sorted(e["seed"] for e in old["episodes"]) == list(range(s0, s0 + SEEDS)):
                continue
        except (OSError, ValueError, KeyError, TypeError):
            pass
        todo.append((lb, cond, kk))
    hb(f"START step B chunk {k}/{len(ch)} pid {os.getpid()}: {len(todo)} of {len(ch[k - 1])} cells, {WORKERS} workers, fitted {kname(kn)}")
    jobs = [(lb, cond, knobs[cond], s, KP_ROBOT, []) for lb, cond, _ in todo for s in range(CELLS[lb][4], CELLS[lb][4] + SEEDS)]
    got = {(lb, cond): [] for lb, cond, _ in todo}
    keys = {(lb, cond): kk for lb, cond, kk in todo}
    t0 = time.time()
    with ProcessPoolExecutor(WORKERS) as ex:
        for lb, cond, e in ex.map(one, jobs):
            got[(lb, cond)].append(e)
            if len(got[(lb, cond)]) < SEEDS:
                continue
            s = summarise(lb, cond, got[(lb, cond)])
            (OUT / f"B_{lb}__{cond}.json").write_text(json.dumps(dict(key=keys[(lb, cond)], summary=s, episodes=got[(lb, cond)]),
                                                                indent=1, default=str))
            ww = s["walk_window_jumps_per_10s"]
            hb(f"B {lb} {cond}: walk-window jumps/10 s median {ww['median']} quartiles {ww['quartiles']} (n {ww['n_with_count']}); "
               f"window falls {s['falls_in_window']}, in command {s['falls_in_walk_command']}, whole {s['falls_whole_episode']}; "
               f"speed {s['speed_mean_upright']}; {time.time() - t0:.0f} s")
    hb(f"END step B chunk {k}/{len(ch)}: {len(todo)} cells in {time.time() - t0:.0f} s")


def verdict():
    f = fit()
    out = dict(stage=STAGE, written=now(), step_A=dict(verdict=f.get("verdict"), chosen=(f.get("chosen") or {}).get("name"),
                                                      fitting=f.get("fitting"), check_first=f.get("check_first")))
    if f.get("verdict") not in ("FIT", "PROBE_CHECK_MISSED"):
        out["stage_verdict"] = dict(verdict={"INCOMPLETE": "INCOMPLETE", "CHECK_FIRST_FAILED": "INVALID"}.get(f.get("verdict"), "FAIL"),
                                    at="step A", why=f.get("verdict"))
        SUMMARY.write_text(json.dumps(out, indent=1, default=str))
        return out
    summ = {}
    for lb, cond in pairs():
        p = OUT / f"B_{lb}__{cond}.json"
        if p.is_file():
            summ[(lb, cond)] = json.loads(p.read_text())
    missing = [f"{lb} {c}" for lb, c in pairs() if (lb, c) not in summ]
    out["cells"] = {f"{lb}__{c}": summ[(lb, c)]["summary"] for lb, c in pairs() if (lb, c) in summ}
    out["missing"] = missing
    if missing:
        out["stage_verdict"] = dict(verdict="INCOMPLETE", missing=missing)
        SUMMARY.write_text(json.dumps(out, indent=1, default=str))
        return out
    S = lambda lb, c="fitted": summ[(lb, c)]["summary"]  # noqa: E731
    med = lambda lb, c="fitted": S(lb, c)["walk_window_jumps_per_10s"]["median"]  # noqa: E731
    w120 = [e["win_per10"] for lb in ("walk61_s8000", "walk61_s8100") for e in summ[(lb, "fitted")]["episodes"] if e["win_per10"] is not None]
    Wf = round(statistics.median(w120), 2) if w120 else None
    ge = lambda a, b: a is not None and b is not None and a >= b  # noqa: E731
    le = lambda a, b: a is not None and b is not None and a <= b  # noqa: E731
    m5 = [med("walk61_s8000"), med("walk61_s8100")]
    gap = round(abs(m5[0] - m5[1]), 2) if None not in m5 else None
    lines = {
        "1": dict(text="s2r6_4 standing at least 31 window falls of 60 and median jumps at least 50 per 10 s",
                  window_falls=S("s2r6_4_stand")["falls_in_window"], median=med("s2r6_4_stand"),
                  met=S("s2r6_4_stand")["falls_in_window"] >= 31 and ge(med("s2r6_4_stand"), 50)),
        "2": dict(text="deployed set standing at most 6 window falls and median jumps at most 2",
                  window_falls=S("deployed_stand")["falls_in_window"], median=med("deployed_stand"),
                  met=S("deployed_stand")["falls_in_window"] <= 6 and le(med("deployed_stand"), 2)),
        "3": dict(text="walk61 walking, each seed set at most 6 window falls and at most 9 falls inside the walk command of 60, "
                       "Wf between 10 and 40, the two medians less than 0.5 x Wf apart",
                  window_falls=[S(lb)["falls_in_window"] for lb in ("walk61_s8000", "walk61_s8100")],
                  in_command=[S(lb)["falls_in_walk_command"] for lb in ("walk61_s8000", "walk61_s8100")],
                  Wf=Wf, medians=m5, gap=gap, gap_limit=None if Wf is None else round(0.5 * Wf, 2),
                  met=all(S(lb)["falls_in_window"] <= 6 and S(lb)["falls_in_walk_command"] <= 9 for lb in ("walk61_s8000", "walk61_s8100"))
                  and Wf is not None and 10 <= Wf <= 40 and gap is not None and gap < 0.5 * Wf),
        "4": dict(text="t2b default head at most 9 falls inside the walk command and median at most 1.5 x Wf",
                  in_command=S("t2b_head")["falls_in_walk_command"], median=med("t2b_head"),
                  limit=None if Wf is None else round(1.5 * Wf, 2),
                  met=S("t2b_head")["falls_in_walk_command"] <= 9 and Wf is not None and le(med("t2b_head"), 1.5 * Wf)),
        "5": dict(text="t2b neck -0.4 at most 9 falls inside the walk command and median at least 3 x its default-head median",
                  in_command=S("t2b_neck")["falls_in_walk_command"], median=med("t2b_neck"),
                  limit=None if med("t2b_head") is None else round(3 * med("t2b_head"), 2),
                  met=S("t2b_neck")["falls_in_walk_command"] <= 9 and med("t2b_head") is not None and ge(med("t2b_neck"), 3 * med("t2b_head"))),
        "6": dict(text="T1 neck -0.4 at 0.10 m/s at most 9 falls inside the walk command and median at least 3 x Wf",
                  in_command=S("t1_neck_vx010")["falls_in_walk_command"], median=med("t1_neck_vx010"),
                  limit=None if Wf is None else round(3 * Wf, 2),
                  met=S("t1_neck_vx010")["falls_in_walk_command"] <= 9 and Wf is not None and ge(med("t1_neck_vx010"), 3 * Wf)),
        "7": dict(text="T1 default head at least 31 falls inside the walk command or median at least 3 x Wf",
                  in_command=S("t1_head")["falls_in_walk_command"], median=med("t1_head"),
                  limit=None if Wf is None else round(3 * Wf, 2),
                  met=S("t1_head")["falls_in_walk_command"] >= 31 or (Wf is not None and ge(med("t1_head"), 3 * Wf))),
    }
    ok = all(v["met"] for v in lines.values()) and f["verdict"] == "FIT"
    out["Wf"], out["Wf_episodes_with_count"], out["lines"] = Wf, len(w120), lines
    out["stage_verdict"] = dict(verdict="PASS" if ok else "FAIL", step_A=f["verdict"], missed=[k for k, v in lines.items() if not v["met"]],
                                met=[k for k, v in lines.items() if v["met"]])
    out["reported"] = dict(
        per_cell={lb: {c: dict(median=med(lb, c), quartiles=S(lb, c)["walk_window_jumps_per_10s"]["quartiles"],
                               window_falls=S(lb, c)["falls_in_window"], in_command=S(lb, c)["falls_in_walk_command"],
                               whole_falls=S(lb, c)["falls_whole_episode"],
                               whole_episode_median=S(lb, c)["whole_episode_jumps_per_10s"]["median"],
                               speed=S(lb, c)["speed_mean_upright"]) for c in CONDS} for lb in CELLS},
        walk61_amp_lag={f"{lb}__{c}": S(lb, c).get("amp_lag_leg") for lb in ("walk61_s8000", "walk61_s8100") for c in CONDS},
        left_out_joints=(f.get("chosen") or {}).get("judged", {}).get("reported"),
        probe_checks=(f.get("chosen") or {}).get("judged", {}).get("probe_checks"))
    SUMMARY.write_text(json.dumps(out, indent=1, default=str))
    return out


# ------------------------------------------------------------------------------------------------- Mac mini: run
def lock_holder():
    return y.lock_holder()


def locked(sub, k):
    """one chunk under mini_lock.sh run, with b2y_score's retry on exit 3 / 4 (nothing started)"""
    for attempt in range(1, 4):
        t0 = time.time()
        while lock_holder() is not None:
            if time.time() - t0 > WAIT_H * 3600:
                raise RuntimeError(f"the mirror's lock was held by pid {lock_holder()} for {WAIT_H} h")
            time.sleep(60)
        rc = subprocess.run(["zsh", str(HERE / "mini_lock.sh"), "run", sys.executable, str(Path(__file__).resolve()), sub, str(k)],
                            cwd=EFF).returncode
        if rc not in (3, 4):
            return rc
        hb(f"{sub} {k}: mini_lock.sh exit {rc} (nothing started), retry {attempt} of 3 in 5 min")
        time.sleep(300)
    return rc


def drive():
    T0 = time.time()
    status_write(stage="chain starting", started=now(), state="RUNNING", last_exit=None, pid=os.getpid(), verdict=None, error=None)
    hb(f"DRIVE chain pid {os.getpid()}")

    def wall():
        if time.time() - T0 > WALL_H * 3600:
            raise RuntimeError(f"wall budget {WALL_H} h used up")

    try:
        frozen_contract()
        n = len(a_chunks())
        for k in range(1, n + 1):
            wall()
            status_write(stage="step A", chunk=f"{k}/{n}", state="RUNNING")
            rc = locked("_runA", k)
            status_write(stage="step A", chunk=f"{k}/{n}", last_exit=rc, state="RUNNING")
            if rc:
                raise RuntimeError(f"step A chunk {k}/{n} exited {rc}")
        f = fit()
        ch = f.get("chosen") or {}
        hb(f"STEP A {f['verdict']}: check first {f.get('check_first', {}).get('met')}; {len(f.get('fitting') or [])} of 36 fit; "
           f"chosen {ch.get('name')} distance {ch.get('distance')}; probe checks "
           + "; ".join(f"{x['replay']} {','.join(x['joints'])} {x['rule']} {x['values']} {'met' if x['met'] else 'MISSED'}"
                       for x in (ch.get("judged") or {}).get("probe_checks", [])))
        if f["verdict"] in ("FIT", "PROBE_CHECK_MISSED"):  # a missed probe check fails the stage; step B still reports the lines
            n = len(b_chunks())
            for k in range(1, n + 1):
                wall()
                status_write(stage="step B", chunk=f"{k}/{n}", state="RUNNING")
                rc = locked("_runB", k)
                status_write(stage="step B", chunk=f"{k}/{n}", last_exit=rc, state="RUNNING")
                if rc:
                    raise RuntimeError(f"step B chunk {k}/{n} exited {rc}")
        v = verdict()
        sv = v["stage_verdict"]
        hb(f"VERDICT {sv['verdict']} ({sv.get('at', '')} {sv.get('why', '')} missed {sv.get('missed')}): Wf {v.get('Wf')}; "
           + "; ".join(f"({k}) {'met' if x['met'] else 'MISSED'} median {x.get('median', x.get('medians'))}"
                       for k, x in v.get("lines", {}).items()))
        status_write(stage="chain", state="DONE", last_exit=0, result=str(SUMMARY.relative_to(HERE)), verdict=sv["verdict"],
                     wall_h=round((time.time() - T0) / 3600, 2))
        hb("DONE chain")
    except BaseException as e:
        status_write(stage="chain", state="FAILED", error=f"{type(e).__name__}: {e}")
        hb(f"FAILED chain: {type(e).__name__}: {e}")
        raise


def check():
    """HANDOVER.md 0.2. (a) walk61 gain400 seeds 5000-5002 through the wrapped load with every knob at its default
    reproduce train/out/b2y_score/walk61_s5000__gain400.json episode for episode; (a2) the wrapper at S 2, F 10 equals
    --bam-friction-scale 2 --stiction-hard 10 on seed 5000; (b) method.step_A_check_first on the 2026-10-15 model
    (written to A_check_first.json, which the chain recomputes)."""
    rep, ok = [], True
    ref = {e["seed"]: e for e in json.loads(B2Y_REF.read_text())["episodes"]}
    fields = ("fell_at", "fall_dir", "max_tilt", "speed", "action_jumps", "win_jumps", "win_per10", "whole_per10")
    CELLS["_check"] = ("walk61", "walk", None, 0.25, 5000, False)
    for s in (5000, 5001, 5002):
        _, _, e = one(("_check", "off", OFF, s, 400, ["--kp-rl", "400"]))
        same = all(e[f] == ref[s][f] for f in fields)
        ok &= same
        rep.append(f"(a) seed {s}: b2i " + ", ".join(f"{f} {e[f]}" for f in fields) + f" | b2y equal {same}"
                   + ("" if same else " b2y " + ", ".join(f"{f} {ref[s][f]}" for f in fields)))
    _, _, ew = one(("_check", "wrap", dict(fs=2, lfs=1, hard=10), 5000, KP_ROBOT, []))
    _, _, ef = one(("_check", "flags", OFF, 5000, KP_ROBOT, ["--bam-friction-scale", "2", "--stiction-hard", "10"]))
    same = all(ew[f] == ef[f] for f in fields)
    ok &= same
    rep.append(f"(a2) seed 5000 KP 200: wrapper S2 F10 " + ", ".join(f"{f} {ew[f]}" for f in fields) + " | flags "
               + ", ".join(f"{f} {ef[f]}" for f in fields) + f" | equal {same}")
    cf = run_check_first()
    okb = cf["met"]
    for k_, x in cf["i_upright"]["replays"].items():
        rep.append(f"(b i) {k_} knobs off: upright {x['upright']}, settle tilt gain {x['settle_gain']} deg, sequence tilt gain "
                   f"{x['tilt_gain']} deg; tilt at pose starts {x['pose_starts']}")
    for v in VOLT_CHECK:
        rep.append(f"(b ii) {v} V loaded P 400 out-steps: " + "; ".join(f"{j} {cf['ii_fractions']['out'][f'{v}V'][j]}" for j in LEG_STEPPING + HEAD)
                   + " | back: " + "; ".join(f"{j} {cf['ii_fractions']['back'][f'{v}V'][j]}" for j in LEG_STEPPING))
    rep.append(f"(b) upright {cf['i_upright']['met']}; fit joints at {VOLT_CHECK[0]} V within {CHECK_FIRST}: {cf['ii_fractions']['met']}")
    for x in rep:
        print("[check]", x, flush=True)
    print("[check]", "(a) PASS" if ok else "(a) FAIL", "| (b) PASS" if okb else "| (b) FAIL", flush=True)
    sys.exit(0 if ok and okb else 1)


# ------------------------------------------------------------------------------------------- MacBook: launch, status
def launch(dry):
    s, h = block()
    info = assert_contract(s, need_open=not dry)
    assert sha16(POSES) == sha16(POSES_GUIDE), f"{POSES} differs from {POSES_GUIDE}"
    rail = json.loads((HERE / "../../../CURRENT-STATE.json").read_text())["facts"]["servo_rail_v"]["value"]
    assert f'"--volt", "{rail}"' in (HERE / "flight_eval.py").read_text(), f"flight_eval.episode does not run at servo_rail_v {rail} V"
    if not dry:
        freeze_contract()
    print(f"contract {CONTRACT} sha256 {h}: method and lines match (attempt {info['attempt_n']}, {info['attempt_verdict']}, "
          f"at most {info['max_attempts']})")
    print(f"step A: {len(GRID)} settings x {len(REPLAYS)} replays ({', '.join(REPLAYS)}) = {len(GRID) * len(REPLAYS)} in "
          f"{len(a_chunks())} chunks; {VOLT_A} V; poses {POSES.name} {sha16(POSES)} (= guide copy)")
    for lb, (pol, case, neck, vx, s0, inl) in CELLS.items():
        print(f"  {lb}: {pol} {POL[pol]}, {case}, neck {neck if neck is not None else 'default'}, vx {vx}, seeds {s0} to "
              f"{s0 + SEEDS - 1}" + ("" if inl else " (reported only)"))
    print(f"step B: {len(pairs())} cell-condition pairs (fitted, control) x {SEEDS} = {len(pairs()) * SEEDS} episodes in "
          f"{len(b_chunks())} chunks; KP_RL {KP_ROBOT}; {WORKERS} workers; wall budget {WALL_H} h; outputs {OUT}")
    remote = f"~/{MIRROR}"
    sh_cmd = "nohup zsh train/b2i_score.sh chain > /dev/null 2>&1 < /dev/null & echo $!"
    cmds = [f"zsh {HERE / 'mini.sh'} push", f"ssh mac-mini 'cd {remote} && {sh_cmd}'", "ssh mac-mini 'ps -o ppid= -p <pid>'   (must be 1)"]
    if dry:
        print("[dry] would run:\n  " + "\n  ".join(cmds))
        print(f"[dry] heartbeat on the mini: {remote}/{HB.relative_to(EFF)}, status {remote}/{STATUS.relative_to(EFF)}")
        return
    r = subprocess.run(["zsh", str(HERE / "mini.sh"), "push"], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"mini.sh push failed: {r.stderr[-800:]}")
    r = y.ssh(f"cd {remote} && {sh_cmd}")
    pid = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else ""
    assert pid.isdigit(), f"no pid from the mini: {r.stdout!r} {r.stderr!r}"
    time.sleep(3)
    pp = y.ssh(f"ps -o ppid= -p {pid}").stdout.strip()
    print(f"started chain on the mac mini: pid {pid}, parent {pp or 'gone'}" + ("" if pp == "1" else "  (EXPECTED PARENT 1)"))
    print(f"heartbeat: mac-mini:{remote}/{HB.relative_to(EFF)}; status: mac-mini:{remote}/{STATUS.relative_to(EFF)}")


def status():
    remote = f"~/{MIRROR}"
    r = y.ssh(f"cat {remote}/{STATUS.relative_to(EFF)}; echo ===; tail -n 1 {remote}/{HB.relative_to(EFF)}")
    js, _, last = r.stdout.partition("===")
    try:
        s = json.loads(js)
    except ValueError:
        print(f"no status file on the mini ({r.stderr.strip() or 'empty'})")
        return
    print(f"B2I {s.get('state')}: stage {s.get('stage')} chunk {s.get('chunk', '-')}, started {s.get('started')}, updated "
          f"{s.get('updated')}, last exit {s.get('last_exit')}" + (f", verdict {s['verdict']}" if s.get("verdict") else "")
          + (f", error {s['error']}" if s.get("error") else "") + f" | last heartbeat: {last.strip()[:240]}")


def pull():
    OUT.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(["rsync", "-a", f"mac-mini:{MIRROR}/{OUT.relative_to(EFF)}/", f"{OUT}/"], capture_output=True, text=True)
    print(r.stdout, r.stderr, f"exit {r.returncode}; {OUT}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["chain", "status", "pull", "_check", "_drive", "_runA", "_runB", "_verdict"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--dry", action="store_true", help="print the plan; no ssh job, no simulation")
    a = ap.parse_args()
    if a.cmd == "chain":
        launch(a.dry)
    elif a.cmd == "status":
        status()
    elif a.cmd == "pull":
        pull()
    elif a.cmd == "_check":
        check()
    elif a.cmd == "_drive":
        drive()
    elif a.cmd in ("_runA", "_runB"):
        try:
            (run_a if a.cmd == "_runA" else run_b)(int(a.args[0]))
        except Exception as e:
            hb(f"FAILED {a.cmd} {a.args}: {type(e).__name__}: {e}")
            raise
    else:
        v = verdict()
        print(json.dumps(v.get("stage_verdict")), v.get("Wf"))


if __name__ == "__main__":
    main()
