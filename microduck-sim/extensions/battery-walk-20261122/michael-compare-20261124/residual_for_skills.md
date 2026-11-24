# Can Michael's capped correction be put on sitstand61 and groundpick61? Facts for the decision

Read-only, 2026-11-24, on the MacBook. Nothing trained, simulated, evaluated or committed. `microduck_rl` paths with the
prefix `pr:` are read with `git show origin/pick-and-rise:<path>` (tip 4f3e695f); other `microduck_rl` paths are the
working tree on main. Effort paths are relative to `extensions/battery-walk-20261122/`. The walking recipe itself is in
`recipe.md` next to this file and is not repeated. "Inference" marks what no file states.

## Bottom line

- The code is generic for any policy exported the standard way. sitstand61 and groundpick61 are the same graph as walk61
  (61 in, 14 out, Sub, Div, 3 x Gemm+Elu, Gemm, the same initializer names). `FrozenBase` loads all three without a
  change. The pitch trim rotates obs 0:6 (gyro, gravity), and those slots mean the same in all three. Action scale is
  1.0 in all three tasks, so the cap is in rad everywhere.
- Only the ONNX actor is needed. Pollen's full checkpoints are not used by the residual route.
- Nothing like his walking result exists for a skill. He never trained a correction on a skill, and no frozen-skill trim
  test is on record anywhere, in his branch or in our folders. His skill-like rounds (kneel, nudge, dock) were
  fine-tunes or separate commanders. They ran on the retired 901.6 g Plugged body. On the robot the nudge fell and the
  dock never docked. The kneel never ran on the robot.
- The sizes on record are mixed against the 0.30 rad cap. The stand retarget needs about 0.20 rad at ankle and hip
  (under the cap). The seat retarget needs ankle -0.357 (over the cap). The bend failure is not a small offset: on
  the 918 g body groundpick61 pitches 60 deg away from where it pitches on Pollen's body within 0.6 s.
- Porting is small in code: about 100 to 150 lines in `skill_worker.py` plus a residual-aware ONNX loader for our reads
  and audits. The reads and the audit would refuse a residual ONNX today.

## 1. Is the residual actor generic, and what does it need from the base?

What `residual_model.py` needs (`pr:src/mjlab_microduck/tasks/residual_model.py`):
- An ONNX path (`ResidualModelCfg.base_onnx`, line 38). `FrozenBase` reads only initializers, never runs the graph. It
  needs `obs_normalizer._mean`, one initializer whose name starts with `onnx::Div`, and `mlp.{0,2,4,6}.weight/bias`
  (lines 32, 59-64). It assumes ELU between layers and none after the last (lines 72-76).
- Input size: `pitch_trim_matrix(deg, dim=61)` is called with the default 61 (lines 44, 58). The input size is
  otherwise taken from the env (`model.obs_dim`, line 122). The output size is the base's last layer (14).
- Normaliser: the base's own normaliser is used for the base and for the correction. The correction's own
  normalisation is forced off (line 84; `cmu_walk_step_env_cfg.py` line 225 `obs_normalization=False`).
- Where the trim is applied: in `FrozenBase.forward`, `obs @ trim.T` before normalisation (line 71). It is a rotation
  about y by `base_trim_deg` of gyro (0:3) and gravity (3:6) (lines 44-50). The correction sees the untrimmed
  observation (line 98). The value is set on the command line, `--agent.actor.base-trim-deg 6`
  (`pr:cmu/step/queues/round7.sh` line 25). The docstring calls it "trim 4 + base_trim_deg on the robot" (line 12).
- The exported ONNX is one graph, `base(x) + cap * tanh(mlp(base.normalize(x)))` (line 127). Input `obs` [1, 61],
  output `actions` (lines 129-138).
- Only the walking step task uses it. `git grep ResidualModelCfg origin/pick-and-rise` finds only
  `cmu_walk_step_env_cfg.py` lines 40 and 224-228.

The base ONNX files, inspected 2026-11-24 with `microduck_rl/.venv/bin/python` (onnx 1.22.0; `~/.venvs/microduck-dyn`
has no onnx). The script is in this session's scratchpad, `onnx_inspect.py`:
- walk61.onnx sha256 e36332d383997d51; sitstand61.onnx c6c40e35e726eabd; groundpick61.onnx ffbf5109982ff999;
  stand61.onnx 1569268713e40dee. All are in `cmu/whole/runtime-overlay/models/`, the same set on main and on his branch.
- All four: input `obs` [1, 61], output `actions` [1, 14], ops `Sub, Div, Gemm, Elu, Gemm, Elu, Gemm, Elu, Gemm`,
  layers 512-256-128-14, initializers `obs_normalizer._mean` (1, 61) and `onnx::Div_24` (1, 61). None of the keys
  `FrozenBase` needs is missing.

Observation layout: the same 61-D order in all three (AGENTS.md invariant "48 base proprioception + 13D command block
[twist(3), head_pose(4), body_pose(6)]"). The base part is gyro 0:3, projected gravity 3:6, joint pos 6:20, joint vel
20:34 and last action 34:48. The differences are only in what the command slots carry:
- walk61: twist = vx, vy, wz (normaliser sd 0.214 / 0.139 / 0.523); head 51:55 live (sd 0.48 / 0.48 / 0.61 / 0.14);
  body 55:61 live but small (sd 0.013 to 0.039).
- sitstand61: slot 48 = the sit flag, 0 stand and 1 sit (`microduck_sitstand_env_cfg.py` lines 3-4, 596-618; mean
  0.50, sd 0.51). Slots 49-50 are zero (sd 0.01). The head command 51:55 is live but narrow (sd 0.129 / 0.129 / 0.16 /
  0.043), and body 55:61 is zero padding (lines 585-594).
- groundpick61: slots 48-49 = cos and sin of 2 pi phase, slot 50 = 0 (`OFFICIAL-RECIPE.md` line 62; cfg lines
  459-467; mean about 0, sd 0.717). Head and body 51:61 are zero padding (cfg lines 445-456; sd 0.01 everywhere).
- Obs noise and delay differ per task: IMU lag 0-3 ticks in the ground pick (cfg lines 390-395) and 0-1 in the sit
  (lines 524-531). Both have joint_vel lag 1, encoder bias and IMU misalignment DR as walking.

What would have to change to wrap sitstand61 or groundpick61:
- In `residual_model.py`: nothing. Point `base_onnx` at the other file. The trim acts on the same slots.
- In the training cfg: a skill task must carry `ResidualModelCfg` as its actor. The skill runner cfgs on main use the
  same rsl_rl API (`actor=RslRlModelCfg(...)`, `microduck_sitstand_env_cfg.py` 977-987, ground pick 670-680), and
  main's venv has `rsl_rl.models.mlp_model` and `mjlab.rl.RslRlModelCfg`, which `residual_model.py` imports. Inference:
  no library change is needed.
- Inference, a caution: the correction MLP reads the base's normalised input. For the sit, the head slots are divided
  by 0.129, so a head command of 1.1 rad reaches the MLP as about 8.5. Head commands should stay in the base's trained
  range.

## 2. The 6 deg pitch trim: how it was chosen and what it did before training

How it was chosen:
- It came from a sweep of the frozen walk61 through the robot brain in sim. That is round 2, 2026-11-22, commit
  29561cae, `pr:cmu/step/results/round2/sweep_trim.json`. The body was battery-v2m5-20261121 (1034.8 g), not 918 g.
- The swept value is walk_brain's IMU pitch trim, with the sim's sensor mounted at 4 deg (`pr:cmu/step/runtime_check.py`
  lines 11-12). Inference: sweep value 4 is the robot's normal setting, so the residual's +6 corresponds to sweep value
  10. The files do not state the mapping.
- No document gives the reason for picking 6. Of 32 runs per value (8 per burst length 0, 0.6, 1.0, 2.0 s), the
  falls were:
  - trim -2: 27 falls; trim 0: 19; trim 1: 18; trim 2: 18; trim 3: 13.
  - trim 4: 5 falls (26 runs went backward); trim 5: 1 (31 backward).
  - trim 6: 0 falls (29 backward; at-rest median -18.6 cm).
  - trim 8: 0 falls (19 backward); trim 10: 0 falls (22 backward).
  Summary from this session's scratchpad `sweep_sum.py`.
- The companion ankle sweep `sweep_ankle.json` (stand 1 s first) gave 0 of 6 falls only for an ankle lean of 0.04 to
  0.08 rad, and 6 of 6 falls elsewhere. RESULTS.md line 75: "No knob (pitch trim, ankle pose) fixes both" (the creep
  and the falls).

What the trim did before any training (`pr:cmu/step/RESULTS.md`):
- Round 2 table, line 89: "without it lambda 0.15 fell 65 of 160; with it every lambda 0.10-0.30 fell 0 of 140". That
  compares trained corrections, not the base alone.
- The trimmed base alone, without any correction (correction x0), line 101: 0 of 160 falls, "drifts up to 12 cm at rest
  and jumps 20 per run". x0.5 fixes most of it, x1 is best and x1.5 is worse. Body: 1035 g.
- walk61 untrimmed on the 1035 g body: 43 falls in 147 brain-sim runs and about 20 cm backward creep (lines 74-75).
- On the 918 g body there is no trim-0 against trim-6 table for the frozen base. The untrimmed walk61 numbers are:
  69 falls in 800 brain-sim bursts, "nearly every burst backward (about -22 cm)" (line 256); in the gate it does not
  walk in nominal or at vx 0.2 and falls at vx 0.25 and imu_pitch4 (lines 234-235). On the robot, 2026-11-24, the
  walk61 baseline "fell forward within 4 s of Balance stand" (`recipe.md` line 124).
- The robot's own trim test (ours): walk61/stand61 on the 3000 mAh backpack, 2026-11-22 18:48-19:26, brain trim 4, 6
  and 8: 9 of 10 attempts fell (`BACKTEST-20261123.txt` lines 51-56). A brain trim alone did not rescue walk61 on the
  robot.
- Cost of the trim: the final pick walks 12.4 to 14.7 deg tilted in the gate against a bar of 10 to 11.4 (RESULTS.md
  lines 232-233).

Frozen-policy trim or offset tests for groundpick61 or sitstand61 on 918 g:
- None exists. I searched his branch (`cmu/step`, `cmu/kneel`, commit messages) and our effort folder for "trim",
  "pitch_trim", "base_trim", "residual", "lean_torque", "compensat" and "ky2". No skill run with a trimmed or offset
  base turned up.
- The only planned one has not run: the sit reads with "the trunk-pitch reading offset by +4 and by -4 deg (the robot's
  untested IMU trim)" (`PLAN-RESTART-20261124.md` line 175).
- The audit's "mass compensation" is a force, not a trim (`microduck_rl/cmu/finetune/kaggle/skill_audit.py` lines
  23-27, 105-126). Every policy-driven case gets an upward force `(m_current - m_pollen) x g` at each body's centre
  of mass, so gravity loads the joints as on Pollen's 737 g body while the reward sees ours. 918.0 - 737.2 = 180.8 g
  are lifted (`audit-a/*.json` `body_g`, `pollen_body_g`). It is not a robot-realisable knob. It does show what removing
  the extra load does:
  - groundpick61 compensated: 3.81 falls per env-minute, reward 9.14 per s. On the real 918 g dynamics: 44.5 falls per
    env-minute, 3.74 per s (`k1-launch-20261124/audit-a/gp_pollen.json`, intended vs intended_real).
  - sitstand61 compensated 5.73 per s, real 3.42 per s (`audit-a/sit.json`). The sit env has no fall termination, so
    its 0 falls mean nothing.
  - `lean_back` adds a backward torque on the trunk while seated. It is a degenerate case for the audit, not a
    correction.
- The KY replays (stand61 for 2 s at zero command, then the skill, robot conditions, pushes off;
  `ky-20261124/yardstick.txt`, `ky2-cells/`, `controls/`):
  - groundpick61 on Pollen's 737 g body: 0 of 20 falls, 20 of 20 held 4 s.
  - groundpick61 on the 960 g battery-20261104 body: 15 and 12 of 20 skill falls (seeds 1 and 2), all backward;
    9 of 20 under official conditions.
  - groundpick61 on the 918 g body: 15 and 18 of 20 skill falls, all backward, plus 5 and 1 falls already in the
    stand61 phase. Skill fall time median 0.78 s (0.64 to 1.24) and 0.72 s (0.28 to 1.82). Hold reached 1 and 0.
  - sitstand61 on the 918 g body: 16 of 20 skill falls, all backward, median 0.68 s (0.46 to 5.08), plus 4 in the
    stand phase. Seated 1, rose 0. On the 960 g body: 18 of 20, median 1.02 s. On Pollen's body: 2 of 20 falls, rose
    17.

## 3. His pick-and-rise rounds, 2026-11-12 to 11-20

None is a residual on a frozen base. All trained on the Plugged body (901.6 g, retired; `pr:cmu/step/RESULTS.md`
line 64, `pr:cmu/kneel/RESULTS.md` lines 4, 104). No bend or kneel of his works on the battery body. None was trained
on it ("registered as -CMU-Battery-20261104, but they have not been trained on it", kneel RESULTS line 105).

- 10cf87bb (11-18), dock and kneel-rise.
  - Kneel kr-*: a fine-tune of rise-s1 (the pixel seeing-pick rise, 61-D), blinded, warm-started from its ONNX with a
    50-update critic warm-up.
  - Dock bd-a: a separate 20-D to 6-D commander that writes the twist and head slots of the frozen walk61.
  - Sim: kneel kr-c 63 % held at +-1 cm; dock bd-a2 59 % inside the kneel box; chained about 30 % (kneel RESULTS
    lines 8-15).
- 1bd9ae91 (11-18), nudge and sighted kneel.
  - Nudge wn-*: a fine-tune of walk61 (all weights).
  - wn-b@750: 97 % within 1 cm, 100 % still, 0 falls (walk61 under a P-command: 56 %, 76 %).
  - Sighted kneel ks-a, b, c: fine-tunes of rise-s1. All three degraded it. "rise-s1 untrained is the best kneel" at
    0.67 / 0.49 / 0.34 (lines 161-186).
- 1a3e4b9a (11-18), warm start from the full checkpoint.
  - Rebuilding the actor from the ONNX with a fresh critic degraded rise-s1 even in its own task: ctl-own 0.43 against
    0.74.
  - A full-checkpoint warm start (critic included) improved it: ks-e@250 held 0.80 / 0.61 / 0.42. The rule he wrote:
    "if the source run's .pt exists, start from it, not from its ONNX" (lines 240-257).
- 19fc40be (11-18), ks-f: ks-e resumed to 999. @750 held 0.79 / 0.71 / 0.64; chain 52 % (lines 259-272).
- 1f41e774 (11-19), bd-b: the dock commander over wn-b instead of walk61. @2000: 100 % still, 98 % within 4 cm,
  0 falls; chain 62 % (lines 299-312).
- 2a210a91 (11-19), kneel on the dock's ends (ks-g, ks-h, fine-tunes from full checkpoints) and the dock target moved
  forward (bd-c, a resume). Ball-only chain 0.738 for bd-c@2400 to ks-h@749 (lines 333-360).
- 9cf2c7df (11-20), servo-noise SN1 twins, each warm-started from its clean parent, plus the retry dock bd-wide.
  wn-sn1 to bd-wide@3798 to ks-sn1@749: first attempt 0.760 / 0.707 / 0.619 at L0 / SN1 / SN2; two attempts 0.846 /
  0.807 / 0.731 (lines 399-438).
- Robot results:
  - 11-20, dock: 3 runs, 0 docks, 1 fall. The camera hand-off gave the commander "ball not visible"
    (`pr:cmu/kneel/DOCK-ROBOT-TEST-20261120.md`).
  - 11-21, tethered, no battery on the back (`pr:cmu/kneel/DOCK-ROBOT-TEST-20261121.md`). Dock: 1 run, tipped forward
    at the head_pitch 1.3 scan pose before docking. Nudge: 1 press, fell, its leg odometry ran 7 cm past a 2.5 cm
    target. walk61 bursts: 4 stable.
  - The kneel ks-* and the pixel pick: no robot run on record in the branch. Inference from the grep: only the 11-12
    hold-on plan `pr:cmu/pick_rise/ROBOT-TEST.md`.

The table of distance from the base on 645 real states. It is the action distance from walk61 on logged robot walk61
states, the mean over states of the L2 norm over the 14 joints:
- t2b 0.22: "walked like walk61". ft3 0.43: "lost balance 3 of 3". T1 0.71: "fell 2 of 5". Nudge (wn-b) 1.05:
  "fell" (`pr:src/mjlab_microduck/tasks/cmu_walk_step_env_cfg.py` lines 8-10; `pr:cmu/step/real_distance.py` line 4).
- t2b, ft3 and T1 are main's walk61 fine-tunes, not his. The source is `cmu/finetune/modal/FINETUNE-DELTA.md` lines
  616-617: 649 states, gate 0.25, t2b 0.208 final / 0.221 best PASS, t2a 0.320 FAIL, T1 0.711. The nudge is his.
- His capped corrections in round 1: cap 0.05 gave 0.155 (max per joint 0.05); cap 0.10 gave 0.290 (0.10)
  (`pr:cmu/step/results/real_distance.json`).
- No distance is on record for rcn030 (cap 0.30) or for any skill policy.
- Inference: a 0.30 per-joint cap allows up to 0.30 x sqrt(14) = 1.12 in this L2 measure. The cap alone does not keep
  a correction inside the 0.22 "walked like walk61" distance; the L1 cost and the training do.

## 4. How the frozen bases behave on the 918 g body at the start of their motion, and how large a correction is needed

walk61:
- Sim, 918 g: 69 falls in 800 bursts, nearly every burst about -22 cm backward (`pr:cmu/step/RESULTS.md` line 256).
- Robot, 11-24: fell forward within 4 s of Balance stand (`recipe.md` line 124).
- Robot, 11-22, 3000 mAh pack, brain trims 4, 6 and 8: 9 of 10 attempts fell, stands at 0.8 to 10.6 s
  (`BACKTEST-20261123.txt` lines 51-56).

groundpick61:
- Sim, 918 g (`ky2-cells/bend_battery-v2m5-w918-20261123_s1.json`, trace means of 20 episodes):
  - The stand61 phase already leans back: pitch -10 deg 1.2 s before the skill.
  - After the phase step, the knee goes to 0.32 / 0.57 / 0.62 rad at 0.2 / 0.4 / 0.6 s while the pitch goes -10 /
    -15 / -36 deg (nose-up). 14 of 20 are down by 0.8 s and 20 of 20 by 1.4 s.
  - On Pollen's body the same policy goes to +11 / +21 / +27 deg nose-down by 0.6 s and holds +28 to +29
    (`controls/bend_pollen_robot.json`).
- Robot, 918 g, 2026-11-24 00:26 (`robot-logs-20261123/s2-night/owner_bend_sit.txt` lines 3-50, joint angles in deg).
  It does start the fold: pitch +14 deg and hips 65 to 69 deg at 0.4 s. Then the left hip opens first (L -28 against
  R +50 at 0.6 s). The pitch reverses to -9 and -52 deg, and it fell backward at 0.8 and 0.9 s, 2 of 2.
- Robot with the 650 mAh pack: 10 bends 11-02 to 11-17, holding hips 1.32, knees 0.51, ankles 1.32 rad and pitch
  34 deg (`k1-review-20261124/runs.md` line 122).
- A bend that runs the wrong way within 0.6 s is not a small offset on the base's joint targets. Inference: there is
  no number on record for the joint correction it would need.

sitstand61:
- Sim, 918 g, the K1 read (`k1-review-20261124/sit_ref_falls.txt` lines 59-60, digest lines 95-99): 100 of 100 falls,
  all backward. 89 come in the first 2 s under the stand flag, 70 of them from standing and 68 with the knees folding.
  My count from the digest: 86 within 1.3 s, median 0.72 s.
  - The read spawns standing with up to 8 deg random tilt, full-range head commands and pushes (lines 63-115). It
    measures the training stress set, not robot use.
- KY replay with a stand61 entry: 16 of 20 backward, median 0.68 s; seated 1, rose 0 (above).
- Robot, 918 g, 2026-11-24 00:27 (`owner_bend_sit.txt` lines 51-80). It sat: knees 72 deg (about 1.26 rad) at 1.4 s,
  trunk 8 deg nose-up. It held the seat for 2.2 s. After the stand command it fell backward 1.2 s into the rise.
- The torque check agrees (`ky-20261124/torque.txt`): seated at the robot's -8 deg the centre of mass is 51 mm behind
  the feet, so "it cannot lift off statically".

Sizes on record against a 0.30 rad cap:
- Stand: the HOME retarget for our body is ankle o -0.2029 and hip h -0.2025 (`k1-launch-20261124/retarget.txt` line
  77), under the cap. Ankle alone: o -0.109 (+6.2 deg). Hip alone: h +0.235 (+13.4 deg) (line 79). Our trained sit
  policies already stand about 7 to 8 deg forward, "mostly by an ankle offset near o -0.14" (line 64).
- Seat: the SIT retarget is ankle o -0.3572 and hip h +0.08 (lines 89-94). The ankle change is over the cap. The
  policies' own seated offsets (h +0.06 to +0.09, o +0.17) "do not raise the rear margin" (line 97).
- Margins: back-tip about the heel at HOME is 7.7 deg on Pollen's body and 2.6 deg on ours (line 80). The SIT keyframe
  tips back after 8.5 deg on ours against 16.5 on Pollen's (line 84).
- Bend: the ankle stop is 1.36 rad in our model; the stock fold reached 1.40 in sim (`PLAN-RESTART-20261124.md` line
  134). The official bend held 1.31 to 1.35 rad on the robot (line 214), so the stop costs at most 0.04 rad at the
  hold. The robot hold medians are hips 1.32 for the official bend against 0.225 for ours (`runs.md` line 122). That is
  a measure of our retrained policy, not of a correction to groundpick61.
- Walking, for scale: the base needed the 6 deg trim plus a correction capped at 0.30. Caps 0.05 and 0.10 failed;
  0.30 to 0.60 beat 0.10 to 0.20 (`recipe.md` lines 224-225).

## 5. What would have to be ported to train a correction on a frozen sit or bend base in `skill_worker.py`

Pollen's full checkpoints:
- Not needed. `FrozenBase` builds the base from the ONNX initializers alone (`residual_model.py` lines 56-64). The
  critic is new; his step tasks always start fresh, with a 50-iteration critic warm-up and the actor frozen
  (`pr:src/mjlab_microduck/tasks/__init__.py`, `WalkStepResidualRunner`, about lines 805-827).
- Inference, from his kneel finding (ONNX init with a fresh critic degraded rise-s1): that finding concerns
  fine-tuning the base's weights. With a frozen base and a zero-initialised last layer, iteration 0 is exactly the base
  (lines 88-90), and the base cannot degrade. The correction can still learn badly, and his warm starts from an
  earlier correction were among the worst (rounds 4 and 7).

Files and size of change (estimates):
- `src/mjlab_microduck/tasks/residual_model.py`: copy from the branch as is (138 lines). It is not on main
  (`recipe.md` line 256).
- `cmu/finetune/kaggle/skill_worker.py` (600 lines), about 100 to 150 lines:
  - New arguments `--residual-base ONNX` (with its sha256, as `--init-onnx-sha256` does), `--cap`, `--l1` and
    `--base-trim-deg`.
  - In `make_agent_cfg` (lines 150-157), set `actor = ResidualModelCfg(hidden_dims=(256, 128, 64),
    obs_normalization=False, init_std 0.05, log std, base_onnx, cap, l1, base_trim_deg)`. Set the algorithm to a fixed
    lr of 3e-4 and entropy 0 as his `walk_step_rl_cfg` does (`cmu_walk_step_env_cfg.py` lines 222-236). Symmetry is
    already off in both skill tasks (`ENABLE_SYMMETRY = False`, ground pick line 36, sit line 50).
  - A critic warm-up for this mode. The existing `--init-onnx-actor` freeze (lines 231-272) works on any actor through
    `getattr(..., "obs_normalizer")`. But `end_warmup` compares against the init ONNX and expects the adaptive
    schedule, so the residual mode needs its own short branch, or his 20-line runner logic.
  - Exclude it from `--init-onnx-actor` and `--init-checkpoint`.
  - `--warm-counter final` already exists (sit counter 60024, ground pick 48024 in the audits). His step task
    collapses curricula to their final stage because "the base was trained there" (`cmu_walk_step_env_cfg.py` line 26).
- The brain's loop timing (action lag 35-45 ms, obs lags 1-2 ticks), which he calls the change with the largest
  effect: port `_runtime_loop` (`cmu_walk_step_env_cfg.py` lines 193-202, 10 lines). It could go into
  `cmu_skill_env_cfg.py`'s `apply_skill_conditions` or behind a worker flag. Narrowed DR (`_narrow_randomisation`,
  lines 205-219) is optional. Servo read noise needs `servo_noise.py` (114 lines, not on main).
- Reads, audit and rehearsal: `skill_reads.py` line 124 and `skill_audit.py` load policies with
  `bend_terms._stander_from_onnx` (`cmu/finetune/flight/bend_terms.py` lines 130-150). It asserts the op list is only
  Sub, Div, Gemm and Elu (line 138). A residual ONNX adds MatMul for the trim, Tanh, Mul and Add, so the assert fails.
  The loader needs a residual branch (his `pr:cmu/step/step_check.py` lines 34-57 has one, about 25 lines) or
  onnxruntime. The robot brain runs rcn030 already, so a 61-to-14 residual ONNX fits a slot (inference: the sit and
  bend slots load the same way).
- Export: rsl_rl's `export_policy_to_onnx` calls `model.as_onnx`, and `ResidualMLPModel` provides it (lines 110-114).
  `skill_worker.py` exports through the runner (`export_policy_to_onnx`), so it should work without a change
  (inference; not smoke-tested).
- The cloud bundle (`aws_train.py`, `kaggle_job.py`) ships the repo source. The new module rides along if it is
  committed to the branch the bundle is built from (inference, not checked).
- Body: `skill_worker.py` line 67 allows only `MODELS = ("current",)`, the 918 g body, which is what a correction on
  our body needs.
