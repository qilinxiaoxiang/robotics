# Michael's step policy (rcn030_w918) against our S1 / S2 / S3: recipe digest

Read 2026-11-24 from `microduck_rl` branch `origin/pick-and-rise` (tip 4f3e695f) and `origin/step-runs` (cdcaad20), and
from this effort folder. Read only: nothing trained, simulated or committed. Paths without a branch prefix are
`microduck_rl` paths on `origin/pick-and-rise`; line numbers are from `git show origin/pick-and-rise:<path>`.
"Inference" marks what the files do not say directly.

## Bottom line

His model is walk61 itself, frozen, with a 6 deg pitch trim on its IMU input, plus a learned correction of at most
0.30 rad per joint that is pulled toward zero by an L1 cost. It was trained for 1500 iterations on a short-burst task
(forward pulses of 0.2 to 1.0 s at 0.25 m/s, then a dead stop and a look-down) on the 918 g body under main's robot
conditions plus servo read noise. Our S1 to S3 policies are a brand-new gait trained from random weights on Pollen's
full command range. His gait is walk61's gait by construction; ours is not, and the owner's complaints about ours
(toe-out, quick steps, stuttering turns, poor backing) are all ways in which ours differs from walk61.

His model has been trained and tested only for short forward bursts. It never trained on backward walking, sideways
walking, turning in place, turn rates above 0.3 rad/s, or forward walks longer than 5 s.

## 1. The picked model

- **Name and file.** `rcn030_w918` = run `walk_step_r7/rcn_l30` at iteration 1499, exported as
  `cmu/step/models/rcn030_w918.onnx`, sha256 prefix e77abb228c975be2 (`cmu/step/RESULTS.md` "The pick: rcn_l30 @ 1499";
  sha recomputed here from the blob, matches). Commit 7ae4b2ed.
- **Task.** `Mjlab-WalkStep-RCSNR13-FromWalk61-MicroDuck-CMU-Current` (`cmu/step/queues/round7.sh` lines 16-24,
  registered in `src/mjlab_microduck/tasks/__init__.py` lines 847-856 with `robot_conditions=True`, noise (1, 3)).
- **Inputs and outputs.** The standard 61-dim actor observation in, 14 joint targets out ("the usual 61 -> 14 graph
  with the normalizer baked in", `src/mjlab_microduck/tasks/residual_model.py` line 15). Gyro is obs 0:3 and gravity
  3:6 (`residual_model.py` line 45-46). The ONNX is one graph: `base(x) + cap * tanh(mlp(base.normalize(x)))`
  (`residual_model.py` line 127). It fills both the walk61 and the stand61 slot on the robot
  (`cmu/step/EXPERIMENT-rcn030.md` line 16; `cmu/step/arms.json` "slots").
- **walk61 runs inside it, frozen.** `FrozenBase` loads walk61's weights and its observation normalizer from the ONNX
  as buffers: no optimizer or normalizer update can move them (`residual_model.py` lines 3-9, 53-76). The base file is
  `WALK_ONNX = cmu/whole/runtime-overlay/models/walk61.onnx` (`src/mjlab_microduck/tasks/cmu_ball_dock_env_cfg.py` line
  58), sha256 prefix e36332d383997d51, the same file as on `origin/main`.
- **Pitch trim 6 deg (base only).** `--agent.actor.base-trim-deg 6` (`round7.sh` line 25): the base sees gyro and
  gravity rotated 6 deg about y, as walk_brain's IMU pitch trim would (robot total 4 + 6); the correction sees the true
  observation (`residual_model.py` lines 11-13, 44-50, 71). RESULTS.md round 2: "without it lambda 0.15 fell 65 of 160;
  with it every lambda 0.10-0.30 fell 0 of 140".
- **Correction network.** MLP 256-128-64 ELU, no own observation normalization (uses walk61's), Gaussian exploration
  with init_std 0.05, log std (`cmu_walk_step_env_cfg.py` lines 222-228). Its last layer is zero-initialised, so
  iteration 0 is exactly walk61 (`residual_model.py` lines 88-90).
- **Cap ("l30" / "lambda 0.30").** `--agent.actor.cap 0.30` (`round7.sh` lines 17, 24): correction =
  0.30 x tanh(mlp), so no joint target can differ from walk61's by more than 0.30 rad (`residual_model.py` line 94).
  "lambda" in his docs is this cap ("the correction's authority, rad per joint", `residual_model.py` line 11).
- **L1 term, weight 0.3.** `--agent.actor.l1 0.3` (`round7.sh` line 24). Added as a gradient hook on the correction:
  d/d(delta) of 0.3 x mean over batch of the sum over joints of |delta| (`residual_model.py` lines 7-8, 99-101). It is a
  loss on the actor, not a reward term. RESULTS.md round 2: L1 1.0 shrinks the correction to nothing, 0 jumps more,
  0.3 chosen.
- **Initialised from.** walk61 (zero correction), fresh, not warm-started; the warm-started arm `rcn_w45` was worse
  (`round7.sh` lines 4-5, 18; RESULTS.md round 7). A 50-iteration critic warm-up with the actor frozen, critic lr 1e-3
  (`__init__.py` lines 804-816, `WalkStepResidualRunner`). PPO lr fixed 3e-4, entropy 0, symmetry off
  (`cmu_walk_step_env_cfg.py` lines 229-232).
- **Iterations and envs.** 1500 iterations (picked 1499), 2048 envs (`round7.sh` lines 9, 24). The base recipe's
  episode length is kept (no `episode_length_s` set in the step task; value not read here).
- **Body.** `battery-v2m5-w918-20261123`, the 918 g body that `cmu/model/current.json` names since 2026-11-23
  (`round7.sh` line 2; `cmu/model/current.json` on the branch).
- **Loop timing as the robot's brain.** Action lag 3-5 physics steps of 5 ms (35-45 ms total), observation lags
  joint_pos 1, joint_vel 2, gyro 1, gravity 1 policy ticks (`cmu_walk_step_env_cfg.py` lines 89-93, 193-202).
  RESULTS.md round 2 calls this the change with the largest effect.
- **Noise and conditions.** Main's `robot_conditions.py` (identical on main and his branch): leg-speed gyro noise
  K = 0.3, joint_vel Gaussian sd 0.5, gravity +-0.02, joint_pos one tick old, 4 % dropped reads, BAM friction
  x1.0-1.5 (`src/mjlab_microduck/robot_conditions.py` lines 1-40). Plus servo position read noise drawn per episode
  in levels [1, 3]: level 1 = +-0.004 rad white, bias +-0.026; level 3 = +-0.016, bias +-0.06; joint_vel noise left to
  robot_conditions (`servo_noise.py` lines 27-36; `cmu_walk_step_env_cfg.py` lines 180-183). Randomisation narrowed:
  trunk CoM about +-6 mm whole robot (base_com x +-8, y +-5, z +-8 mm; reset +-5 mm; head +-5 mm), IMU misalignment
  2 deg (recipe 6), foot friction 0.6-1.3, pushes +-0.15 m/s (recipe +-0.3) (`cmu_walk_step_env_cfg.py` lines 73,
  95-104, 205-219). Curricula collapsed to their final stage (line 136).
- **Commands ("step-look-step").** `StepBurstCommand` (`src/mjlab_microduck/tasks/mdp.py` lines 8381-8498; settings
  `cmu_walk_step_env_cfg.py` lines 43-52, 84-87, 139-143):
  - every episode starts in a rest of 0.8-2.0 s; 20 % of episodes stand the whole episode (stand61's job);
  - a pulse: vx 0.24-0.26, vy +-0.01 (only keeps the input alive), wz +-0.3 with 30 % of pulses at wz = 0, for
    0.2-1.0 s; 15 % of pulses are "teleop walks" of 1.5-5.0 s at vx 0.18-0.32;
  - then exact zero for 1.5-4.0 s;
  - the policy sees the twist after walk_wired's per-tick low-pass (alpha 0.2), as on the robot; it gets no target and
    no odometry;
  - head: neutral through a burst and its stop; after 1.0 s of standing it looks down in 70 % of rests (head pitch
    0.35-1.10 rad absolute) and is back at neutral 0.6 s before the next burst (`StepLookHeadCommand`, mdp.py
    8532ff; cfg lines 75-80, 148-151).
  "Step-look-step" is the runtime this serves (`cmu/step/steplook.py`): burst, stop, look at the ball with the camera,
  plan the next burst, repeat. The camera closes the loop between steps.
- **Rewards.** The CMU velocity recipe's terms stay except: `track_linear_velocity` and `track_angular_velocity`
  removed; `upright` 2.0 -> 1.0, `head_pose_tracking` 2.0 -> 0.5, `head_pose_bias` -> 1.0 fixed (its curriculum
  removed) (`cmu_walk_step_env_cfg.py` lines 66-72, 154-169). Added (lines 55-64, 105-111, 157-177):
  - `step_position` +6.0: exp(-|e_xy|^2 / 0.025^2) to a reference point that moves 0.10 m per s of pulse along the
    commanded arc and then holds (mdp.py 8501-8504; reference in 8459-8470);
  - `step_position_l1` -6.0 per m: |e_x| + |e_y|, capped at 0.15 m;
  - `step_heading` +1.0: exp(-e_yaw^2 / 0.2^2);
  - `step_settled_speed` -8.0 per m/s: trunk speed once 1.0 s has passed after a burst, capped 0.2;
  - `step_progress` +8.0 while a pulse runs only: speed along the reference over 0.10 m/s, clipped to [-1, 1];
  - `action_acc_l2` -0.3; `leg_step_over` -10.0 on leg action steps over 0.3 rad per tick;
  - `fall` -500 (x dt = -10 per fall).
  Inherited and unchanged (inference: only the terms above are edited, so the rest keep the recipe's weights in
  `microduck_velocity_env_cfg.py` lines 277-355): pose 1.0, air_time 3.0, foot_slip -0.1, body_ang_vel -0.05,
  angular_momentum -0.02, action_rate_l2 -0.1, self_collisions -1.0, foot clearance and swing height.
  Reward audit before launch: standing earned 0.90 of walk61's reward with the recipe's weights, 0.77 as trained,
  limit 0.8 (RESULTS.md "Training"; `cmu/step/results/reward_audit.txt`).

## 2. Rounds 1 to 7

- **Round 1 (2026-11-22, commit 29561cae).** Cap 0.05 and 0.10, L1 0.1, battery-20261104 body (960.5 g), 4096 envs,
  1000 iterations. No checkpoint passed the deploy gate: cap 0.05 @750 failed one case by 1 mm, cap 0.10 @500 failed on
  action jumps. Loop timed 15-30 ms (too easy). (RESULTS.md first section.)
- **Round 2 (11-22 afternoon, 29561cae).** Body battery-v2m5-20261121 (1034.8 g); walk61 there creeps 20 cm back and
  falls (43 of 147). Changes in order of effect: brain loop timing 35-45 ms; 6 deg base pitch trim; IMU misalignment
  6 -> 2 deg and CoM DR about +-6 mm; progress term and fall cost; lambda sweep 0.05-0.30 (0.05 too weak) and L1 0 /
  0.1 / 0.3 / 1.0. (RESULTS.md "Round 2".)
- **Round 3 (29561cae).** Dropped reads 0-8 % and 0.18-0.32 m/s teleop walks added. Pick step015_v2m5 (lambda 0.15,
  L1 0.3, @749): 0 falls in 147 brain-sim runs against walk61's 43; failed the diagnostic tilt and jump bars.
- **Round 4 (11-22 night, b30db1c8).** 14 runs under servo read noise, level 3 fixed (SN3) or drawn in [1, 3] (SNR13),
  lambda 0.10-0.60, 2048 envs, plus two warm starts. Best snr_l45 @999: 0 falls over noise 0-3, 4 backward bursts in
  160. Drawn noise beat fixed; lambda 0.30-0.60 beat 0.10-0.20; warm starts among the worst. Stacked worst case still
  35-40 of 40 falls; its breaking factor is extra actuation delay.
- **Round 5 (11-23, b30db1c8).** snr_l45 continued to iteration 19,319: reward flat from about 3,000, no gain; later
  checkpoints slightly worse.
- **After merging main (11-23).** Main's deploy gate now adds the robot's motion-driven gyro noise and friction x1.25:
  every round 1-5 candidate falls in 7-9 of 10 gate cases (walk61 6). Conclusion: train under `robot_conditions.py`.
- **Round 6 (11-23).** Same, on the 1035 g body; discarded when main corrected the current body to 918 g (4cc1397e).
- **Round 7 (11-23 evening, d5017ce1 code, 7ae4b2ed results).** RC and RCSNR13 tasks on the 918 g body, lambda 0.30 /
  0.45 / 0.60 fresh from walk61 plus one warm start, L1 0.3, trim 6, 1500 iterations at 2048 envs. Pick rcn_l30 @1499.
  rc_l60 got worse with training; the warm start did not help; read noise at lambda 0.60 broke nominal walking.
- **Robot, 2026-11-24 17:01-17:07 (Shawn, office carpet; `origin/step-runs` cdcaad20,
  `cmu/step/robot-runs/20261124-170747/score-sheet.md`).** Waived on site by Shawn. walk61 baseline fell forward within
  4 s of Balance stand and was not repeated. rcn030: 3 step-look-step loops, 8 bursts of 1.3 s plus a manual 1.0 s
  straight walk and a 2 s turn in place at vtheta -0.3: no fall, no catch, pitch 2-3 deg between bursts; real 1.3 s
  bursts 16.6-23.0 cm (sim table 6.5 typical, 8.7 furthest); straight walking drifts left; each loop ended "ball not
  seen" because the ball leaves the frame when the duck is close.

## 3. How he evaluates

- **Selection ranking:** falls, then backward bursts, then action jumps, then distance (RESULTS.md round 4).
- **`cmu/step/diag_suite.py --stand-s 0`:** main's deploy gate (Balance stand start, robot gyro noise, friction
  x1.25, 7.2 V, 3 seeds per real case) against walk61's numbers on the old body: tilt within reference + 2 deg,
  distance, action jumps; 5 real cases decide, stress cases report only. rcn030: no fall in the 5 real cases, 3 falls
  in stress cases (drop8_imu35 x2, bare floor), fails the tilt bar (12.4-14.7 deg against 8.0-9.4 + 2) and distance at
  vx 0.25 / 0.2 (0.59 / 0.45 m against 0.69 / 0.48). Gate FAIL, `waived_by` empty in the repo.
- **`cmu/step/noise_eval.py`:** robot-brain sim, vx 0.25 for 0.6 / 1.0 / 1.3 / 8 s, 10 seeds each (40 runs per
  condition), servo read noise levels 0-3, worst cases, bare floor. rcn030 at levels 0/1/2/3: falls 0/0/0/0, backward
  0/1/2/16 of 40, jumps 0.4/1.6/6.5/55.5 per 10 s; worst_sn2 29 of 40 falls.
- **`cmu/step/runtime_check.py --cases all --stand-s 0`:** bursts through the brain, 10 conditions x 8 seeds x
  durations: 0 falls in 800 (walk61 on the 918 g body 69, nearly every burst about -22 cm backward); typical (furthest)
  2.4 (4.6) / 4.8 (5.8) / 6.5 (8.7) / 19.4 (23.4) cm for 0.8 / 1.0 / 1.3 / 3 s; peak brain tilt 9.1 deg.
- **`cmu/step/step_check.py --loop`:** batched closed-loop step-look-step to a ball 24-50 cm away (rounds 1-2).
- **Robot logs:** `trial_report.py` (jumps, tilt, falls, stale reads, read noise) and `odom_report.py`.
  The 11-24 trial report gives rcn030 1.8 jumps per 10 s over 351.8 s of walk mode, and read noise median 0.0003 rad
  position, 0.01 rad/s velocity. It also lists "falls 1, max tilt 90" for that log while the score sheet has no fall;
  the inventory in this folder (`inventory_rcn030.txt`) reads max tilt 15.9 deg over valid IMU rows, so the 90 most
  likely comes from invalid IMU rows (inference, not checked). The odom report failed (numpy missing).

## 4. His recipe against ours, point by point

- **Starting point.** His: walk61 frozen, correction from zero, 1500 iterations. Ours: S1 from random weights, 4000
  iterations (`cmu/finetune/kaggle/scratch_worker.py` lines 1-9; TRAIN-CONTRACT W/S1); S2 continues S1 seed 2 for 1000
  (to 4999, bw-s2c-b2); S3 continues b2 for 1000 (to 5999, bw-s3-w0-1, bw-s3-wh-2) (TRAIN-CONTRACT W/S2, S3;
  `s2-launch-20261123/COMMANDS.md`, `s3-launch-20261124/COMMANDS.md`).
- **What keeps the gait near walk61.** His: by construction, at most 0.30 rad per joint from walk61 plus an L1 cost of
  0.3; on 645 real states round 1's corrections were 0.15-0.29 rad mean distance from walk61 (RESULTS.md
  "Distance from walk61"). Ours: nothing; the gait is whatever the recipe finds on our body.
- **Network and PPO.** His: walk61 (fixed) + correction MLP 256-128-64, init_std 0.05, lr 3e-4 fixed, entropy 0,
  symmetry off. Ours: Pollen's 512-256-128 ELU, init_std 1.0, lr 1e-3 adaptive, entropy 0.01, obs normalization
  (`scratch_worker.py` lines 3-4).
- **Task and command range.** His: forward bursts at 0.25 m/s of 0.2-1.0 s, 15 % walks of 1.5-5 s at 0.18-0.32 m/s,
  turn only while walking forward at |wz| <= 0.3, exact-zero rests, 20 % standing episodes, look-down head in rests.
  Ours: Pollen's fixed ranges vx +-0.4, vy +-0.3, wz +-1.0 with standing envs ramped to 25 %
  (`microduck_velocity_env_cfg.py` lines 642-650, 794-804); S2 and S3 add half of straight envs at 0.25 m/s and the
  brain's heading hold in the loop; S3 Wh adds presses after a quiet stand through the deployed command path and
  phone head poses.
- **Reward.** His: velocity tracking removed; a moving reference point (position, heading, settle, progress) does the
  task; upright and head terms halved; jitter terms (action acceleration -0.3, leg step-over -10) and fall -500 added.
  Ours: Pollen's rewards unchanged in S1 to S3 (velocity tracking 2.0 / 2.0, upright 2.0, air_time 3.0 and the rest).
- **Noise and conditions.** His round 7: `robot_conditions.py` as is (gyro K = 0.3 constant), plus servo read noise
  levels 1-3, plus his own brain loop timing (action 35-45 ms, obs lags 1-2 ticks) and narrowed DR (IMU 2 deg, CoM
  +-6 mm, pushes +-0.15). Ours S2/S3: `--conditions robot` = the same six conditions but gyro K drawn per env in
  0.15-0.30, plus a hidden zero shift and IMU lag 0-2 ticks (`scratch_worker.py` lines 13-27); Pollen's own DR ranges
  and timing otherwise. S1 had no robot conditions.
- **Body.** Both 918 g battery-v2m5-w918-20261123 for the policies that matter (his round 7; our S2, S3). Our S1 trained
  on the 1034.8 g estimate.
- **Envs and iterations.** His 2048 envs, 1500 iterations. Ours 4096 envs, 4000 + 1000 + 1000.
- **Checkpoint choice.** His: two checkpoints per run (750, last) scored in the brain sim on falls, backward bursts,
  jumps, distance under noise levels and burst tests, then a waived robot video test. Ours: last save, sim screens that
  only reject, robot decides (S2, S3 pass lines in TRAIN-CONTRACT).
- **Stand slot.** His fills both slots (walk and stand). Ours: S1 kept stand61 in the stand slot; S3's pass line uses
  the policy in both slots.

## 4b. His recipe against our walk61 fine-tunes C1 and C2

Sources: TRAIN-CONTRACT.json line W, stages C1 and C2, attempt 1 (`command`, `result`, `robot_result`);
`microduck_rl/cmu/finetune/modal/finetune_worker.py` on main (lines 173-207 deltas, 529-556 walk61 load, 765-779 options).

- **walk61 frozen or trainable.** His: frozen buffers; only a separate correction trains (`residual_model.py` 53-108).
  C1/C2: walk61's MLP weights and normalizer loaded into the trainable PPO actor (`load_walk61_into_actor`, 529-556),
  so every walk61 weight moves; model_0 = walk61 (C1/C2 smoke).
- **What bounds the change to the gait.** His: hard cap 0.30 rad per joint (tanh) plus L1 0.3 on the correction.
  C1/C2: nothing; no cap, no distance or L1 term, rewards unchanged. Observed: C2's leg actions in the start transient
  1.2-3.5 rad against C1's 0.6 (C2 result).
- **Exploration noise.** His init_std 0.05, entropy 0, lr fixed 3e-4. C1/C2: init_std 0.25 (`--init-std` default,
  line 768; C2 log action std 0.244 -> 0.222), Pollen's adaptive lr after warm-up (line 1002), entropy as the recipe
  (inference: not overridden).
- **Critic and warm-up.** Both use a new critic with the actor frozen: his 50 iterations (critic lr 1e-3), C1/C2 100
  iterations (`--warmup-iters` 100, line 767).
- **Iterations and envs.** His 1500 at 2048 envs. C1/C2 300 (200 after warm-up) at 4096 (worker default, line 765;
  the push command does not override it, inference).
- **Body.** His battery-v2m5-w918-20261123 (918 g). C1/C2 battery-v2m5-20261121 (1034.8 g estimate, 116.8 g heavier
  than the weighed robot, per `cmu/model/current.json` "historical").
- **Noise set.** His round 7: robot_conditions (the same six values as batreal, shared code) plus servo read noise
  levels 1-3, plus brain loop timing (action 35-45 ms, obs lags 1-2 ticks), narrowed DR (IMU 2 deg, CoM +-6 mm, pushes
  +-0.15). C1: Pollen's noise and DR, foot friction widened to 0.4-1.3. C2: C1 plus batreal = robot_conditions.
  Neither C1 nor C2 has the brain loop timing or the narrowed DR.
- **Default pose and zero shift.** His: walk61's default, no zero shift modelled (inference: no zero-shift setting in
  `cmu_walk_step_env_cfg.py` or `robot_conditions.py`), plus a 6 deg pitch trim on the base's IMU input. C1/C2: the
  brain's zero shift (left hip roll +5.5, right hip roll -3.5, head roll -3.5, head yaw -5 deg) as the shifted default;
  no pitch trim.
- **Commands.** His: forward bursts at 0.25 m/s, rests at exact zero, 20 % standing episodes, turn only at |wz| <= 0.3
  while moving, look-down head in rests; tracking rewards replaced by a moving reference point, jitter and fall costs.
  C1/C2: Pollen's commands (vx +-0.4, vy +-0.3, wz +-1.0) and rewards unchanged.
- **Results.** C1 robot 11-22: fell in 3 of 3 balance stands and 2 of 4 straight walks. C2 robot 11-22: stood (6 of 6)
  but fell in 7 of 7 straight walks across both seeds, turns "like skating". His rcn030 robot 11-24: 0 falls in 8 bursts
  of 1.3 s, 3 loops, plus a 2 s turn in place at -0.3.
- **Which of these his own rounds show to matter.**
  - Bounding the change: no round of his ran without the cap. His cfg cites the fine-tunes' distance from walk61 on 645
    real states: t2b 0.22 rad walked like walk61, ft3 0.43 lost balance 3 of 3, T1 0.71 fell 2 of 5, nudge 1.05 fell
    (`cmu_walk_step_env_cfg.py` lines 8-10). Round 2 ablation: correction x0 (trimmed walk61) drifts up to 12 cm at rest
    with 20 jumps per run, x0.5 fixes most, x1 best, x1.5 worse; 0 falls in 160 at every scale.
  - Cap size: 0.05 too weak (round 2), 0.10 failed on jitter (round 1), 0.30-0.60 beat 0.10-0.20 under read noise
    (round 4), 0.60 with read noise broke nominal walking and rc_l60 degraded with training (round 7).
  - L1: 1.0 shrinks the correction to nothing, 0 gives more jumps, 0.3 chosen (round 2).
  - Loop timing: training at the brain's 35-45 ms made the training sim reproduce the brain sim (round 2, largest effect).
  - Pitch trim: without it lambda 0.15 fell 65 of 160, with it 0 of 140 (round 2).
  - IMU misalignment 6 -> 2 deg and CoM DR narrowed: walk61 falls in training 1.5 -> 0.06 per env-minute (round 2).
  - Noise: servo read noise drawn 1-3 beat level 3 fixed (round 4); servo read noise alone did not survive the gate's
    gyro noise (7-9 of 10 gate falls after the main merge), training under robot_conditions brought gate falls to 3, all
    in stress cases (round 7).
  - Warm starts from an earlier correction were among the worst (rounds 4 and 7); longer training did not help (round 5).
  - Not tested by him: the zero shift, the 1035 g against 918 g body on the same recipe in one comparison (round 6
    was discarded), and a fine-tune of the whole walk61 network.

## 5. What his model does not cover that ours must

Line W acceptance needs zero-command standing, straight walks, and 6 s turns in place at vtheta 0.5 both ways
(TRAIN-CONTRACT W `acceptance_on_robot`; S1 pass line); S3's line adds backward presses.
- **Backward walking:** never commanded (vx 0.24-0.26 and 0.18-0.32 only, `cmu_walk_step_env_cfg.py` lines 43-44).
- **Sideways walking:** vy +-0.01 only (line 45).
- **Turning in place:** never trained; every pulse has vx from the burst range, and wz is drawn with it (mdp.py lines
  8449-8451). Turn rate at most 0.3 rad/s against our 0.5 requirement. The robot run had one 2 s manual turn in place at
  -0.3 that did not fall (score sheet run 3); nothing at 0.5.
- **Continuous walking:** pulses at most 5.0 s (`LONG_PULSE_S`, line 87); the gate's 10 s walks ran short on distance
  (0.59 m at vx 0.25 against 0.69). On the robot only bursts of 1.3 s or less were run.
- **Head while walking:** neutral during bursts (within +-0.05 to +-0.07 rad); the look-down happens only while
  standing. Phone head poses while walking are not trained.
- **Zero-command standing:** covered (rests of 1.5-4 s, 20 % standing episodes, settle-speed cost); on the robot it
  stood at pitch 2-3 deg between bursts, but the 30 s V1 stand block was not run for rcn030.
- **Forward lean:** the 6 deg trim makes it walk 12.4-14.7 deg tilted in the gate sim (bar 10-11.4).

## 6. Running his training from our main branch

- `src/mjlab_microduck/tasks/cmu_walk_step_env_cfg.py` is **not** on `origin/main`; nor are `residual_model.py`,
  `servo_noise.py` or `cmu_ball_dock_env_cfg.py`. Present on main and identical: `robot_conditions.py`, walk61.onnx at
  `cmu/whole/runtime-overlay/models/walk61.onnx` (same sha), `_collapse_curricula_to_final`
  (`microduck_velstand_env_cfg.py` line 517).
- `origin/pick-and-rise` is 106 commits ahead of main and 4 behind (merge base 5aa4226e). A trial merge in memory
  (`git merge-tree --write-tree origin/main origin/pick-and-rise`, nothing checked out) conflicts in 4 files:
  `cmu/finetune/kaggle/kaggle_job.py`, `cmu/mac/brain_sim_check.py`, `src/mjlab_microduck/tasks/__init__.py`,
  `src/mjlab_microduck/tasks/mdp.py`. Main's side of `cmu_asbuilt.py` (flight-pack helpers, 144 lines) and
  `cmu_skill_env_cfg.py` merge without conflict.
- A narrower port is possible: the step task imports only `WALK_ONNX` from `cmu_ball_dock_env_cfg.py`, but that module
  pulls in the seeing-pix and static-grasp task modules (`cmu_ball_dock_env_cfg.py` lines 52-55), so either the whole
  dock chain comes along or the one constant is redefined. Needed for the step task alone: `cmu_walk_step_env_cfg.py`,
  `residual_model.py`, `servo_noise.py`, the mdp.py additions (`StepBurstCommand`, `StepLookHeadCommand`,
  `DroppedReadJointPositionAction`, the five `step_*` rewards, `leg_action_step_over_l2`, `action_acc_l2` if absent),
  the `WalkStepResidualRunner` and task registrations from `__init__.py` lines 798-856, and the eval scripts under
  `cmu/step/` (`diag_suite.py`, `noise_eval.py`, `runtime_check.py`) plus his `brain_sim_check.py --servo-noise` change.
  Whether `action_acc_l2` exists on main was not checked.
- His queue runs `uv run train` on his own Linux machine (`round7.sh` line 7, `/home/linok/...`), not through our
  Kaggle or AWS workers; our `scratch_worker.py` cannot load a residual actor as it is (inference: it builds
  `MicroduckRlCfg`'s plain MLP).
