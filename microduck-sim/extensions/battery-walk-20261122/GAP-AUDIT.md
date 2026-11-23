# Training env against the robot now: gap audit for C2

2026-11-22, battery-walk-20261122. Training env = `microduck_rl/cmu/finetune/modal/finetune_worker.py --delta batshift
--cmu-config current` (task `Mjlab-Velocity-Flat-MicroDuck`, `src/mjlab_microduck/tasks/microduck_velocity_env_cfg.py`,
actuator `src/mjlab_microduck/robot/microduck_constants.py`, curricula collapsed to their last stage). Robot = the six
2026-11-22 brain logs in `robot-logs-20261122/` (3000 mAh backpack, walk61/stand61, zero shift on) and
`microduck-sim/CURRENT-STATE.json`. Robot spreads were computed on the Mac with the same script on robot logs and on
the CPU sim tick logs of `traj_fit/` (`base` = current model, shift, 7.9 V, drop 0.036, mu 0.4, no noise), so the
robot-minus-sim difference is what the model lacks, not the gait itself.

## Top line: uncovered gaps, ranked by expected effect on balance stand and walking

1. **Gyro vibration**: robot gyro tick-to-tick spread 0.79 / 0.75 / 0.76 rad/s (x/y/z, vx 0.25), CPU sim 0.33 / 0.16
   / 0.14; training adds uniform +-0.03 rad/s (sd 0.017). Fitted as noise sd = 0.25-0.35 x rms leg joint speed.
2. **BAM friction**: robot fit x1.25 (today) and x1.25-1.4 (2026-10-30); training draws x0.9-1.1.
3. **Joint velocity noise**: robot reported dq differs from the encoder's own position difference by sd 0.63-0.65
   rad/s walking, CPU sim 0.25; extra about 0.5 rad/s sd; training uniform +-0.25 (sd 0.14), about 3.5x too small.
4. **Servo read drops**: robot 2.2-4.4 % of walk-mode ticks today; training 0 %.
5. **Gravity vector spread**: robot tick-to-tick 0.016 / 0.018 (x/y), CPU sim 0.005 / 0.012; training +-0.01
   (sd 0.006), about 2x too small.
6. **Tick timing and joint age**: robot tick 21.1 ms median (47 Hz), loop p95 26 ms, stalls to 40-46 ms, joint reading
   17 ms old; training exactly 20 ms with a 0 ms joint position.
7. **Left lean at zero command**: robot roll +2.2 to +3.0 deg mean, sim 0.8; cause open (FAULTS H7). Inside the DR
   ranges, never the nominal.
8. **Left-leg compliance (play)**: robot trunk pitches about 10 deg across left single stance beyond the encoders, sim
   3 deg; batshift has no play. Low rank: 2-4 deg of play in the fit did not move the match.

Gaps 1 and 2 were found and fitted on 2026-10-30 (`guide/firmware/mac/jitter-20261018/README.md`, Conclusion: setting
`gndq0.25+fric1.4` ranks policies as the robot does). They were recorded as a setting for judging fine-tunes, never
moved into the training env, and the deploy gate's real cases take only volt, IMU hold, drops and delay from
CURRENT-STATE (`sim_real_condition`), so no gate could fail on them. The stock mjlab recipe had gyro noise +-0.2 and
joint velocity noise +-1.5 (`mjlab/tasks/velocity/velocity_env_cfg.py:85,97`); the duck config cut them to +-0.03 and
+-0.25 (env cfg lines 587, 590, comments "was 0.2", "was 2.0").

## 1. Sensing and control: what the policy reads and when (split: observation values, then timing)

### 1.1 Observation noise per channel (split: the four actor channels)

- **Gyro (base_ang_vel)**. Robot: diff sd 0.79 / 0.75 / 0.76 rad/s and rms 1.22 / 0.87 / 0.80 walking at leg rms
  speed 2.0 rad/s (app1122-184800 walk ticks); zero command 0.67 / 0.55 / 0.74 (184800), 0.74 / 0.56 / 0.66
  (pitch6). Ratio diff sd / leg rms 0.36-0.46 across every walking log 11-02..11-22, old and new backpack alike
  (`gyro_spread_logs.txt`). CPU sim base: diff sd 0.33 / 0.16 / 0.14, rms 0.60 / 0.26 / 0.36 (base_walk_s1). Training:
  `Unoise(-0.03, 0.03)` (env cfg :587), 0-1 step delay (:564-566), random-axis mount rotation (:595-598). **Not
  covered**, by a factor of about 30 in sd. Effect: a policy that never saw this noise feeds it straight into hip
  pitch and knee; at zero command it shows as action jumps (robot 8.6-10.3 per s, sim base 4.9). Evidence: with motion
  noise K 0.25 plus friction x1.25 the sim's walking gyro rises to 0.56 / 0.50 / 0.50 and its action jumps from 0.06 to
  2.2-2.5 per s (robot walk 10.9, the fit summary's robot median 7.7). The noise is motion driven: a constant white
  floor cannot reproduce the spread across policies (jitter README, "What single switches do"). Where the >5 Hz power
  comes from (trunk motion, play, IMU mount) is still unmeasured.
- **Joint velocity (joint_vel)**. Robot: reported dq minus (q now - q previous) / dt, sd 0.65 (walk) and 0.48-0.54
  (zero command) rad/s; with dq one tick older the residual grows to 1.2-1.5, so the reading is current, as in the sim.
  CPU sim (dq = true velocity): 0.25 walking, 0.29-0.37 stand. Per unit leg speed 0.32 against 0.18, so the robot
  carries about 0.5 rad/s sd that the sim lacks (encoder quantisation adds only 0.03). Training: `Unoise(-0.25, 0.25)`
  (:590, sd 0.14) and a fixed 1-step lag (:611-613). **Not covered**, about 3.5x. Effect: same loop as the gyro (joint
  speed feeds the hip/knee bounce); size not yet tested in a sim cell. New finding of this audit.
- **Gravity (projected_gravity)**. Robot: diff sd 0.016 / 0.018 / 0.002 walking, 0.016 / 0.014 / 0.004 at zero
  command (184800). CPU sim base 0.005 / 0.012 / 0.0006; with gyro noise and friction 0.007 / 0.013 (the gyro noise
  model does not touch gravity). Training: `Unoise(-0.01, 0.01)` (:588, sd 0.006, diff sd 0.008). **Partly covered**
  (y about right, x 2x short). Effect: smaller than gyro; pitch is the axis the robot falls on in balance stand.
- **Joint position (joint_pos)**. Robot: 4096-tick encoder, step 0.0015 rad (uniform +-0.0008). Training
  `Unoise(-0.001, 0.001)` (:589) plus a per-env bias +-0.015 rad (:85, :631). **Covered.**

### 1.2 Timing (split: sample rate, sample age, tick length, lost ticks)

- **IMU rate**. Robot: every tick had a new IMU frame (imu_seq changed on 100 % of walk ticks in all six logs today;
  CURRENT-STATE imu_rate_hz 50 is STALE, 16 days, but today's logs agree). Training: fresh every step. **Covered.**
- **Sample age and action latency**. Robot: IMU age median 21 ms (p95 29-30), joint reading 17 ms old
  (`imu_age`, `joint_age` fields). Training: IMU and gravity 0-20 ms (:564-570), joint position 0 ms, joint velocity
  20 ms, actuator command delay 3-6 physics steps = 15-30 ms (`microduck_constants.py:173-174`, timestep 5 ms). CPU sim:
  sensor 1 tick + action 1 tick. **IMU covered; joint position not covered (17 ms vs 0); servo-side action latency on
  the robot is unmeasured (unknown).** The jitter study found one extra tick of IMU delay topples stand61 in the CPU
  sim, so age is a sensitive axis.
- **Tick length and stalls**. Robot: tick 21.1 ms median, mean 21.5-21.6 (46-48 Hz), loop p95 26 ms, max 40-46 ms.
  Training: exactly 20 ms. **Not covered.** Effect: modest (5-8 % slower control, occasional 2-tick gaps).
- **Servo read drops**. Robot: fresh share 0.956-0.978 of walk ticks today (drop 2.2-4.4 %); CURRENT-STATE 0.036
  (STALE, 16 days). On a drop the brain skips the policy and holds the last goals. Training: no drop mechanism.
  **Not covered.** Effect: Y1 repro, drop 0.036 alone gave 1/10 balance-stand falls (`repro_fall/summary.txt`).

## 2. Actuation: the servo model (split: friction, gain, supply)

- **BAM friction**. Robot: CPU sim fit needed x1.25 today (`traj_fit/fit_summary.txt`, cells `*.fric125`); the
  2026-10-30 jitter fit x1.25-1.4. Unloaded leg breakaway at most 16 ticks (STALE, 10-19, feet off; right ankle foot-on
  not re-measured). Training: friction scale `(0.9, 1.1)` (env cfg :76, event :476-481); batshift does not change it.
  **Not covered.** Effect: more friction delays the response and, with the gyro noise, reproduces the robot's shaking;
  friction alone does not (jitter README).
- **PD gain**. Robot: walk mode KP 200 in every log today. Training: kp_fw 200 (`microduck_constants.py:167`), gain
  DR off (env cfg :33). **Nominal covered, no spread.** Unit-to-unit gain is unmeasured; KP 160 in the CPU sim raised
  jumps 2-4x, so the policy is sensitive to it.
- **Supply and current**. Robot: battery 7.5-7.9 V median while walking (battery_dv 75-79, minimum 7.2), 8.1 V no
  load; leg current p99 under 1.25 A, max 1.64-1.78 A, above 1.47 A on 0.02-0.12 % of ticks. Training: vin 6.5-8.2 V
  with sag gain 0-0.2 (`microduck_constants.py:169-171`), BAM current limit 1.47 A. **Covered.** CURRENT-STATE
  servo_rail_v still says 7.15 V (charger pack, 11-21); the gate's `--volt` reads that fact, the repro scripts pass 7.9.

## 3. Structure: masses, zeros and compliance (split: mass, zero and mount offsets, compliance)

- **Mass and centre of mass**. Robot: battery-v2m5-20261121 manifest, component estimate, not weighed
  (`battery_sim_model_20261104`: masses_weighed false); +74 g and COM 3.6 mm further back against the 650 mAh pack.
  Training: that manifest, mass and inertia x0.95-1.05 (:73), trunk COM +-15 mm (curriculum last stage, :850-868),
  head COM +-10 mm. **Covered in range; the nominal is an estimate (unknown).** COM -4 mm in the CPU sim fells every
  walk, so a weighing error of that size matters.
- **Zero shift and encoder offsets**. Robot: shift left hip roll +5.5, right -3.5, head roll -3.5, head yaw -5 deg.
  Training: the same shift as the default pose (`finetune_worker.py:182-183, 469-470`), encoder bias +-0.86 deg.
  **Covered.**
- **IMU mount and pitch trim**. Robot: brain pitch trim 4 deg (6 and 8 tried today), never measured independently
  (`sensor_and_zero_offsets_in_code`: grandfathered); charger-pack raw IMU pitch 7.2-8.3 deg at quiet stand. Training:
  random-axis mount error up to 6 deg (:84). **Covered in magnitude**; the fit preferred an extra -2 to -3 deg
  (`ipm2`, `ipm3`) for walking pitch.
- **Left lean**. Robot: roll mean +2.2 to +3.0 deg at zero command today (left side down), sd 3.4-4.7; sim base 0.8;
  only roll trim -2 or COM +6 mm left reproduce it. Training: symmetric apart from the shift and the DR. **Inside the
  ranges, never the nominal; cause unknown** (`stand_posture_asbuilt`, FAULTS H7).
- **Compliance and play**. Robot: no static play; walking, the trunk pitches about 10 deg across left single stance
  beyond the encoders, 3 deg on the right and in the sim (`leg_play`, 2026-11-12, charger pack era). Training: no play
  in batshift (the `play` delta exists, `finetune_worker.py:166-170`). **Not covered.** Fit cells with 2-4 deg left-leg
  or hip-roll play did not improve the match, so it ranks last.

## 4. Ground and episode (split: friction, contact, disturbances, start)

- **Foot friction**. Robot floor mu unmeasured (no tilt test); mu 0.4 was chosen because it reproduced the falls
  (Y1). Training C1: (0.4, 1.3), foot geoms have contact priority (`microduck_constants.py:145`). **Covered by C1;
  the real value is unknown.** mu 0.4 alone gave 10/10 falls in the CPU sim, the strongest single lever in Y1.
- **Contact and sole**. Default MuJoCo contact, two-half ankle bracket screwed at the toe (`ankle_bracket`, STALE).
  Training: default. **Unknown**; sole softness changed nothing in the jitter study.
- **Pushes and terrain**. Robot: flat floor, no lead. Training: +-0.3 m/s pushes every 3-6 s, flat. **Covered.**
- **Episode start**. Robot: walk mode starts from the stand-mode pose at KP 400 and drops to KP 200. Training: default
  pose, zero velocity, z 0.12-0.13 m (:388), standing commands on 25 % of envs at the last stage. **Covered for zero
  command; the KP 400 to 200 hand-over is not modelled (minor).**

## What C2 changes in one go (from the ranking)

Gyro noise driven by leg speed (sd about 0.3 x rms leg joint speed per axis, or the closest the env can express),
BAM friction drawn over about x1.0-1.5, joint velocity noise sd about 0.5 rad/s, servo read drops at 4 % (skip the
policy step, hold the goals), gravity noise +-0.02, and a joint position age of one tick; keep the C1 shift, masses
and foot friction 0.4-1.3. Score C2 in the sim condition that matched the robot (`gndq25`/`gndq35` with `fric125`
through `jitter_sim.py`), and add those two flags to the gate's real cases so the next gap of this kind fails a gate.
