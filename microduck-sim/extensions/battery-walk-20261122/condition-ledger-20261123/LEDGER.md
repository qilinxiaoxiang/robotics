# Training-condition ledger: every condition, official recipe against robot, 2026-11-23

Read-only audit of what the policy is trained with, what the deploy gate injects and what the robot measured. Written
from files only (no sim, training or robot run). One entry per condition, under four headings. Status is one of:
COVERED, GAP-KNOWN-HARMFUL, GAP-UNTESTED, UNMEASURED, NOT-MODELLED (definitions in the task brief; two usage notes at
the end). "inference" marks a conclusion that is mine and not stated in a source.

## Source abbreviations (absolute paths)

- ENV = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/src/mjlab_microduck/tasks/microduck_velocity_env_cfg.py
- BASE = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/.venv/lib/python3.12/site-packages/mjlab/tasks/velocity/velocity_env_cfg.py
- CMDPY = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/.venv/lib/python3.12/site-packages/mjlab/tasks/velocity/mdp/velocity_command.py
- MDP = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/src/mjlab_microduck/tasks/mdp.py
- CONST = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/src/mjlab_microduck/robot/microduck_constants.py
- BAMPY = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/.venv/lib/python3.12/site-packages/bam/mjlab.py
- RC = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/src/mjlab_microduck/robot_conditions.py (ROBOT_CONDITIONS, lines 36-37)
- SW = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/finetune/kaggle/scratch_worker.py (make_env_cfg, lines 71-91)
- ASB = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/src/mjlab_microduck/tasks/cmu_asbuilt.py
- SUITE = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/simcheck/sim_suite.py (the deploy gate's case runner; cmu/deploy/deploy_policy.py calls it with --variant current, lines 165-168)
- NOISY = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/simcheck/noisy_check.py
- BSC = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/mac/brain_sim_check.py
- RCJ = /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/robot-condition.json
- WB = /Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac/walk_brain.py
- CS = /Users/xiangzheng/code/robotics/microduck-sim/CURRENT-STATE.json
- FAULTS = /Users/xiangzheng/code/robotics/microduck-sim/FAULTS.json
- BW = /Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122/ ; under it: GA = GAP-AUDIT.md, GS = gyro-signal-20261123/summary.txt, SCR = s1-sim-screen-20261123/summary.txt, FA = fall-anatomy-20261123/summary.txt, BT = BACKTEST-20261123.txt, TC = TRAIN-CONTRACT.json, GC2 = gap-c2-20261122/SUMMARY.txt
- SGF = /Users/xiangzheng/code/robotics/microduck-sim/SIM-GAP-FACTORS.md

## What the three training arms are (SW:71-91)

- official (S1): make_cmu_velocity_env_cfg("current", robot_conditions=False) = ENV with the battery-v2m5-20261121 mass parts and heel stop; nothing from RC.
- gyro (proposed S2): official plus RC gyro_noise_legspeed only (SW:87-89). The config test says only actor base_ang_vel differs (TC S2 changes_vs_previous).
- robot (dropped): make_cmu_velocity_env_cfg("current", robot_conditions=True) = all six RC keys: gyro_noise_legspeed 0.3, joint_friction (1.0, 1.5), joint_vel_noise_sd 0.5, servo_drop 0.04, gravity_noise 0.02, joint_pos_lag 1 (SW:84-85, RC:36-37, ASB:103-107). No zero shift, no masses beyond the current model (inference from ASB:99-108).

## What the deploy gate injects (SUITE)

Base flags on every case (SUITE:158-170 with RCJ facts and SUITE:129-130): --volt 7.2 (RCJ servo_rail_v), --drop 0.036 (RCJ servo_read_drop_fraction), no --imu-hz (RCJ imu_rate_hz 50 >= 49), no --sensor-delay change (RCJ imu_added_delay_ms 0), --gyro-noise-dq 0.35 --vel-noise-dq 0.26 --gyro-noise 0.02 --vel-noise 0.02 (NOISY adds them before Brain.tick, NOISY:79-82, 100-114), --bam-friction-scale 1.25. brain_sim_check defaults left in force: --sensor-delay 1 and --action-delay 1 (one 20 ms tick each, BSC:1834-1835), --floor-mu 1.0 (BSC:1885), --kp-rl default walk_brain KP_RL 200 (BSC:1849, WB:98), exact 20 ms ticks. Real cases (seeds 0-2, median verdict): nominal vx 0.3, vx0.25, vx0.2, imu_pitch4 (--imu-pitch 4), stand (vx 0, 8 s), each walk case also as /direct (6 s open-loop stand, command on the first policy tick); stress, report only: com+5, volt6.3, drop8_imu35 (two seeds), floor_mu_bare 0.3 and floor_mu_sole 0.7, imu_pitch4/direct (SUITE:93-109, 141-154). Note: the 06:36 gate run on S1 used 7.6 V (SCR:84); RCJ now reads 7.2.

---

## 1. Sensing the policy sees

### 1.1 Gyro noise (actor base_ang_vel, white part)
- Official: uniform +-0.03 rad/s per axis (sd 0.017) (ENV:587; sd from GA:42-44); plus 0-1 step delay and a random mount rotation (entries 1.3, 1.2).
- --conditions gyro: adds Gaussian per axis per tick, sd 0.3 x rms true leg joint speed (10 leg joints), on top of +-0.03 (RC:42-56, 111-116; SW:87-89).
- --conditions robot: the same 0.3 x rms leg speed (RC:36).
- Gate injects: sd = sqrt(0.02^2 + (0.35 x rms leg speed)^2) per axis (SUITE:129, NOISY:6-9, 104-108).
- Robot measured: white part K = sd / leg rms 0.21 / 0.20 / 0.16 (x/y/z, old 650 mAh pack, walk61, 105.5 s), 0.24 / 0.18 / 0.16 on the new 3000 mAh pack (17.4 s); white sd 0.35 / 0.32 / 0.26 rad/s on the old pack; "K 0.3 is about 1.4x / 1.5x / 1.9x too large; the gate's 0.35 about 1.7x/1.8x/2.2x"; white sd correlates only weakly with leg speed (0.10 / 0.62 / 0.34), a floor plus slope may fit better (GS:20-24, 38-48, 2026-11-23). Total tick-to-tick spread 0.79 / 0.75 / 0.76 rad/s walking at leg rms 2.0 rad/s (GA:39-42, app1122-184800, 2026-11-22). White part unchanged by the new backpack (GS:58).
- Single-factor ablation on S1: yes. Gate case vx0.25/direct, gyro noise only (A2gyro): 3 of 6 falls, 15-23 jumps/s; both noises (A1gate) 4 of 6; no noise (A4none) 0 of 6 (SCR:87-90, FA:120-137). 5.1 cell: without gyro noise 1 of 10 against 10 of 10; nominal + gyro noise 5 of 10, late (median 17.8 s) (SCR:43-49). Note: these ablations used K 0.35, about 1.75x the robot's white part.
- Status: GAP-KNOWN-HARMFUL (robot about 0.2 x leg rms, training about 0.017 rad/s constant; S2's 0.3 and the gate's 0.35 both exceed the robot's white part per GS).

### 1.2 IMU mount orientation and pitch trim
- Official: per-env constant random-axis rotation up to 6 deg on actor gyro and gravity, zero-centred (ENV:84, 595-602).
- --conditions gyro: unchanged. --conditions robot: unchanged.
- Gate injects: brain pitch trim as in WB (IMU_PITCH_TRIM_DEG 4.0, WB:350) runs inside the sim brain; real case imu_pitch4 adds --imu-pitch 4 (SUITE:100); imu_pitch4/direct is stress (SUITE:154).
- Robot measured: never measured independently; brain pitch trim 4 deg is "grandfathered: sim match only" (CS sensor_and_zero_offsets_in_code, verified 2026-11-12); charger-pack raw IMU pitch 7.2-8.3 deg at quiet stand (GA:104-107); robot IMU offset "about -2 deg pitch" by fit (SUITE:152-153). Trim file state after 2026-11-22 19:14 not verified (CS imu_mount_trim).
- Single-factor ablation on S1: 5.1-cell leave-one-out D (IMU offsets 0): still 10 of 10, 1.28 s (SCR:45). No single-factor addition.
- Status: UNMEASURED.

### 1.3 IMU sample age (gyro and gravity)
- Official: observation delay 0-1 policy step (0-20 ms), lag redrawn every 64 steps (ENV:564-570).
- --conditions gyro: unchanged. --conditions robot: unchanged.
- Gate injects: --sensor-delay 1 = 20 ms + 4 ms age on every sensor (BSC:1834, 1383); --sensor-delay raised only if RCJ imu_added_delay_ms > 0 (SUITE:164-166), now 0.
- Robot measured: imu_age median 21 ms, p95 29-30 ms (GA:67-68, 2026-11-22); new pack median 21.2 ms, p99 32.6, max 47 (GS:60). CS imu_added_delay_ms 0 (verified 2026-10-17).
- Single-factor ablation on S1: none. Jitter study: one extra tick of IMU delay topples stand61 in the CPU sim (GA:71-72).
- Status: GAP-UNTESTED (median 21 ms at the 20 ms edge, p95 29-30 ms outside training; inference that this counts as outside).
- Flag: BSC --sensor-delay 2 (BSC:1834; it delays joint readings too, so not IMU-only).

### 1.4 IMU sample rate
- Official: fresh every step (GA:65-66). Gyro / robot arms: unchanged.
- Gate injects: none (50 Hz >= 49, SUITE:161-163); stress drop8_imu35 uses --imu-hz 35 (SUITE:102-103).
- Robot measured: imu_seq changed on 100 % of walk ticks in all six 2026-11-22 logs (GA:65); 4 IMU frames per tick, repeated imu_seq 0-0.02 % (GS:60-61); CS imu_rate_hz 50 (verified 2026-11-06).
- Ablation: not needed. Status: COVERED.

### 1.5 IMU stalls (reports stop for up to 1.9 s)
- Official / gyro / robot arms: nothing; observations are always fresh.
- Gate injects: none (--imu-hz holds a sample only between regular refreshes, BSC:1254-1259).
- Robot measured: imu_age climbs to about 1.9 s (92 ticks), some stretches 9-11 s; 8 stalls in 66 min on 2026-11-22, 0 in 126 min of older logs; the brain skips the policy and holds goals once age > 40 ms (FAULTS imu-bno085-stall-1p9s; WB:99 MAX_AGE 0.040). IMU stall in the 2 s before 4 robot falls (C1 1, C2 s1 1, C2 s2 2) (FA:216).
- Ablation: none. Status: NOT-MODELLED.

### 1.6 Gravity vector noise (actor projected_gravity)
- Official: uniform +-0.01 (sd 0.006) (ENV:588; GA:58).
- --conditions gyro: unchanged. --conditions robot: uniform +-0.02 (RC:120-123).
- Gate injects: nothing extra (NOISY has gyro and joint-velocity noise only, NOISY:79-82; the sim gravity is noise-free, GS:12-13).
- Robot measured: tick-to-tick diff sd 0.016 / 0.018 / 0.002 walking, 0.016 / 0.014 / 0.004 at zero command (GA:56-57, app1122-184800, 2026-11-22); CPU sim 0.005 / 0.012; training diff sd 0.008 ("x 2x short").
- Ablation: none. Status: GAP-UNTESTED.
- Flag: none exists in BSC or NOISY.

### 1.7 Joint position noise and quantisation
- Official: uniform +-0.001 rad (ENV:589). Gyro / robot arms: noise unchanged.
- Gate injects: none beyond the sim encoder.
- Robot measured: 4096-tick encoder, step 0.0015 rad (uniform +-0.0008) (GA:60-61).
- Status: COVERED.

### 1.8 Per-joint encoder calibration bias
- Official: per-env constant bias +-0.015 rad (+-0.86 deg) on actor joint_pos (ENV:85, 626-633; BASE:248-254). Gyro / robot arms: unchanged.
- Gate injects: none.
- Robot measured: GA rates it covered (GA:60-61, 101-103); no per-joint calibration error number beyond the structural zero offsets in CS sensor_and_zero_offsets_in_code (right knee 45, left knee -45, left ankle -90, right hip pitch -91.41 deg, which are the model's zeros).
- Status: COVERED.

### 1.9 Zero shift hidden from the policy
- Official: none; S1 "models the robot as the shift is meant to leave it" (TC S1 known_differences_not_changed_by_s1). C1 and C2 trained with it (TC C1/C2 changes_vs_previous).
- --conditions gyro: none. --conditions robot: none (RC has no shift key, RC:36-37).
- Gate injects: not set by SUITE (no --zero or --goal-offset in CASES or base_flags, SUITE:93-104, 158-170). Whether the sim brain reads a shift file is not stated in BSC (inference: no).
- Robot measured: left hip roll +5.5, right hip roll -3.5, head roll -3.5, head yaw -5 deg, ON since 2026-11-22 ~19:12 (CS imu_mount_trim.left_hip_roll_zero_shift_hidden_from_policy_deg). The left hip roll shift is 0.096 rad against the +-0.015 rad encoder-bias range (inference from the numbers).
- Single-factor ablation on S1: 5.1 cell nominal + zero offsets: 0 of 10 falls (SCR:48, I); leave-one-out C (no zero offsets): still 10 of 10 but median fall 5.31 s against about 1.1 s with them (SCR:44, 32).
- Status: GAP-KNOWN-HARMFUL (harm shown only in combination, through earlier falls; alone 0 of 10).

### 1.10 Joint position age
- Official: joint_pos 0 ms old (GA:69; no delay set on joint_pos in ENV).
- --conditions gyro: unchanged. --conditions robot: one policy tick old (RC:124-127).
- Gate injects: --sensor-delay 1 (20 ms) on every reading including joint position (BSC:1834, 1145, 1383).
- Robot measured: joint reading 17 ms old at a 21 ms median tick (GA:67-69, RC:26-27, 2026-11-22).
- Ablation: none. Status: GAP-UNTESTED.
- Flag: BSC --sensor-delay (already 1 tick in the gate; the 0-tick case is --sensor-delay 0, which also removes IMU delay).

### 1.11 Joint velocity noise (actor joint_vel)
- Official: uniform +-0.25 rad/s (sd 0.14) (ENV:590; GA:53-54).
- --conditions gyro: unchanged. --conditions robot: Gaussian sd 0.5 rad/s (RC:117-119).
- Gate injects: sd = sqrt(0.02^2 + (0.26 x rms leg speed)^2) on the leg joints (SUITE:124-129, NOISY:105-112).
- Robot measured: reported dq minus encoder difference sd 0.65 walking, 0.48-0.54 at zero command; 0.32 per unit leg speed against the sim's 0.18; about 0.5 rad/s extra sd (GA:50-53, 2026-11-22).
- Single-factor ablation on S1: gate case, joint-velocity noise only (A3vel): 0 of 6 falls, 0.2-0.6 jumps/s, like no noise (SCR:89, 94).
- Status: GAP-UNTESTED (robot value outside training; the single ablation shows no harm, so it is not GAP-KNOWN-HARMFUL; see usage note).
- Flag: NOISY --vel-noise-dq / --vel-noise.

### 1.12 Joint velocity age
- Official: fixed 1-tick lag (20 ms) on joint_vel (ENV:604-613). Gyro / robot arms: unchanged.
- Gate injects: --sensor-delay 1 (20 ms).
- Robot measured: dq is current relative to the encoder position ("with dq one tick older the residual grows to 1.2-1.5, so the reading is current") and the whole joint read is 17 ms old (GA:50-52, 67-69).
- Status: COVERED (17 ms against 20 ms; inference).

### 1.13 Trunk pitch and yaw motion larger on the robot than in the sim (real motion, not noise)
- Official: no randomisation is aimed at it. Candidates that move the trunk, with their trained ranges: velocity pushes x and y +-0.3 m/s every 3-6 s, linear only (the microduck term replaces the base term's roll/pitch/yaw pushes; ENV:79-80, 391-406; base values BASE:223-236; replacement is inference from ENV:395-406); BAM friction x0.9-1.1 (ENV:76, 471-483); armature x0.9-1.1 (ENV:78, 500-512); actuator command delay 15-30 ms (CONST:173-174); supply 6.5-8.2 V with sag 0-0.2 (CONST:169-171); trunk mass/inertia x0.95-1.05 (ENV:73, 452-469); trunk COM +-15 mm and head COM +-10 mm (ENV:850-885). Off: Kp and Kd randomisation (ENV:33-34), joint damping (ENV:37), initial base tilt (ENV:42). Joint compliance or backlash: none; backlash hinges exist only in the -Backlash- task variants (CONST:30-36, 245-260), and S1 uses the walk model without them (CONST:202-210, SW:83-86).
- --conditions gyro: nothing for it. --conditions robot: friction (1.0, 1.5) only (RC:107-110).
- Gate injects: friction x1.25 only; BSC has --joint-play, --foot-play and --yaw-torque (BSC:1827, 1887-1895), none set by SUITE.
- Robot measured: motion sd robot 0.63 / 0.44 / 0.84 rad/s against noise-free sim walk61 0.73 / 0.25 / 0.42 (x/y/z): pitch about 1.8x, yaw about 2x; less step-locked (robot 0.60 / 0.25 / 0.24 against sim 0.92 / 0.65 / 0.71) and more 5-12 Hz content; partly leg-driven (encoder regression R2 robot 0.63 / 0.35 / 0.35). New pack: roll rms 0.95, 0.94 against old 0.66-0.86, roll motion sd 0.84 against 0.63, roll step-locked share 0.44, 0.37 against 0.47-0.69 (GS:21-33, 42-45, 53-56, 2026-11-23).
- Ablation: none. No training randomisation listed above is known to produce non-step-locked pitch and yaw motion of this size (inference; none has been tested for it).
- Status: NOT-MODELLED.

## 2. Actuation and timing

### 2.1 Servo read drops (policy step skipped, goals held)
- Official: none. --conditions gyro: none. --conditions robot: 4 % of policy ticks hold the previous action (RC:59-95, 128-129).
- Gate injects: --drop 0.036 (RCJ; SUITE:160); stress 0.08 (SUITE:102-103).
- Robot measured: 2.2-4.4 % of walk ticks on 2026-11-22 (GA:75-76); CS servo_read_drop_fraction 0.036 (verified 2026-11-06, five logs 0.0328-0.0425).
- Ablation: no single-factor on S1. 5.1-cell leave-one-out B (no drops): still 10 of 10, median fall 2.31 s against about 1.1 s (SCR:44). Gate A4none (drops, friction 1.25, delays, no noise): 0 of 6 (SCR:90). On walk61: drop 0.036 alone gave 1 of 10 balance-stand falls (GA:77).
- Status: GAP-KNOWN-HARMFUL (weak: earlier falls in combination; 1 of 10 on walk61 alone).

### 2.2 Policy loop tick length and stalls (46-49 Hz)
- Official / gyro / robot arms: exactly 20 ms per step (BASE:446, 451: timestep 0.005 x decimation 4).
- Gate injects: exactly 20 ms ticks (BSC steps 0.02 s; BSC:1383).
- Robot measured: tick 21.1 ms median, mean 21.5-21.6 (46-48 Hz), loop p95 26 ms, max 40-46 ms (GA:73-74, 2026-11-22); 46.4-48.8 ticks/s on 2026-11-02..06 (CS imu_rate_hz.loop_tick_hz); loop dt p99 30.6-30.8 ms (GS:61). Ticks with joint or IMU age over 40 ms skip the policy (WB:99, 1042).
- Ablation: none. Status: NOT-MODELLED (no flag in BSC changes the tick length).

### 2.3 Action latency (policy output to servo)
- Official: BAM actuator command delay 3-6 physics steps = 15-30 ms (CONST:173-174, BAMPY:92-99; ms from GA:69-70). Gyro / robot arms: unchanged.
- Gate injects: --action-delay 1 = one 20 ms tick (BSC:1835).
- Robot measured: "servo-side action latency on the robot is unmeasured" (GA:70-71). After the fact: one extra 20 ms action delay in the C2 command replay raised sim falls from 11 to 105 of 120 (BT:155-156, GC2 test 1).
- Ablation on S1: none. Status: UNMEASURED.

### 2.4 Servo friction (BAM friction budget)
- Official: scale x0.9-1.1 per episode (ENV:76, 471-483). --conditions gyro: unchanged. --conditions robot: x1.0-1.5 (RC:107-110).
- Gate injects: x1.25 (SUITE:130, 169).
- Robot measured: never measured on a bench; fitted, not measured: x1.25 (2026-11-22 traj_fit) and x1.25-1.4 (2026-10-30 jitter study) (RC:15-17, GA:81-85). Unloaded breakaway at most 16 ticks, feet off (CS leg_joint_friction_unloaded, verified 2026-10-19, right ankle foot-on not re-measured).
- Ablation: no single-factor on S1. 5.1-cell leave-one-out E (friction 1.0): still 10 of 10, 1.27 s (SCR:46): no visible effect.
- Status: GAP-UNTESTED (fitted value outside training, never measured; see usage note).
- Flag: BSC --bam-friction-scale (BSC:1884).

### 2.5 Firmware position gain (Kp, Kd)
- Official: kp_fw 200 fixed (CONST:167); Kp and Kd randomisation off (ENV:33-34). Gyro / robot arms: unchanged.
- Gate injects: KP_RL 200 (BSC:1849 default, WB:98).
- Robot measured: walk mode KP 200 in every 2026-11-22 log (GA:86-88); unit-to-unit gain unmeasured; KP 160 in the CPU sim raised jumps 2-4x (GA:87-88).
- Status: COVERED (nominal; no spread trained).

### 2.6 Supply voltage
- Official: per-env vin 6.5-8.2 V at startup, sag gain 0-0.2 V/Nm, floor 6.0 V (CONST:169-171, BAMPY:83-91). Gyro / robot arms: unchanged.
- Gate injects: --volt 7.2 (RCJ); stress 6.3 (SUITE:101).
- Robot measured: walking battery_dv pooled median 7.20 V, p5 6.80, p95 7.80 (CS servo_rail_v, verified 2026-11-23); lowest 6.4 V at 21:51:10 (CS power, 2026-11-22).
- Ablation on S1: 6.8, 7.2 and 7.8 V nominal: no fall (SCR:55-69); gate 7.2 V: 0 of 3 (SCR:91).
- Status: COVERED.

### 2.7 Current and torque limit
- Official: BAM current limit 1.47 A, leg limit 0.538 N m (CS leg_torque_limit; GA:91). Gyro / robot arms: unchanged.
- Gate injects: the same BAM model (inference: BSC uses the BAM actuator).
- Robot measured: leg current p99 under 1.25 A, max 1.64-1.78 A, above 1.47 A on 0.02-0.12 % of ticks (GA:89-91); real EEPROM current limit "not read on the robot" (CS leg_torque_limit, verified 2026-11-21).
- Status: UNMEASURED.

### 2.8 Reflected rotor inertia (armature)
- Official: x0.9-1.1 per reset (ENV:78, 500-512). Gyro / robot arms: unchanged. Gate: model default.
- Robot measured: never measured.
- Status: UNMEASURED.

### 2.9 Servo stiction deadband and internal backlash
- Official: BAM friction model only; no backlash in the walk model (CONST:202-210). Gyro / robot arms: unchanged.
- Gate injects: none (BSC --stiction-hard exists, BSC:1927, not set).
- Robot measured: feet off only, 2026-10-19 (CS leg_joint_friction_unloaded); foot-on not measured; internal backlash never measured (SGF list 2 names it).
- Status: UNMEASURED.

### 2.10 Servo temperature
- Official / gyro / robot arms / gate: not modelled.
- Robot measured: never measured during walking (no source gives a number; SGF:27 lists it).
- Status: UNMEASURED.

### 2.11 Processing between policy and servo (goal clamp, action scale)
- Official: action scale 1.0 (ENV:273), soft joint limit factor 0.9 (CONST:208). Gyro / robot arms: unchanged.
- Gate injects: the same walk_brain code runs in the sim (BSC imports walk_brain; NOISY:89-90).
- Robot measured: walk_brain clamps goals to the trained MJCF ranges (CS policy_goal_guards); the replay method that would measure a mismatch (SGF method 1.4) has no result in the sources read.
- Status: UNMEASURED.

## 3. Body and contact

### 3.1 Total mass and inertia
- Official: battery-v2m5-20261121 manifest, 1034.76 g estimate, as nominal (CS battery_sim_model_20261104); trunk mass and inertia x0.95-1.05 fixed per env at startup (ENV:73, 452-469). Gyro / robot arms: unchanged.
- Gate injects: the same manifest (--manifest current, SUITE:188-189).
- Robot measured: not weighed ("masses_weighed": false, CS battery_sim_model_20261104, 2026-11-22).
- Status: UNMEASURED.

### 3.2 Trunk centre of mass
- Official: trunk COM +-3 mm rising to +-15 mm by iteration 1500 (ENV:57, 413-422, 850-869). The base template's base_com event has body_names=() and is not set in ENV (BASE:256-268; inference: selects no body). Gyro / robot arms: unchanged.
- Gate injects: nominal; stress com+5 (SUITE:99).
- Robot measured: not measured (estimate; GA:96-100: "COM -4 mm in the CPU sim fells every walk, so a weighing error of that size matters").
- Status: UNMEASURED.

### 3.3 Head centre of mass
- Official: +-3 mm rising to +-10 mm by iteration 1000 on the head bodies (ENV:65-72, 424-434, 871-885). Gyro / robot arms: unchanged. Gate: nominal.
- Robot measured: not measured (part of the unweighed manifest).
- Status: UNMEASURED.

### 3.4 Left lean (roll) at zero command
- Official: symmetric model; only the DR ranges (trunk COM +-15 mm) can produce it (GA:108-110). Gyro / robot arms: unchanged. Gate: none.
- Robot measured: roll mean +2.2 to +3.0 deg (left side down) at zero command, sim 0.8 (GA:23-24, 108-110, 2026-11-22); walk61 new pack first 3 s roll mean 2.35 deg (FA:96); CS stand_posture_asbuilt pelvis roll "about 0 since 2026-11-13" on 2026-11-17 (the two sources disagree; GA is the later measurement).
- Ablation: none. Status: COVERED (inside DR ranges, never the nominal, per GA:110).

### 3.5 Backward lean about 2 deg on the new backpack
- Official / gyro / robot arms / gate: not modelled.
- Robot measured: walk61 first 3 s pitch mean -3.11 deg on the 3000 mAh pack against -1.19 on the 650 mAh pack (FA:86, 96, 207-209, 2026-11-23).
- Status: NOT-MODELLED.

### 3.6 Static stance in open-loop stand mode
- Official: episodes start at the default pose, z 0.12-0.13 m, zero joint offsets (ENV:388; BASE:202-220). Gyro / robot arms: unchanged.
- Gate injects: direct cases run 6 s of open-loop stand first (SUITE:148).
- Robot measured: holds open-loop stand 5-15 s; the sim falls backward at 0.94-0.96 s and every sim tool needs COM +3 mm or skips stand mode (BT:263-264; SCR:28-30; CS open_loop_stand_pose).
- Status: NOT-MODELLED.

### 3.7 Left-leg pitch compliance in single stance
- Official: rigid joints, no play (walk model, CONST:202-210). Gyro / robot arms: unchanged.
- Gate injects: none (BSC --joint-play and --foot-play exist, BSC:1887-1895, not set).
- Robot measured: no static play (trunk at most 0.06 deg with encoders still); walking, trunk pitches about 10 deg across left single stance beyond the left leg's encoders, 3 deg on the right and in the sim (CS leg_play, verified 2026-11-12, charger-pack era). 2-4 deg of play in the sim moved the pitch gap only from about 3 to 4 deg (CS leg_play; GA:111-114).
- Ablation on S1: none. Status: GAP-UNTESTED.
- Flag: BSC --joint-play DEG (with --joint-play-only), --foot-play DEG (--foot-play-axis).

### 3.8 Foot-floor friction
- Official: 0.7-1.3 at startup, both feet shared (ENV:377; BASE:238-246). Gyro / robot arms: unchanged (C1 and C2 used 0.4-1.3, TC C1 attempt command).
- Gate injects: 1.0 on real cases (BSC:1885); stress 0.3 and 0.7 (SUITE:105-109).
- Robot measured: unmeasured, no tilt test (GA:118-120; SUITE:106-108).
- Status: UNMEASURED.

### 3.9 Foot contact softness, torsion and sole
- Official: MuJoCo default contact on a plane (ENV:748-750), condim 3 on the feet (CONST:142-147). Gyro / robot arms: unchanged.
- Gate injects: default (BSC --sole-solref and --sole-torsion exist, BSC:1896-1899, not set).
- Robot measured: about 1 mm of bicycle inner-tube rubber (CURRENT-STATE.json sole_surface, Shawn 2026-11-23) over the printed foot (RCJ sole fact); stiffness and torsion never measured (GA:121-122). Related: in turns the robot moves hip yaw about 2.5x more per degree gained than the sim (GC2 item 4).
- Status: UNMEASURED.

### 3.10 External pushes
- Official: velocity pushes x, y +-0.3 m/s every 3-6 s (ENV:79-80, 391-406). Gyro / robot arms: unchanged. Gate: none.
- Robot measured: flat floor, no lead (GA:123).
- Status: COVERED.

### 3.11 Terrain
- Official: flat plane (ENV:748-750, rough False). Robot: flat floor (GA:123). Status: COVERED.

### 3.12 Cables and tether
- Official / arms / gate: none (BSC --tether, --lead exist, BSC:1828-1832, not set).
- Robot measured: battery backpack, no lead on 2026-11-22 (GA:123; CS power).
- Status: COVERED.

### 3.13 Yaw drift while walking straight
- Official: no yaw disturbance (pushes are linear, ENV:395-406). Gyro / robot arms: unchanged.
- Gate injects: the brain's heading hold runs in the sim; no yaw torque (BSC --yaw-torque and --yaw-spring exist, BSC:1827-1829, not set).
- Robot measured: yaw at walk start +16 to +18 deg in 2 s (C1), sim -13 to -2; straight drift with the robot's trim -5.0 deg/s median, sim -0.2 (BT:261-262; GC2 item 6, 2026-11-22). Earlier +22 to +42 deg/s left at vx 0.25 (WB:205-206, 2026-10-21/22).
- Ablation: none. Status: GAP-UNTESTED.
- Flag: BSC --yaw-torque N m (0.020 N m reproduced the 2026-10-23 pinned drift, WB:208-210).

## 4. Commands and transitions the robot is driven with

### 4.1 Straight and lateral velocity commands
- Official: vx uniform -0.4..0.4, vy -0.3..0.3, fixed ranges (ENV:648-649); 20 % of resamples forward-only with vx clamped to at least 0.3 and vy = wz = 0 (BASE:183; CMDPY:92-99); resampled every 3-8 s (BASE:180). Gyro / robot arms: unchanged.
- Gate injects: vx 0.3, 0.25, 0.2 (SUITE:94-96).
- Robot measured: straight walks at vx 0.25 (BT blocks 2-7; FA); commands clipped to vx +-0.4, vy +-0.3 before the observation (WB:229, 265-267).
- Status: COVERED.

### 4.2 Turn-in-place command
- Official: 15 % of resamples lin = 0 with |wz| in [0.4, 1.0] (ENV:24-25, 654; MDP:4743-4812); wz range +-1.0 (ENV:650).
- Gyro / robot arms: unchanged.
- Gate injects: no turn-in-place case in CASES (SUITE:93-104).
- Robot measured: turn in place passes wz up to SPIN_CMD_MAX 1.25 rad/s into the observation (WB:239-240, 265-267, 1155); "on the robot C2 sat at -1.25 on 3 of 5 right turns in place and froze" (WB:225-226). Turn gait: robot steps 2.7 / 3.0 Hz, sim 0.56 / 2.3 (GC2 item 4).
- Ablation: none. Status: GAP-UNTESTED (1.25 outside the trained 1.0).
- Flag: BSC --vx 0 --vtheta, --vtheta-seq, --turn-replay (BSC:1823-1826, 1858).

### 4.3 Heading-hold yaw command (changes every tick)
- Official: piecewise-constant commands, resampled every 3-8 s; heading envs 0 (ENV:643; BASE:180-185), so no command feedback inside a segment. Gyro / robot arms: unchanged.
- Gate injects: walk_brain's heading hold runs inside the sim brain (inference from BSC running walk_brain); no case targets it.
- Robot measured: turn = trim + 3.0 x heading error + 2.0 x integral (cap 1.5 rad s), clipped to +-1.0 while walking (WB:207-219, 288-290, 229-230, 1128-1131); before the 2026-11-22 clip both C2 walk falls followed |turn| 1.4-1.9 (WB:225-226).
- Ablation: none. Status: GAP-UNTESTED.
- Flag: BSC --yaw-torque (drives the heading loop), --cmd-replay (BSC:1854).

### 4.4 Zero command (stand in walk mode)
- Official: standing envs 2 % rising to 25 % by iteration 2000 (ENV:642, 793-807). Gyro / robot arms: unchanged.
- Gate injects: stand case, vx 0 for 8 s (SUITE:141).
- Robot measured: balance stands in walk mode; walk61 on the new pack fell in 6 of 7 stands (FA:26, 207-210); C2 stands held 6 of 6 and 2 of 2 (BT:135, 166).
- Status: COVERED (share trained; outcome is a policy property).

### 4.5 Release of the walk key (command to zero after walking)
- Official: resamples can go from a moving to a zero command (ENV:793-807; CMDPY:84) (inference: such transitions occur in training). Gyro / robot arms: unchanged.
- Gate injects: --after-walk 3.0 s at zero command after each walk (BSC:1822).
- Robot measured: 8 of 11 C2 straight falls came 0.1-5.9 s after the press ended; sim 1 of 72 straight runs (GC2 item 5; BT:259). walk61 650 mAh: 6 of 8 walk falls after release, release to fall 0.91 s median (FA:14).
- Status: NOT-MODELLED.

### 4.6 Direct start from open-loop stand (KP 400 to KP 200 on the first policy tick)
- Official: episodes start at the default pose with zero velocity, at the policy's own gain (ENV:388; BASE:202-220); random episode-length start (SW:355). Gyro / robot arms: unchanged.
- Gate injects: every real walk case also as /direct after 6 s of open-loop stand (SUITE:142-148, 250-266).
- Robot measured: 3 of 4 standstill starts on 2026-11-22 were direct; stand mode lasted 7.9 and 12.1 s (SUITE:143-148); KP 400 stand, KP 200 walk (CS walking_policy; GA:124-126, "not modelled (minor)").
- Ablation on S1: nominal direct start, 0 falls (SCR:9-15); no ablation of the gain hand-over.
- Status: GAP-UNTESTED.
- Flag: BSC --stand-s / --walk-at (BSC:1819-1820).

### 4.7 Start after a zero-command pause
- Official: as 4.5. Gyro / robot arms: unchanged.
- Gate injects: the plain case name is the paused start (1 s stand mode, stand61 to 4 s, then the command) (SUITE:35-40).
- Robot measured: after a 2.8-7.1 s pause the robot steps at 1.80 rad/s, 3.1 Hz and fell 4 of 4; the sim does not step (leg rms 0.04) (GC2 item 3; BT:260).
- Status: NOT-MODELLED.

### 4.8 Switch from walk mode to open-loop stand mode
- Official: never happens in training (one policy per episode; inference). Gyro / robot arms: unchanged. Gate: no case.
- Robot measured: a {"mode": "stand"} command from a walk-mode zero-command stand tips the robot over within 0.6 s, 2 occurrences (FAULTS fall-on-switch-policy-stand-to-open-loop-stand); one IMU-stall fall went through this switch (FAULTS imu-bno085-stall-1p9s, 2026-11-22 21:08).
- Status: NOT-MODELLED.

### 4.9 Head and body pose commands
- Official: head pose deltas resampled every 2-5 s, ranges widening to +-1.10 / +-1.10 / +-1.40 / +-0.31 rad by iteration 2000; body pose +-5 mm and +-0.05 rad (ENV:49-50, 666-689, 816-848). Gyro / robot arms: unchanged.
- Gate injects: none (BSC --head-yaw, --neck-pitch exist, BSC:1863-1865, not set).
- Robot measured: the brain eases head_cmd toward its target with an EMA of 0.2 per tick (WB:155, 1156); the head command values used in the robot's walks are not stated in the sources read.
- Status: UNMEASURED.

### 4.10 Episode length, resampling and terminations
- Official: 20 s episodes (BASE:452), commands resampled every 3-8 s (BASE:180), terminations time-out, tilt over 70 deg (BASE:378-382), NaN state (ENV:382-386). Gyro / robot arms: unchanged.
- Gate injects: 10 s walks (SUITE:430).
- Robot measured: no robot walk on the new pack reached 20 s (BT:275); robot falls counted at 30 deg tilt (FA:2).
- Status: COVERED (inference: robot attempts fit inside the trained episode).

---

## Status counts

47 entries (13 sensing, 11 actuation and timing, 13 body and contact, 10 commands and transitions).

- COVERED 13: 1.4, 1.7, 1.8, 1.12, 2.5, 2.6, 3.4, 3.10, 3.11, 3.12, 4.1, 4.4, 4.10
- GAP-KNOWN-HARMFUL 3: 1.1, 1.9, 2.1
- GAP-UNTESTED 10: 1.3, 1.6, 1.10, 1.11, 2.4, 3.7, 3.13, 4.2, 4.3, 4.6
- UNMEASURED 13: 1.2, 2.3, 2.7, 2.8, 2.9, 2.10, 2.11, 3.1, 3.2, 3.3, 3.8, 3.9, 4.9
- NOT-MODELLED 8: 1.5, 1.13, 2.2, 3.5, 3.6, 4.5, 4.7, 4.8

## Usage notes on the statuses

- GAP-UNTESTED is also used for 1.11 (joint-velocity noise) and 2.4 (friction), where a robot value lies outside training but the only ablation shows no harm (1.11 single-factor 0 of 6; 2.4 leave-one-out in the 5.1 cell). They are not GAP-KNOWN-HARMFUL and not COVERED.
- GAP-KNOWN-HARMFUL for 1.9 (zero shift) and 2.1 (drops) rests on leave-one-out ablations in the 5.1 cell (earlier falls with the condition present) and, for drops, on walk61 (1 of 10); neither falls alone on S1. Only 1.1 (gyro) falls alone on S1.
- The 5.1 cell is not a validated yardstick (C2: 11 of 120 sim falls against 19 of 20 robot attempts, TC S2 known_unknowns); its ablations are record only.

## C1 and C2: what they were trained with, and what the robot did

- C1 (TC stage C1, attempt 1): warm start from walk61, 300 iterations, "--delta batshift --cmu-config current": "battery-v2m5-20261121 masses + brain zero shift as the shifted default ... + foot friction DR widened to (0.4, 1.3); rewards unchanged". No gyro noise. Robot: "bw-c1-s1 (walk slot) fell in 3 of 3 balance stands (0.96, 1.86, 6.65 s) and 2 of 4 straight walks"; by attempts 6 of 6 fell (BT:95-97).
- C2 (TC stage C2, attempt 1): warm start from walk61, 300 iterations, "--delta batreal --cmu-config current" = batshift plus all six RC conditions: "gyro noise Gaussian per axis per tick with sd 0.3 x rms true leg joint speed (robot 0.25-0.33, on top of +-0.03); BAM friction scale drawn over (1.0, 1.5) per episode; joint velocity noise Gaussian sd 0.5 rad/s; servo read drops on 4 % of policy ticks ...; gravity noise uniform +-0.02; joint position observation one tick old". So C2 was trained with the leg-speed gyro noise (and at 0.3, 1.5x the robot's white part per GS).
- C2 robot result: "bw-c2-s1b ...: balance stands 4, none fell; straight vx 0.25 4 of 4 fell (plus 2 of 2 at 21:37); left turn in place 1 of 2 fell; right turn 0 of 3 fell, 1 froze ... bw-c2-s2b: balance stands 2, none fell; straight 3 of 3 fell; left 2 of 2 fell; right 2 of 2 fell". By attempts 19 of 20 walk attempts fell over both seeds (BT:151).
- Route review (TC C2 route_reviews, 2026-11-22 22:40) put the failure on the warm-start route (new critic, action std 0.25, collapsed curricula, about 200 actor updates) and on a judge fitted to a fall count, not on a missing condition. So C2 shows that gyro noise in a 300-iteration warm start did not give a robot walker; it does not show what gyro noise does in a 4000-iteration from-scratch run (inference).
