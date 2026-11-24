# Round 13: the pack walker fails the deploy gate on yaw; one last sit run or not

You are a second opinion for a robot-learning effort. Read-only. Answer in at most 50 lines, plain prose, with file
and line references for claims taken from the repository. Working directory: /Users/xiangzheng/code/robotics.
The owner is asleep, has delegated the decisions to me, and wants robot-ready models (sit and rise, bend and rise,
walking with the 905 g flight pack) when he wakes at about 15:00; it is 10:10 now. Effort directory:
microduck-sim/extensions/battery-walk-20261122 (TRAIN-CONTRACT.json, p1-launch-20261124/, k1-launch-20261124/).
Team repo: microduck-sim/microduck_rl.

## A. Pack walking (line P, run bf-b4-full-3): the candidate turns right and fails the deploy gate

Run: continuation of bf-b4-off-1 model_5250 on the pack body (about 1.82 kg), command in
p1-launch-20261124/incentive_audit4.txt line 144: scratch_worker.py --heading-hold 1.0 --heading-hold-law brain
--heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --press-speed-share 0.5
--progress-gate-terms upright,track_angular_velocity,pose,head_pose_tracking --fall-cost 10 --max-lr 0.00005.
Saves 5500, 5750, 6000, 6250, 6500, 6522 (onnx and full .pt).

Facts measured this morning:
1. Policy-only read (pack_frozen_screen.py, no heading hold; 20 fixed starts, stand 10 s, walk 5 s at vx 0.25):
   5500 16 of 20 walk at least 0.25 m, 0 falls, |heading change| median 10 deg; 6000 19 of 20, 0 falls, 12 deg;
   6250 21 deg; 6500 36 deg. 6000 on 60 held-out starts: 51 (1.47 A) and 52 (1.75 A), 2 falls in 120.
2. Training metrics (metrics.jsonl of the run): hold_abs_wz 0.41 at 5300, 0.53 at 5500, 0.68 at 6000, 0.70 at 6500;
   hold_clamp_share 0.12, 0.19, 0.40, 0.45; track_angular_velocity_per_s 0.514, 0.509, 0.46, 0.444;
   track_linear_velocity_per_s 1.30 to 1.35. So through this continuation the heading-hold command needed to walk
   straight grew and saturated more and more, while the yaw tracking reward fell.
3. Brain rehearsal of 6000 (cmu/mac/brain_sim_check.py, real brain code with its heading hold KP 3, KI 2, TURN_MAX
   1.0, pack body, --imu-pitch 4, 8 s walk at vx 0.25): vtheta 0: mean turn input +0.77 rad/s, heading change
   -23 deg; vtheta +0.5: turn input +0.98 (saturated), heading change +42 deg where 229 deg was commanded;
   vtheta -0.5: turn input -0.09, heading change -244 deg. So the policy's yaw rate is about -0.48 + 0.58 * input
   (rad/s): at zero input it turns right at about 0.5 rad/s, and it needs about +0.83 of the 1.0 available to walk
   straight.
4. Deploy gate (cmu/deploy/deploy_policy.py check with --payload-manifest, sim_suite.py): fails on
   "nominal/direct: did not walk in the direct start (2/3 did not start walking)": path 1.59 and 1.87 m but dist_x
   0.06 and -0.38 m (it circles; the IMU-pitch-0 cases turn more than the --imu-pitch 4 cases, which walk 0.9 to
   1.0 m with -15 to -46 deg). One real-class fall at 12.8 s (nominal paused seed 2). The deployed walker on the
   same pack body falls within 1.3 s in every case, so the candidate is far better on falls; the gate's verdict
   comes from the forward-distance rule alone. I will not loosen the gate.
5. The robot pass line for this stage is short: 3 unaided stands of 10 s, then 5 forward walks of 4 s at 0.25 m/s
   with visible forward travel and no fall through the release.
6. Deploy checks of the earlier saves 5500 and 5750 (less bias in the metrics) are running now.

Questions:
A1. Why would this training let a yaw bias grow? My reading: in 12 % of envs the heading-hold integral absorbs any
    bias (the policy is paid for where it goes, and the command it sees rises to compensate), and in the other
    envs the yaw tracking term (std?) prices a 0.3 to 0.5 rad/s error too little against the gated progress terms
    and the fall cost. Check src/mjlab_microduck/heading_hold.py and the reward weights and stds actually used
    (tasks/cmu_asbuilt.py, microduck_velocity_env_cfg.py, scratch_worker.py) and say whether that is right or
    whether something else (the random trim of +-0.35, the progress gate multiplying by track_angular_velocity,
    a mass asymmetry of the pack manifest cmu/model/manifests/flightpack-v1-w918-20261124.json) explains it better.
A2. If 5500 or 5750 passes the deploy gate, I take it for the robot (its read is 16 or 17 of 20 with 0 falls,
    held-out 45 and 50 of 60 for 5500). Any reason not to?
A3. If neither passes: one continuation of about 500 iterations (25 min, about 0.5 USD; 4.3 USD left) from
    model_6000 or model_5500 with exactly one change that restores the yaw response. Which change, concretely
    (flag or code location), and from which save? Candidates I see: (a) a penalty on the heading-hold command
    magnitude in hold envs (prices the bias directly); (b) a tighter yaw tracking std or a larger weight;
    (c) heading-hold share lowered and trim set to 0 so the bias is not absorbed. What does a stander or a
    creeper earn under your choice (the last attempt on this line learned to stand still)?
A4. Is there a cheaper non-training route that is honest: the brain learns a yaw trim across walks
    (walk_brain.py learn_yaw_trim, TRIM_RATE 0.5); with a trim near +0.8 the policy has 0.2 of authority left.
    I read that as too thin to rely on. Agree?

## B. Sit (line K): spend the last attempt or not

Candidate: bw-k1-sit-s2r model_2249 (Pollen's recipe from scratch on the 918 g body). Read: 69 hand-off cycles and
8 falls in 100 (bank line 60 and 10). Under the real brain code it completes 15 of 15 varied rehearsals only with two
sit-only brain options: action stop widened from 3.0 to 4.5 rad (it peaks at 3.8 to 4.0 rad) and the sit tilt stop
widened from 30 to 45 deg (it peaks at 36 to 38 deg). At the default stops it is stopped half-way through the sit
every time. Pollen's sitstand61 on its own body peaks at 10 to 11 deg.
Tried since: seat and stand targets re-measured on this body (two seeds, 2250 iterations each): not better under the
brain (0 of 3 at default stops, 1 to 2 of 3 with both options). Giving the sit policy 2 s instead of 0.8 s before
the sit flag (brain_sim_check.py --sit-prep-s 2.0): no help, still stopped on action size (3.58 rad) at default.
One attempt and about 7 USD are left on this stage; a 2250-iteration run is 1.9 h and about 2 USD per seed.

B1. Is one more run worth it before 15:00, with exactly one change: terminate (with a cost) when the brain's stops
    would fire, i.e. |action| over 3.0 rad in 3 of 10 ticks, or tilt over 30 deg in sit mode, so the policy learns
    to sit inside the deployed stops? Where would that go in the code (cmu/finetune/kaggle/skill_worker.py and the
    sitstand env cfg), and what does a policy that refuses to sit earn under it (30 of 100 episodes "never sat" in
    one of the re-target saves)? Or is the action size a symptom of something cheaper to fix (action scale, the
    seat target needing the trunk to rock back because the centre of mass sits 13 mm further back)?
B2. Or should the robot trial go ahead with the widened sit-only stops and a hand ready, and the last attempt be
    kept for after the robot result? Give the argument for the one you would pick.
