You are consulted as an independent second opinion on a legged-robot RL training decision. Read-only: do not edit files, do not launch training, sims or cloud jobs, do not touch the robot or any remote host. Answer in English, at most 60 lines, concrete and ranked. Say plainly where you disagree with the plan; agreement is not useful by itself.

Robot: MicroDuck, a 918 g biped (10 leg/neck/head hobby servos, position control, 50 Hz policy, IMU). Simulator: MuJoCo through mjlab, PPO (rsl_rl). The working reference policy "walk61" was trained by the upstream authors on a 737 g model; after a heavier battery backpack the robot walks badly with it. We trained the upstream recipe from scratch on our 918 g model ("bw-s1-cur-s2"). On the robot it stands and walks, but on straight walks it swings left and right.

Everything is under /Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122/ (call it E):
- E/straight-stability-20261123/summary.txt : robot-log numbers (23 long lines).
- E/y2-yardstick-20261123/summary.txt : the sim-vs-robot yardstick that FAILED today.
- E/SIM-AUDIT-20261123.md : 30-factor audit of sim against robot measurements.
- E/com-tip-test-20261123/com_solution_play.txt and knee_stuck.txt : static tip test (support range, joint play, joints held by friction under load).
- E/TRAIN-CONTRACT.json : stage S2 (the plan), stages Y2 and Y3. Large file; print only those stages.
- Training code: /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/src/mjlab_microduck/heading_hold.py (new, uncommitted) and cmu/finetune/kaggle/scratch_worker.py (flags --heading-hold, --heading-hold-gain, --conditions robot).
- The robot's brain: /Users/xiangzheng/code/robotics/microduck-sim/guide/firmware/mac/walk_brain.py (heading hold: turn = trim + vtheta + 3.0 * heading error + 2.0 * integral, clamp 1.0 rad/s).

Key facts already established (verify any you rely on):
1. On straight walks the brain's heading hold feeds the policy a yaw-rate command from IMU heading error. Robot, bw-s1-cur-s2: yaw rate follows that turn input at 72 to 74 deg/s per rad/s with about 0.4 s lag (exact tracking would be 57.3); walk61 on its good days: 35. Slow yaw-rate sd (0.6 s windows) 30.6 to 36.4 deg/s against walk61's 13.0; turn-input sd 0.47 to 0.56 against 0.24; the input sits at the 1.0 clamp on 18 to 22 % of ticks (walk61: 0 %). Action jumps per s over the first 3 s: 12.3 to 13.3 against 2.84.
2. In the sim, with the same brain code in the loop, bw-s1-cur-s2 answers at 40.6 deg/s per rad/s (6 seeds, sd 5.4) and does not swing (slow yaw sd 11.7); walk61 answers at 31.3, inside its robot band. Sole torsional friction, sole softness, floor friction 0.7 to 1.4, hip-yaw zero offsets and hip-yaw backlash of 2 to 4 deg did not raise the sim slope. Replaying the robot's logged turn input open-loop into the sim policy gives a slow yaw sd of 24.8 against the robot's 30.6.
3. Training never contained this loop (piecewise-constant velocity commands, yaw-rate range +-1.0).
4. Static tip test: the real foot is soft and rocks (support range about 22 mm against 27 mm in the model; about 5 deg of trunk rotation the encoders do not see between the rear and front tip limits). A sole fitted to those measurements makes the sim robot fall from the stand within 1 s, because the sim servos (position actuators with a BAM friction model) give way under static load where the real joints are friction-held (knees sat 10 to 11 deg off goal under body weight at KP 400).
5. Sim mass (918 g, weighed) and fore-aft centre of mass (0 to 6 mm) are not the problem.

The plan approved for tonight (stage S2), about 3 GPU hours on two T4s per pair:
- Continue bw-s1-cur-s2 (full rsl_rl checkpoint) for 1000 iterations on the unchanged 918 g model, 2 arms x 2 training seeds.
- Arm A (control): add the robot's measured sensing/actuation conditions (gyro noise proportional to leg speed, 4 % read drops, actuator friction scale 1.0 to 1.5, stale joint positions, hidden joint zero offsets, IMU 0 to 2 ticks old).
- Arm B: arm A plus heading hold in training: on half of the forward zero-turn environments (about 10 % of all environments) the yaw-rate command is clip(K * wrap(heading at resample - heading), -1, 1) each control step, K uniform in [3, 6] per environment. No integral term, no trim. The range 3 to 6 is meant to cover the robot's loop, since the robot answers 1.8 times harder than the sim.
- Rewards, network, critic unchanged. Steadiness is judged on the robot only (median over 5 straight presses: jumps <= 6.5 per s, slow yaw sd <= 19 deg/s, turn-input sd <= 0.40 with no clamped stretch; no fall in stands and turns). The sim only rejects fallers.

Questions, in order of importance:
Q1. Why would the real robot answer this policy's turn input about twice as hard as the sim does, while walk61 matches? Rank the candidate mechanisms and, for each, name the cheapest discriminating check that uses data already on disk (robot brain logs with joint goals, encoder positions, currents, IMU; sim replays) before any that needs the robot.
Q2. Is arm B the right intervention? Specifically: is 10 % of environments enough to change the policy's closed-loop behaviour; does leaving out the integral term matter (KI 2.0 against KP 3.0); is randomising K the right stand-in for an unknown plant gain, or should the plant side be randomised instead (and how, in mjlab/MuJoCo terms); what would this training do to the high action-jump rate, which is also 2 times the sim's? Could a policy pass arm B's training by learning something unhelpful (for example ignoring small yaw commands)?
Q3. If you could change at most two things in tonight's launch at no extra GPU cost, what would they be and why? If you would not launch at all tonight, say what you would do with the 3 hours instead.
Q4. What is the shortest credible route to a sim that can screen straight-walk steadiness for this robot (actuator identification from the logs, foot compliance, something else)? Name the first experiment.
