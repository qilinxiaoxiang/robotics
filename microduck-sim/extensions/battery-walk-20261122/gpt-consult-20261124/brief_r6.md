# Round 6: how should a robot whose pack load sits near the servo limit be trained to walk? No launch is pending.

Same rules: read-only, no training, simulation, cloud or robot commands. Your round 5 answer is `answer_r5.md`. The owner's words since then (translated): "How do we train a robot with a jet pack on its back? Talk it over with ChatGPT more. Its load may be close to what the servos can do, or the servo margin is small; see whether there is a better way. Do not send runs out blindly."

Paths are relative to `microduck-sim/extensions/battery-walk-20261122/` unless they start with `microduck_rl/` or `CURRENT-STATE.json` (both under `microduck-sim/`).

## What was measured after round 5 (all without training)

1. Actuator ceiling, checked in code. The mjlab training environment builds bam's XL330 actuator with its default current limit 1.75 A: ceiling kt 0.36601 x 1.75 = 0.6405 N m (`microduck_rl/.venv/lib/python3.12/site-packages/bam/dynamixel/actuator.py:98`; the override in `microduck_rl/src/mjlab_microduck/robot/microduck_constants.py:172` is commented out). The runtime sim that replays the robot's brain uses 1.47 A = 0.538 N m (`microduck_rl/cmu/whole/dynamics/evaluate.py:73`). The robot's own Current Limit register has not been read (`CURRENT-STATE.json`, fact `leg_torque_limit`). The rail is 7.2 to 7.6 V, above the XL330's rated 6 V.
2. `p1-launch-20261124/feasibility_pack.txt`. Statics on one foot, hip roll (the largest): 0.192, 0.287, 0.334, 0.382 N m at pack fractions 0, 0.5, 0.75, 1.0 (36, 53, 62, 71 % of 0.538). Torque while walking, for the attempt-1 save from half-way up the mass ramp (bf-b4-off-1 model_5250), 20 envs, 5 s walk at vx 0.25 after a 10 s stand, sim ceiling 0.6405:
   - fraction 0.5: 0 falls in 20, median 0.331 m; knee ticks at or above 0.538 N m: 0.3 %.
   - fraction 0.75: 1 fall in 20, median 0.357 m; knee 4.4 %, hip pitch 1.7 %.
   - fraction 1.0: 7 falls in 20, median 0.366 m; knee 12.8 %, hip pitch 4.2 %, ankle 2.4 %; knee at the 0.64 ceiling at the 95th percentile.
   Frozen b2 at full pack: knee 20.4 %, 17 falls in 20. The attempt-1 end saves (model_6000) stand at full pack with 0 falls in 20 and peak torque 0.41 N m, and do not walk.
3. `p1-launch-20261124/incentive_audit2.txt` (256 envs per cell, 20 s episodes in the training env with pushes and command sampling). Reward per s on forward-command ticks, W = weight of the command-progress term:
   - fraction 0: b2 6.57 (26 of 256 fall, speed along the command 0.090 m/s for commands that average well above that); b2 fed a zero command 0.796 of it; the stander 0.692.
   - fraction 0.5: b2 5.18 but 206 of 256 fall; the stander earns 1.151 of b2 at W 0 and 0.926 at W 4 (it needs W 5.86 for 0.85).
   - fraction 1.0: b2 falls 255 of 256; both standers earn more at every W.
   By the rule written before the audit ran, neither arm of attempt 2 launches. The walker reference you asked for (model_5250 at fractions 0.5 to 1.0) has not been scored yet; the script is fixed to score progress on the reward's own tick.
4. Level rule as coded (`microduck_rl/cmu/finetune/kaggle/test_pack_levels.py`): a fall with under 2.0 s of forward command keeps its level; a creep at exactly 0.04 m/s is promoted; an env that always walks reaches level 10 and is then redrawn uniformly.
5. Hardware facts (`CURRENT-STATE.json`, fact `parts_flight_pack`): the pack weighs 905 g ready to fit, of which the two flight batteries are about 300 g (CAD budget 955 g with, 653 g without). The pack has four ducted fans; the flight contract's line B plans a pack policy that takes the fans' output as an input (`../flight-20261110/TRAIN-CONTRACT.json`, line B). With 30 % lift the single-foot hip roll reads 0.535 of the limit (`TRAIN-CONTRACT.json`, line P `feasibility`).

## Questions, ranked

1. Target. Given these margins, what should the owner be told is achievable on the robot, in this order of honesty: (a) stand with the full pack, fans off; (b) walk with the full pack, fans off; (c) walk at about two thirds load (pack without flight batteries); (d) walk with the full pack while the fans carry a stated share of its weight? For (b) give your estimate of whether the robot can do it at all if its limit is 0.538 N m, and what single robot-side read or test would settle it at the lowest risk (the Current Limit register; a hand-guarded stand with the attempt-1 stander; a servo temperature or current log while standing loaded).
2. Training design for the chosen target. Compare, with the failure you expect from each and its cost in 1.1 USD runs of 1500 iterations:
   - continuing from model_5250 (already walks at 0.5 to 0.75) instead of from b2, at a fixed load band rather than a ramp to full;
   - training with the environment's ceiling set to the robot's limit (1.47 A or the value read from the robot) so that a policy cannot learn to rely on torque the robot lacks;
   - a reward change that removes the stander's advantage where it actually comes from. The audit says the advantage is survival (the walker falls), not tracking: what is the published way to make "walk and stay up" beat "stand" for a heavily loaded biped (termination penalty, alive bonus gated on commanded progress, velocity-tracking kernel width, a minimum-speed term), and which one is least likely to buy a lunge?
   - payload as an observation or as privileged critic input, given the policy has one frame and no load estimate;
   - fan lift as part of the task from the start (line B), instead of a fans-off walk first.
3. b2 itself moves at 0.09 m/s for a 0.25 m/s command and falls in 26 of 256 twenty-second episodes without any pack. Is forking any pack policy from it sound, or does that weakness have to be fixed in the base walking recipe first? What would you read to decide?
4. Which checks must exist before the first new pack launch so that either outcome teaches something? Apply your round 5 four-line check to the design you recommend and say what the first read point and its stop rule should be.

Answer in at most 800 words, with the file and line each point rests on, and mark what you infer without a file.
