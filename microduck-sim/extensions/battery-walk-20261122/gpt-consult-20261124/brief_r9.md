# Round 9: full-pack walking, the incentive gate failed its own audit

You are a second opinion for a robot-learning effort. Read-only. Answer in at most 60 lines, plain prose, with file
and line references for every claim you take from the repository. Working directory: /Users/xiangzheng/code/robotics.

## What is being trained

MicroDuck (small biped, 14 XL330 servos, position control). Body 918 g. A flight pack of about 905 g goes on its back
(fans off while walking), so the walking body is about 1820 g. Owner's requirement (line P of
microduck-sim/extensions/battery-walk-20261122/TRAIN-CONTRACT.json): the robot walks with the full pack on, fans off.
Leg servo ceiling in the model: 0.6405 N m (1.75 A); static one-foot hip roll at full pack is 60 % of it
(microduck-sim/extensions/battery-walk-20261122/p1-launch-20261124/feasibility_pack.txt).

History of P1 (stage sheet and attempts in the contract, line P, stage P1):
- Attempt 1: the battery-walk policy b2 (walks at 918 g on the robot) continued 1500 iterations with the pack mass
  ramped 0 to 1 over 500 iterations. Result: model_5250 (pack fraction about 0.5 in training) still walks; by
  model_6000 the policy stands still at full pack (20 of 20 upright, no travel). Frozen model_5250 at full pack: 13 of
  20 starts walk 0.25 m in 5 s upright, 7 fall.
- Attempt 2 (not launched): continuation of model_5250 at fixed full pack with one change, an "upright progress
  gate": under a forward command, the positive upright reward is multiplied by clip(mean speed along the command over
  the last 1.0 s / 0.10 m/s, 0, 1). Rule written before the audit: launch only if stander, creep and lunge-then-fall
  each earn at most 0.85 of model_5250's 20 s return, falls included.

## The audit result (2026-11-24 06:42)

microduck-sim/extensions/battery-walk-20261122/p1-launch-20261124/incentive_audit3.txt (raw rows in
p1-launch-20261124/audit3/incentive_w3.json). 256 envs, full pack, command vx 0.25 m/s for 20 s, resets after falls
counted in the return.

Gate on, return relative to model_5250 (98.1): stander model_6000 1.050 (9 falls, speed 0.00); creep (model_5250 fed
vx 0.04) 0.925; lunge (model_5250 fed vx 0.6) 0.925 with 1354 falls; fed vx 1.0 0.659. model_5250 itself: 814 falls
in 256 envs x 20 s, alive share 0.38, speed 0.08 m/s against the 0.25 command. Gate off the stander was at 1.311.

Per alive second, gate on, walker model_5250 against stander model_6000:
track_linear_velocity 1.281 vs 1.046 (the stander at zero speed keeps 82 % of the walker's tracking reward);
track_angular_velocity 0.881 vs 1.823; upright 1.115 vs 0.034 (the gate works on this term); pose 0.258 vs 0.539;
head_pose_tracking 1.872 vs 1.962; action_rate_l2 -0.664 vs -0.148; air_time 0.956 vs 0.031.
A fall costs the walker almost nothing: 4.9 per second averaged over the horizon against 5.46 per alive second, with
3.2 falls per env per 20 s.

So the gate fails the 0.85 line on all three degenerate policies and bf-b4-full-1 is not launched.

## My reading and proposal (attack it)

1. The stander is paid for things that do not need walking: linear tracking with a kernel wide enough that zero speed
   under a 0.25 command earns half the maximum, yaw-rate tracking, head pose, joint pose.
2. Falling is free, so lunge-then-fall is as good as careful walking.
3. Proposed single redesign of the incentive under a forward command (one audit run, then one training run):
   (a) apply the same progress gate to every positive term except track_linear_velocity (track_angular_velocity,
   pose, head_pose_tracking, upright); (b) add a termination cost per fall sized so that lunge at vx 0.6 lands under
   0.85 of the walker. Estimated from the table: stander about 0.25 to 0.3, lunge about 0.8 with a cost of 5 per
   fall.
4. Alternatives I have not chosen: a command curriculum at full pack (train at 0.10 m/s first, where model_5250's
   measured speed already is, then raise); from-scratch training of Pollen's walking recipe on the 1820 g body; a
   narrower linear-velocity kernel alone.

## Questions

1. Is the 0.85 line against model_5250 the right test at all, given that model_5250 is itself a poor walker at full
   pack (814 falls)? If the reference should be something else (for example the per-alive-second reward of a
   non-falling walker at the commanded speed), say what and how to compute it from what exists.
2. Which single change is most likely to make walking the optimum at full pack, and what does the published
   legged-RL practice (legged_gym, mjlab velocity task, Pollen's Open Duck recipe in
   microduck-sim/microduck_rl and battery-walk-20261122/k1-launch-20261124/OFFICIAL-RECIPE.md, payload papers
   summarised in p1-launch-20261124/literature_payload.md) do about the standing-still optimum and about fall cost?
   Check whether the walking env in microduck_rl already has a termination penalty or an is_alive term and at what
   weight, and what kernel width track_linear_velocity uses (cite file and line).
3. Is (3a)+(3b) one change or two for the purpose of learning a lesson from the run? If you would run only one of
   them, which?
4. Is there evidence in the files that full-pack walking at 0.25 m/s is beyond the servo ceiling (per-joint torque
   during model_5250's walking ticks before falls), which would make a lower commanded speed the honest target?
5. One prediction each for my proposal and for your preferred alternative: at +250 iterations, how many of 20 starts
   walk 0.25 m in 5 s upright (frozen model_5250: 13) and how many fall (7).
