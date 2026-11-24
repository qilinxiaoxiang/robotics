# Round 10: sit and rise on the 918 g body, design of the re-measured-target arm

You are a second opinion for a robot-learning effort. Read-only. Answer in at most 60 lines, plain prose, with file
and line references for every claim you take from the repository. Working directory: /Users/xiangzheng/code/robotics.
The owner is asleep and wants trained, robot-ready models when he wakes (about 8 hours). I decide; attack my plan.

## State (2026-11-24 07:20)

Body: MicroDuck with a battery backpack, 918 g. Stage K1 of
microduck-sim/extensions/battery-walk-20261122/TRAIN-CONTRACT.json. Pollen's sit recipe
(k1-launch-20261124/OFFICIAL-RECIPE.md section 1; cfg microduck_rl/src/mjlab_microduck/tasks/microduck_sitstand_env_cfg.py)
was trained from scratch by our code on our body, two seeds, to 1250 iterations. Both are now being continued to 2250
as Pollen did (runs bw-k1-sit-s1r, bw-k1-sit-s2r, reads at 1750, 2000 and 2249 due about 08:00). Pollen's ground-pick
recipe from scratch on our body (bw-k1-bend-p1) started 07:03.

Reads at 1250, 100 episodes each (k1-launch-20261124/retarget.txt, written 07:17 from per-tick data;
k1-launch-20261124/reads.txt lines 47 to 53; target_poses.txt; bend_statics.txt):
- seed 1: 54 sit-and-rise cycles, 12 pass the robot's hand-off check (tilt <= 12 deg, quiet, knee straight;
  guide/firmware/pi/walk_brain.py 177 to 185), 37 never sat, 5 fell. All 42 failed hand-offs end the rise in a steady
  forward lean, median +29 deg, asymmetric: left leg near HOME, right knee +0.33 rad bent the wrong way, right ankle
  0.55 rad past HOME. 34 fail on tilt, 8 on knee.
- seed 2: 17 cycles, all 17 pass; 77 never sat (they do not start: knee stays under 0.3 rad, quiet stand at +9 deg).
- Quiet standing of both policies: trunk pitch +7 to +8 deg, ankle offset about -0.14 rad from HOME. Kinematics: at
  HOME our centre of mass is 6.1 mm in front of the heel (Pollen's body 18.8 mm, foot 50.6 mm); the policies' own
  stands put it at 23.6 and 28.4 mm.
- Seated: Pollen's SIT keyframe held open-loop holds 18 of 20 on Pollen's body and 3 of 20 on ours (17 tip
  backward). Rigid-body seated rest: Pollen's rests at +4 deg with a 16.5 deg tip-back margin; ours rests at +5.5 deg
  with 8.5 deg. The policies' own seated poses do not improve the margin.
- Pollen's doc says STAND_Z and SIT_Z are "MEASURED in sim, never carried across robot or keyframe changes"; K1
  carried them over.
- The old bend recipe of ours (bend4) fell 60 of 60, nearly all backward during the descent, trunk already leaning
  back 14 to 16 deg, no joint near the torque ceiling.

## My plan for the new arm (bw-k1-sit-rt, two seeds, from scratch, 2250 iterations in one run, about 2.5 USD each)

One conceptual change: the recipe's targets are re-measured for this body. Everything else is Pollen's recipe.
1. Stand target for the pose rewards: HOME plus ankle -0.203 and hip pitch -0.2025 rad (centre of mass 18.8 mm in
   front of the heel as on Pollen's body, trunk pitch 0, z 0.1149). The action offset, default joint positions and
   observations stay HOME, so the robot code does not change.
2. Sit target: SIT keyframe plus ankle -0.357 and hip +0.08 rad: rear margin 35.4 mm and 16 deg tip-back margin as
   on Pollen's body, but the seated rest is +14.75 deg nose-down (Pollen's +4).
3. Because of that, the upright terms would pay 19 % less when seated on target, which makes refusing to sit
   relatively better paid. So the upright reference pitch follows the posture blend: 0 standing, +14.75 deg seated.
4. STAND_Z 0.114, SIT_Z 0.058, seated spawn at the new sit pose.
5. Before or beside the launch: a 20-env open-loop hold test of both new poses in the training env (the test that
   gave 18 of 20 for Pollen's SIT on Pollen's body). If the new SIT holds fewer than 12 of 20 the training is stopped.
The hook for 1, 2 and 4 exists (flags --sit-pose, --stand-pose, --stand-z, --sit-z in
microduck_rl/cmu/finetune/kaggle/skill_worker.py; copies of the three pose reward terms in
microduck_rl/src/mjlab_microduck/tasks/cmu_skill_env_cfg.py). Item 3 is being written.

## Questions, most important first

1. Is the refusal to sit (37 and 77 of 100) better explained by the seated tip-back margin, or by something in the
   reward or command that the re-measured targets will not touch? Read the sit cfg's reward terms and the audit in
   k1-launch-20261124/COMMANDS.md lines 79 to 82 (never_sits earns 0.727 of the intended reference). If you think the
   continuation to 2250 alone will fix refusal, say what number you expect at 2250 for each seed.
2. Sit target: full margin at +14.75 deg with the upright reference moved (my plan), or a half correction (about
   +10 deg, 12 deg margin) with the upright terms untouched? Which is more likely to give 90 of 100 hand-offs and to
   survive on the robot, and is item 3 a second change that should be a separate arm?
3. The asymmetric +29 deg rise end of seed 1: is this a known immature-policy state that Pollen's stage 2 curricula
   (rise speed cap from 1500, seated jerks and tip kicks) remove, or does something in the recipe allow it as a
   stable optimum on our body (the runner uses no symmetry)? Would the stand re-target remove the reason for it?
4. Bend: given the backward falls and the 6.1 mm heel margin, if bw-k1-bend-p1 squats or falls at 1500, is the right
   next single change the same stand re-target applied to the ground-pick recipe (return pose and spawn), or
   something else? One prediction for bend-p1 at 1500 (60 episodes: completed bends, falls).
5. Anything in items 1 to 5 that would make the trained policy fail on the robot although it passes in sim (the
   robot's own fixed stand uses ANKLE_BACK -0.045 at KP 400 and leans 4 deg forward; CURRENT-STATE.json facts
   open_loop_stand_pose and stand_posture_asbuilt).
