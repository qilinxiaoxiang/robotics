# Round 8: sit and bend (line K). The reads are now trustworthy and both skills are failing. What is the cause, and what is the next spend, if any?

Same rules: read-only, no training, simulation, cloud or robot commands. Owner's standing words (translated): "When you hit a problem, talk it over with GPT first; do not rush runs out. A run that returns no lesson is money wasted." He also said the S1/S2 from-scratch walking experience should guide these skills, and asked how Pollen trained them.

Paths are relative to `microduck-sim/extensions/battery-walk-20261122/`.

## Facts (all in `k1-launch-20261124/reads.txt`, lines from 06:12 on, and `ky-20261124/yardstick.txt`)

1. Sit, Pollen's recipe from scratch on the 918 g body, both seeds at 1250 updates (the point where Pollen's own run was resumed to 2250, `k1-launch-20261124/OFFICIAL-RECIPE.md`), 100 episodes each, scored with the robot's own hand-off check (both knees under 0.6 rad, pitch rate under 1.0 rad/s, tilt under 12 deg, held 0.3 s within 4 s; `guide/firmware/mac/walk_brain.py` 177-185):
   - seed 1: 56 cycles by the old scorer, 15 pass the hand-off; 37 never sat (stood through the sit command); 4 sat and never rose; 3 falls. 41 of its 56 cycles end the rise tilted 4 to 30.5 deg.
   - seed 2: 18 cycles, all 18 pass the hand-off; 77 never sat; 4 sat and never rose; 1 fall.
   - The recipe's stand and seated heights are reached under the policy (0.115 m and 0.061 m). Held open-loop for 3 s, the HOME stand pose tips over in 20 of 20 starts (pitch about -89 deg) and the SIT keyframe in 18 of 20.
   - The incentive audit under robot conditions gave: never_rises 0.790, never_sits 0.727, stand 0.710, lean_back 0.540 of the intended behaviour's return (pass line 0.85).
2. Bend, our 4 s hold variant of Pollen's ground pick, from scratch on the 918 g body (bw-k1-bend4-s1b), stopped by me at about iteration 2300: training-side falls per env-minute 31.7, 30.2, 29.2, 30.8, 29.9 at iterations 500 to 1500 (flat); cycle reads at 1500 and 2000, 60 episodes each, under both the robot's schedule and the training env's own command: 60 of 60 fall, 53 to 55 of them in the descent at about 1.2 s; 1 env of 60 reaches the hold; p99 hip torque 0.633 N m at 2000 (model ceiling 0.6405). The training-side "hold pitch 26.8 deg" is survivorship: it averages only envs that reach phase 0.33.
3. Yardstick KY (killed 2026-11-24): Pollen's own groundpick61 replayed in sim holds the bend 20 of 20 on Pollen's 737 g body, falls backward 15 to 18 of 20 on the 918 g body, and also 12 to 15 of 20 on the 2026-11-01 battery body on which the real robot held the bend for about 80 s. sitstand61: 16 of 20 backward falls on the 918 g body. stand61 itself fell in the 2 s before the skill in 2 to 5 of 20 on both battery bodies. So the sim does not reproduce a bend the robot did.
4. On the robot with the 918 g body, the owner's trials of the official sit and bend policies "either fall or do not obey" (2026-11-24). Walking from scratch on this body in the same sim family does transfer (S1/S2: the robot walks on b2).
5. Correction since round 7: the actuator ceiling in the training env is 0.6405 N m (1.75 A) and the robot's current reaches 1.75 A in logs; K1's reads run in the training env.

## Questions, ranked

1. Cause. Rank the candidate causes for the bend failing in sim on both battery bodies while the robot held it on one of them: (a) the battery bodies' centre of mass in the model is too far back or too high (the model's stand pose tips backward open-loop); (b) the bend reference pose itself is not statically feasible on a heavier, rear-loaded body and the robot only held it by ankle stall and friction the sim lacks (`CURRENT-STATE.json` fact `ankle_bend_stall`); (c) hip torque at the ceiling in the descent; (d) something in our skill env or read. For each, name the zero-cost check on files or a CPU-only computation that would separate it from the others, and what result would confirm it.
2. Sit. Is resuming to 2250 (Pollen's route) the right next spend, on which seed, or both (about 1 USD each)? Seed 1 sits more but rises tilted; seed 2 mostly refuses to sit but its cycles are clean. With never_sits at 0.727 and stand at 0.710 of the intended return, is "ignore the sit command" a predictable resting point of this reward, and would you change one thing before resuming (and which)? Give the read point, the 100-episode stop number, and what each outcome teaches.
3. Bend. Given point 3, is any bend training in this sim worth money before the model reproduces the robot's 2026-11-01 bend? If not, what is the shortest path: fix the body model from existing robot data (tip test, scan, quiet-stand logs), or change the bend target to one that is statically feasible on the 918 g body?
4. Which of the owner's S1/S2 walking lessons actually apply here (from-scratch on the robot's own body, measured noise in training, deploy gate on the first save, judging by the task count instead of reward), and which did line K skip?

Answer in at most 700 words, with the file and line each point rests on, and mark what you infer without a file.
