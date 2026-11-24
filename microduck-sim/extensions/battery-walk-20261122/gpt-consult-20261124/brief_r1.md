# Second opinion wanted: next training plan for a small biped (round 1)

You are a reviewer with read-only access to this repository. Do not run training, simulation or robot commands. Read what you need, then answer the ranked questions at the end. Be concrete and disagree where the evidence supports it; a list of generic RL tips is not useful. Say which of your points are supported by files you opened and which are your judgment.

## The robot and the effort

MicroDuck: a 14-servo biped (5 per leg, 4 neck/head), about 30 cm tall, Dynamixel-class position servos at 50 Hz policy rate, IMU, onboard A7Z computer. It is a build of Pollen Robotics' Microduck. Pollen's public policies (walk61, stand61, sitstand61, groundpick61) were trained on the 737 g stock body; only the exported actor ONNX files are public, not the checkpoints.

Our robot now carries a 3000 mAh battery backpack and weighs 918 g. Pollen's walk61 and stand61 fall on it. Effort "battery-walk" (contract: `microduck-sim/extensions/battery-walk-20261122/TRAIN-CONTRACT.json`, overview `OVERVIEW.html` in the same folder; training code `microduck-sim/microduck_rl/`, task config `src/mjlab_microduck/tasks/microduck_velocity_env_cfg.py`, launcher `cmu/finetune/kaggle/scratch_worker.py`, brain `microduck-sim/guide/firmware/mac/walk_brain.py`):

- S1: Pollen's recipe from scratch on our body model (PPO, 4096 envs, 4000 iterations). On the robot: walks, 11 to 12 action jumps per s in the first 3 s of a straight walk (walk61 on its good days: 2.8), 3 of 5 walking segments fell.
- S2: S1 seed 2 continued 1000 iterations with the robot's measured sensing and actuation conditions; arm B also puts the brain's straight-walk heading hold (PI on yaw, clipped turn command) into training. Four policies (a1, a2, b1, b2).

## What the robot showed on 2026-11-23/24 (stage S2)

Pass line: over 5 straight walks of 5 s at 0.25 m/s: jumps at most 6.5 per s, slow yaw-rate sd at most 19 deg/s, turn-input sd at most 0.40; 3 zero-command stands of 15 s; 3 left and 3 right turns in place of 6 s; no fall.

- No policy passes. b1 in an unattended fixed routine: jumps 7.55, slow yaw sd 24.2, turn-input sd 0.48. b2: 8.65 on one walk, then fell.
- b1's right turn in place from a stand (command 0.5 rad/s) started 3 of 15 times; left turns always start. The policy winds into a fixed pose and stays there (actions constant, trunk pitch +4 deg, no weight shift). Capping the brain's turn input at the trained maximum 1.0 did not help (0 of 4). Commanding 1.0 rad/s, which makes the input a step instead of a 0.6 s climb, started 2 of 2 within 0.2 s. The brain's law for a turn in place: input = vth + 3.0 x (held heading - yaw), held heading leading by at most ARC_LEAD, clipped at 1.25; training gives a constant command, range +-1.0.
- 3 of 26 straight walks from a stand on b1 did not start.
- Falls: 2 of 9 releases of a moving right turn (one b2, one b1) fell sideways 0.5 to 0.9 s after the release, 0 of 35 left-turn releases; one forward fall 5 s into a straight walk.
- The sim (MuJoCo via mjlab, with the same brain code in the loop) reproduces none of these: turns start 12 of 12 for every policy; release falls 1 of 72 in sim against 8 of 11 on the robot for S1.
- Style, all four policies: toe-out (hip yaw 7 to 15 deg more outward per foot than walk61, also present in sim), neck pitch 12 to 19 deg lower than walk61 at stand, backward walking at 0.12 to 0.30 of forward speed (walk61: 1.23), forward speed about 0.11 m/s for a 0.25 command in sim and on the robot.
- Stance under the S2 policies is left/right lopsided on the robot: left hip roll 3 to 5 deg wider than right, right hip-roll current 95 to 104 mA against 62 to 79 mA left; walk61 on the same backpack looked symmetric in the one 5 s stand we have. Hip-roll zero shifts were removed on 2026-11-23.
- Tables: `microduck-sim/extensions/battery-walk-20261122/robot-logs-20261123/s2-routine/` (run_*.txt, PREDICTION-*.txt), `s2-extra/`, `s2-asym/TABLE.txt`, `../s2-sim-extra-20261123/summary.txt`.

## What the owner did by phone afterwards and what he now asks

- With the head raised by the remote (head_pitch command about -0.25 rad absolute, default +0.349, so about 34 deg up; training samples head commands uniformly up to +-1.10 rad with a tracking reward, weight 2.0), a forward walk did not move, a left turn fell, and in a right turn the head lifted further. A 17 deg head-up changed nothing measurable (8 walks per arm).
- Bend (mode groundpick, Pollen's groundpick61) and sit/rise (Pollen's sitstand61) fell or were not followed. These skills are Pollen's 737 g policies and hand back to the stand slot, which now holds the S2 walking policy (Pollen's stand61 falls on this body). Body-pose commands have weight 0 in the walking task.
- He wants: (1) a decision whether to keep fine-tuning from an S2 checkpoint or to train a different model from scratch; (2) head controllability trained in, because the next goal is an approach behaviour (camera in the head, walk to an object, bend, pick up with the beak); (3) whether bend/sit should go into the next stage; (4) how the flight-pack training relates.

## Flight pack (effort `microduck-sim/extensions/flight-20261110/`)

A 905 g pack with four 50 mm ducted fans (vendor thrust 980 g each, never measured), worn on top of the battery backpack: robot 1823 g. Earlier pack-walking policies were walk61 fine-tunes on an older model. The owner asks whether "fans cancel the pack's weight" makes the robot equivalent to no pack, and whether pack training should run in parallel with S3 or start from S3. Computed from the model: with the pack, roll inertia 2.1x, pitch 1.3x, yaw 4.9x; translational mass doubles while foot normal force stays that of the bare robot; thrust is fixed to the trunk, so a 12.8 deg tilt gives 1.97 N sideways; thrust centre is 5.9 mm ahead of the pack's centre of mass (0.052 N m nose-up).

## Constraints

- The owner leaves on 2026-12-05 (11 days). After that the robot is not available.
- Compute: Kaggle free GPUs (about 10 h left until the quota resets on 2026-11-28, then 30 h per week; S1 from scratch cost about 5.4 quota hours for two seeds, a 1000-iteration continuation about 1.45), a Mac mini (CPU, MuJoCo screens), some AWS credits.
- Method rules we work under: one designed change per stage; a sim measure must first reproduce a robot-ranked failure before it is optimised against; robot acceptance by a fixed routine.

## My draft position (attack it)

1. Do not train until the sim reproduces the two robot-only defects (turn-start freeze under a ramped input, falls after release). Candidate causes of the gap: the lopsided stance (zero offsets or a left/right model error), foot-floor friction on polished floor, servo stiction at small goal changes (a slowly climbing command produces goal changes below breakaway), loop timing.
2. Then S3 = continue from b2 with one change: phone-shaped commands for every command kind (settled stand, press, hold 1 to 6 s, release to zero) passed through the brain's own turn law.
3. Head controllability and style (toe-out, neck, backing) as later single-change stages; the skills (stand, sit, bend) as separate policies retrained with Pollen's task configs on our body.
4. Flight pack: not equivalent to no pack; its own policy with thrust as an input, started from the best battery-walk checkpoint once one passes, not in parallel.

## Questions, most important first

1. Fine-tune from S2 or start over? Given that S1 (Pollen's recipe from scratch on our body) came out 4x more agitated than walk61 and S2's continuation only brought it to 2.7x, is another continuation the right bet, or does the evidence say the recipe itself does not fit this body (mass 918 g against 737 g, centre of mass further back and higher), so that the reward/randomization or the body should change? What would you check in the repository to decide, and what result would flip your answer?
2. The turn-start freeze: what mechanism best explains "freezes when the turn input climbs over 0.6 s, starts at once on a step, only on the robot, only to the right, only one seed"? Which single sim change would you try first to reproduce it, and which robot log reading would confirm it?
3. Falls after releasing a turn: same question. The brain lets the turn input decay over about 0.7 s after the release and then gives zero command, at which the policy is expected to stop stepping.
4. Is my "one change" for S3 the right one, and is it really one change? What pass and kill numbers would you set in sim before spending robot time?
5. Head control during walking and the skills (stand, sit/rise, bend): one multi-command policy or separate policies? What order, given 11 days?
6. Flight pack: parallel or sequential, and what is the minimum policy input and training setup that makes walking with fans carrying about half the body weight safe?
7. Anything in the plan or the evidence that looks wrong or missing to you.

Answer in at most 900 words, numbered by question, plain language.
