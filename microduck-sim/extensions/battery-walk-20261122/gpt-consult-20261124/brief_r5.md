# Round 5: before spending more on training, which launches can return a lesson?

Same rules as earlier rounds: read-only, no training, simulation, cloud or robot commands. Earlier rounds are in this folder. Say which points rest on files you opened, and where you are reasoning without a file.

The owner's words, 2026-11-24 about 05:20 (translated): "No need to waste. When you hit a problem, talk it over with GPT first; do not rush everything out to train. Meaningful parallelism is good. What we saw before were runs that burned money and returned no lesson; that is not acceptable." His goal is unchanged: results in one to two days on (W) walking from a quiet stand, (K) sit-and-rise and bend-and-rise on the 918 g body, (P) walking with the 905 g flight pack fitted, fans off.

Paths are relative to `microduck-sim/extensions/battery-walk-20261122/` unless they start with `microduck_rl/` (which is `microduck-sim/microduck_rl/`). The contract is `TRAIN-CONTRACT.json` (lines W, K, P; stages S3, K1, P1). Compute: AWS g5.xlarge, about 1 USD per run-hour, 2.6 s per PPO iteration at 4096 envs, 6 instances at most.

## Decision 1 (most money at stake): pack walking, P1 attempt 2. Nothing launched yet.

Attempt 1 (two seeds, about 1 USD each): the walking policy bw-s2c-b2 continued on the pack body with the pack's mass ramped in over 500 iterations, learning rate capped at 5e-5. Both seeds became standers: forward speed 0.001 m/s at ramp end.
- `p1-launch-20261124/reads.txt`: the save at half ramp walked at full pack (7 and 6 falls in 20, median 0.073 and 0.032 m/s); the saves at ramp end stand and do not move.
- `p1-launch-20261124/incentive_pack.txt`: at full pack, reward per s on forward-command ticks is 5.88 for the stander, 5.75 for the same policy fed a zero command, 1.75 for frozen b2 (32 of 32 fall). Linear tracking pays 1.31 to 1.34 per s whether standing or walking. No fall term among the 16 reward terms.
- `p1-launch-20261124/torque_walk.txt`: frozen b2 peaks at exactly 0.64 N m in every joint group at half and at full pack, although the model's force range is 1.068 N m; its knee position error grows from 0.51 to 0.83 rad between half and full pack. The share of ticks at 0.64 was not measured. The standers peak at 0.41 N m.
- `p1-launch-20261124/frozen_screen.txt`: frozen b2 at half pack walks (4 falls in 20, median 0.386 m in 5 s); at full pack 17 falls in 20.
- `p1-launch-20261124/literature_payload.md`: published payload recipes.

Attempt 2 as written (contract, line P, stage P1, attempt 2 and `route_reviews`): fork from b2 again; (1) per-environment pack levels, 11 levels, start levels 0 to 5, up after an episode with no fall and mean forward speed at least 0.04 m/s under a forward command, down on a fall or on standing; (2) in one arm a reward term on forward-command ticks, W times clip(speed along the command / commanded speed, 0, 1), W chosen from 2, 3, 4 by an audit that is running now (rule in `preflight.incentive_audit_rule`: the stander must earn at most 0.85 of b2 at pack fractions 0 and 0.5). Code: `microduck_rl/src/mjlab_microduck/tasks/mdp.py` (`pack_mass_ramp` level mode, `pack_level_track`, `cmd_progress`), `microduck_rl/src/mjlab_microduck/tasks/cmu_asbuilt.py` (`apply_pack_options`, `apply_cmd_progress`), `microduck_rl/cmu/finetune/kaggle/scratch_worker.py`, `microduck_rl/cmu/finetune/kaggle/test_pack_levels.py`. Planned: 2 seeds with the term, 1 without, 1500 iterations each, about 1.1 USD per run.

Questions:
1. Is walking at full pack feasible at all in this actuator model? Read `microduck_rl/src/mjlab_microduck/actuator/friction_dr_bam.py` and the robot constants: what caps the output near 0.64 N m, and is that the real XL330 limit at the 7.2 V rail the robot conditions use? Given b2's knee error at full pack, what is the cheapest read that needs no training and would settle feasibility (for example static single-support torque at pack fraction 1.0 against the ceiling)? If full pack is infeasible, which pack fraction is the honest target to tell the owner?
2. If feasible: is attempt 2 the right next spend, or would one arm suffice to learn the lesson? Name the exploit you expect from the progress term and the level rule as coded (lunge and fall, creeping at 0.04 m/s, levels oscillating), and whether the missing fall term must be fixed first.
3. Fork from b2 at 5e-5 against a from-scratch run with payload randomized per episode from iteration 0 (the published recipe): which should be the first spend, and why?

## Decision 2: sit and bend, K1. Four runs are live; three more are held.

Live: bw-k1-sit-s1 and -s2 (Pollen's sit recipe from scratch, 1250 iterations, at about 800 now), bw-k1-sit-w1 (warm start from Pollen's sitstand61 actor), bw-k1-bend4-s1b (our bend4 recipe from scratch, 4000 iterations, at about 500). Held: bw-k1-bend4-w1 (warm start from groundpick61), bw-k1-bend-p1 (Pollen's ground-pick recipe from scratch), the sit resumes to 2250.
- `k1-launch-20261124/COMMANDS.md`, `k1-launch-20261124/reads.txt`, `k1-launch-20261124/audit-a/`: the incentive audit under robot conditions (gate: a degenerate behaviour may earn at most 0.8 of the intended behaviour's reward per s). Sit: never_rises 0.790, passes by 0.01. bend4: all cases at or below 0.24. Pollen ground pick: squat 1.034, stand_walker 0.898, stand 0.844: fails, so bend-p1 is held. "Intended" is Pollen's policy on a mass-compensated body; on the 918 g body Pollen's own sit policy earns 3.42 per s against 5.73 compensated, and it falls 20 of 20 in the training environment.
- Contract, stage K1: `kill`, `bank`, attempt 1 `prediction` and `preflight`.

Questions:
4. For each of the four live runs: can it still return a lesson worth its remaining cost (sit runs about 0.5 USD each to 1250; sit-w1 about 2 USD; bend4-s1b about 3 USD)? Which, if any, should stop now, and what exactly should the 1250 sit read show for the resumes to be worth launching?
5. Pollen's ground-pick recipe fails our audit although it produced a working policy on Pollen's body. Is the audit's gate wrong, or is the recipe really exposed on our body? Should bend-p1 (the published-recipe baseline) run, and if so in place of which run?
6. Is the warm start from an exported actor only (no critic, no action std, no normalizer state beyond what the ONNX bakes in) worth a run each for sit and bend, given what the smoke showed (`k1-launch-20261124/COMMANDS.md`: the warm start reproduces the source actions exactly)?

## Decision 3: walking from a quiet stand, S3. Training done; nothing running.

- `s3-launch-20261124/reads_w0.txt`: the two control runs (W0) cannot be told from frozen b2 in the sim screen (0 falls in 12 in every cell, action jumps and yaw spread within seed noise). The screen does not contain the robot's failing case (a start from a quiet stand).
- Contract, stage S3, attempt 1 `reads_wh_training` and `reading_wh_20261124`: in the arm that should train presses after a quiet stand, the quiet rule never fired (settled_timeout_share 1.0 on every row), so it trained on presses 4 to 8 s into a stand by timeout.

Question:
7. Is there any S3 training worth launching before the robot has compared frozen b2, a W0 save and a Wh save on starts from a quiet stand? If not, say so plainly. If the quiet rule's thresholds should be fixed first, which read of existing metrics shows the right threshold?

## Method

8. Two spends today returned little: P1 attempt 1 (launched without the stand-against-walk reward audit on the new body) and 0.4 USD on a bend run whose built-in guard would have stopped it before the contract's read point. Give a pre-launch check of at most five lines, each answerable in minutes from files, that would have stopped both, and apply it to every held launch above with a go or no-go for each.

Answer in at most 900 words, ranked by money at stake, each point with the file and line it rests on.
