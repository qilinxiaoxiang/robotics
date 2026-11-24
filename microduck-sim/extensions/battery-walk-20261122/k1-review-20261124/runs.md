# K1 sit and bend runs, night of 2026-11-23 to 11-24

Read-only review, 2026-11-24. Sources: `../TRAIN-CONTRACT.json` (line K, stage K1, attempt 1, `reads_20261124`), `../k1-launch-20261124/COMMANDS.md`, `OFFICIAL-RECIPE.md`, `reads.txt`, and the run folders `mac-mini:~/code/microduck-train-aws/<run>/out/runs/<run>/` (`status.json`, `run_record.json`, read and rehearsal JSONs). "Inference" marks anything not read directly.

Every training run below used `cmu/finetune/kaggle/skill_worker.py` on AWS g5.xlarge with `--model current --conditions robot --num-envs 4096 --expect-manifest-sha be3d2984...` (the 918.00 g battery-backpack body, `battery-v2m5-w918-20261123`). No run trained on Pollen's 737 g stock body. `skill_worker.py` line 67 allows only `MODELS = ("current",)`.

## Training runs

### Sit (Pollen's `Mjlab-SitStand-Flat-MicroDuck` recipe)

**bw-k1-sit-s1**
- Start: from scratch, seed 1.
- Recipe change from Pollen's: robot conditions only.
- Iterations: 0 to 1249. Last save model_1249.pt.
- Read at 1249 (100 episodes, reads-d): 56 cycles, of which 15 pass the brain's hand-off check. never_sat 37, falls 3. 41 rises ended tilted 4 to 30.5 deg.

**bw-k1-sit-s2**
- Start: from scratch, seed 2.
- Recipe change from Pollen's: as s1.
- Iterations: 0 to 1249. Last save model_1249.pt.
- Read at 1249 (reads-d): 18 cycles, all 18 pass the hand-off. never_sat 77, falls 1.
- Rise analysis: 5 of 23 rises stuck on the forehead, peak pitch median 38.5 deg (`rise-analysis-20261124/sim_rise_s2_1249.txt`).

**bw-k1-sit-s1r**
- Start: full-checkpoint resume of s1 model_1249 (counter 30000).
- Recipe change from Pollen's: as s1. This is Pollen's stage-2 continuation.
- Iterations: 1250 to 2249.
- Reads (reads-g, 100 episodes; hand-off count, then within 30 / 40 deg, then never sat, then falls):
  - 1750: 56 (9 / 55), never sat 11, falls 7.
  - 2000: 49 (15 / 48), never sat 19, falls 13.
  - 2249: 52 (10 / 49), never sat 30, falls 7.
- Peak tilt median 31.6 to 33.2 deg.

**bw-k1-sit-s2r**
- Start: full-checkpoint resume of s2 model_1249.
- Recipe change from Pollen's: as s1.
- Iterations: 1250 to 2249.
- Reads (same format):
  - 1750: 70 (17 / 70), never sat 10, falls 4.
  - 2000: 68 (20 / 63), never sat 10, falls 6.
  - 2249: 69 (6 / 68), never sat 7, falls 8.
- Peak tilt median about 32 to 33 deg.
- Rise analysis at 2249: 11 of 88 rises stuck on the forehead (`sim_rise_2249.txt`).
- Robot: this is the sit that went to the robot.

**bw-k1-sit-w1**
- Start: warm start of the actor and normaliser from sitstand61.onnx. New critic, std 0.25, learning rate capped at 1e-4, counter 0.
- Recipe change from Pollen's: our own warm-start route.
- Iterations: stopped at 750 by the coordinator.
- Result: mean reward 87.2 at 750. No cycle read.

**bw-k1-sit-rt-s1**
- Start: from scratch, seed 1.
- Recipe change from Pollen's: the body's targets were re-measured:
  - `--sit-pose`: ankle -0.3572, hip 0.4879;
  - `--stand-pose`: ankle 0.2501, hip 0.2554;
  - `--stand-z 0.1125 --sit-z 0.061 --sit-spawn-z 0.061:0.076`.
- Iterations: 0 to 2249 in one run.
- Reads:
  - 1250: 33 hand-offs (11 within 30 deg), never sat 53, falls 2 to 3, peak tilt median 31.3 deg (p90 37.2).
  - 2249: 53 hand-offs (13 within 30 deg), never sat 30, falls 5.
- Brain rehearsal: never completes all three conditions.

**bw-k1-sit-rt-s2**
- Start: from scratch, seed 2.
- Recipe change from Pollen's: as rt-s1.
- Iterations: 0 to 2249.
- Reads:
  - 1250: 60 hand-offs (43 within 30 deg), never sat 21, falls 4.
  - 2000: 55 hand-offs (26 within 30 deg).
  - 2249: 57 hand-offs (22 within 30 deg), never sat 11, falls 5, peak tilt median 32.4 deg.
- Brain rehearsal at the default stops: 0 of 3.

### Bend (Pollen's `Mjlab-GroundPick-Flat-MicroDuck` recipe)

**bw-k1-bend4-s1**
- Start: from scratch, recipe bend4.
- Recipe change from Pollen's: the bend4 terms:
  - torque hinge -12;
  - mouth high or low terms at -240 each;
  - trunk pitch band -150;
  - knee near its limit -20;
  - stance off at rest -20;
  - a 4 s held crouch;
  - a hand-back to the walker bw-s2c-b2.
- Iterations: stopped at 350 (replaced by s1b).
- Result: none.

**bw-k1-bend4-s1b**
- Start: from scratch, recipe bend4, `--bend-guard observe`.
- Recipe change from Pollen's: as bend4-s1.
- Iterations: stopped at about 2400. Last save model_2250.pt.
- Results:
  - Training falls per env-minute about 30, flat from iteration 500 to 1500.
  - Cycle reads at 1500 and 2000: 60 of 60 falls, about 1.2 s into the descent. 1 env of 60 reached the hold (knee 0.512, pitch 20.9 deg).

**bw-k1-bend4-w1**
- Prepared, never trained. The Mac mini folder holds the bundle only, with an empty `out/`.

**bw-k1-bend-p1**
- Start: from scratch, Pollen's recipe, seed 1.
- Recipe change from Pollen's: robot conditions only.
- Iterations: 0 to 1999. The count Pollen used for groundpick61 is not recorded.
- Training-schedule reads (60 episodes; low-phase medians):

| save | falls | completed bends | envs with one | knee (rad) | pitch (deg) | mouth (cm) |
|---|---|---|---|---|---|---|
| 1000 | 1 | 44 | 25 | 1.151 | 19.1 | 3.27 |
| 1500 | 0 | 37 | 26 | 0.924 | 25.2 | 3.41 |
| 1750 | 1 | 25 | 18 | 0.967 | 22.8 | 3.45 |
| 1999 | 1 | 28 | 16 | 1.277 | 16.6 | 3.33 |

- Brain rehearsal, pose at the mouth's lowest point:
  - model_1500 (reads-k): hip pitch L -0.58 / R 0.85, knee 1.06, ankle 1.09, peak tilt 40.3 deg.
  - model_1999 (reads-n, reads-q): hip 0.19 to 0.31, knee 1.17 to 1.24, ankle 1.14 to 1.21, tilt 24 to 30 deg.
- Robot: this is the bend that went to the robot.

## Robot trial, 2026-11-24 12:59 to 13:13 (`robot-logs-20261124/FINDINGS.md`)

- Sit: s2r model_2249, with `--hard-max-action-sit 4.5 --max-tilt-sit 45`. 0 of 2 sit-and-rise. Both rises rested on the head at 28 to 30 deg. The descent dived to 32 deg.
- Bend: bend-p1 model_1999. 0 of 4 clean. All 4 struck the head. 2 of 4 fell after the hand-back, with the neck at -1.3 to -1.4 rad.
- Robot hold pose, medians of 4: hip 0.225, knee 1.20, ankle 1.18, pitch 17.5 deg. groundpick61 on the robot (10 bends, 650 mAh pack, 11-02 to 11-17): hip 1.32, knee 0.51, ankle 1.32, pitch 34 deg (`bend-compare-20261124/summary.txt`).

## Non-training jobs

- bw-k1-smoke-a, -b: export, fetch, resume and warm-start checks.
- bw-k1-audit-a: incentive audit under robot conditions.
- bw-k1-reads-b to -s (reads-c was terminated while booting): cycle reads, target-pose holds, anchor reads and brain rehearsals. The raw files are in `mac-mini:~/code/microduck-train-aws/bw-k1-reads-*/out/runs/*/{reads,rehearse}/`.

## Policies the KY stage replayed in sim (robot conditions, 20 episodes)

These are the official policies on several bodies. The joints are taken at the episodes' maximum pitch. From `ky-20261124/controls` and `ky-20261124/ky2-cells`.

| policy and body | falls / 20 | max-pitch median (deg) | hip L / R | knee L | ankle L |
|---|---|---|---|---|---|
| groundpick61 on Pollen 737 g | 0 (20 held 4 s) | 29.6 | -1.19 / 1.15 | 0.67 | 1.40 |
| groundpick61 on battery-20261104, 960 g, official conditions | 11 | 20.4 | -1.01 / 1.14 | 0.74 | 1.36 |
| groundpick61 on 918 g, seed 1 | 20 | 4.0 | -0.55 / 0.69 | 0.40 | 0.56 |
| groundpick61 on 918 g, seed 2 | 20 | 5.8 | -0.56 / 0.80 | 0.44 | 0.70 |

On the 918 g body the policy fell backward before it folded.

sitstand61 on the anchor read (reads-j, 100 episodes; hand-offs, falls, peak tilt median on hand-off cycles):
- Pollen 737 g, official conditions: 47 hand-offs, 35 falls, 11.1 deg.
- Pollen 737 g, robot conditions: 31 hand-offs, 43 falls, 12.6 deg.
- 918 g: 0 hand-offs, 100 falls.
