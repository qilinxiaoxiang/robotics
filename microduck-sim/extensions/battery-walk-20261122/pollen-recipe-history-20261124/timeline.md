# Pollen sit/stand and ground-pick: development history (read 2026-11-24)

Source: `microduck-sim/microduck_rl` (origin = qilinxiaoxiang fork, upstream = pollen-robotics/microduck_rl).
Read with `git log` / `git show` only. No commit by Shawn Xiang touches `microduck_sitstand_env_cfg.py`,
`microduck_ground_pick_env_cfg.py` or the deleted `microduck_sit_env_cfg.py`; all history below is Pollen's
(apirrone = Antoine Pirrone; drenayaz; Tom Mulder / tfrere for a translation and its revert).
Many commits exist twice under different hashes (a duplicated history, same timestamp and message, e.g.
a9f2b15e = c8321477); hashes below are the ones on HEAD's history.

## Which official files these are

- sitstand61.onnx md5 ae90646737b52e2c405ad5bf99882fb2 = `alpha_sitstand.onnx` = wandb `jngaedcs@model_1250`,
  code commit c832147 / a9f2b15e "better sit stand" 2026-08-12 (docs/sitstand_policy.md:8-18). It is the
  stage-1 policy, WITHOUT the 2026-10-01 seated fall-back hardening (that is vfhxgrum@2250, commit 77ffadf4).
- groundpick61.onnx md5 9852e1c75ca03d3cba52cf074d1603da = `alpha_ground_pick.onnx` in the
  pollen-robotics/microduck-simulator Space, added there 2026-08-25 (89f5399, tfrere). Neither repo records the
  run id or the training commit. Inference: trained between 2026-07-06 and 2026-08-25, i.e. either apirrone's
  07-06 recipe or drenayaz's 07-28 recipe; not settled.

## Ground pick (`microduck_ground_pick_env_cfg.py`)

51 commits on HEAD touch the file: apirrone 26 (2026-03-04 .. 07-15), drenayaz 23 (07-24 .. 07-28),
Tom Mulder 1 + tfrere 1 (translation and revert, 08-26/27). About 32 are substantive reward/timing/DR changes;
the rest are mjlab migrations and renames. No wandb run id appears anywhere in the file or its commit messages;
failures are recorded as "play" or real-robot observations.

Phase-commanded, cmd = [cos 2 pi phi, sin 2 pi phi, 0], task-space objective on the `mouth_tip` site.

### apirrone, 2026-03-04 .. 07-06
- 001fff2d 03-04 first recipe: mouth_ground_proximity w4 std 0.03, return_pose w2 std 0.3, upright 0.2,
  action_rate -0.6, neck_action_rate -0.3, torques -1e-3, period 4 s, reset z 0.12-0.13, pushes.
- 64d263a2 03-04 proximity std 0.03 -> 0.10. Why: "std=0.03 was too tight ... zero gradient from standing
  height". Return pose split: legs std 0.4, neck w3 std 0.15 "to prevent backward overshoot and head-body
  collision".
- 6c4afd4a 03-04 "tuning": proximity 4 -> 2, legs 2 -> 4 std 0.3, neck 3 -> 6.
- 7818d5c6 03-04 "try to get mouth perpendicular to ground": mouth_perpendicular_to_ground w1.
- 8712d5f7 03-04 "smoother ?": action_rate -0.6 -> -2.0, neck_action_rate -0.3 -> -1.0, torques -> -5e-3.
- 081ae7ae 03-06 separate collision XML per policy (walk / ground_pick / stand_up).
- 2bec2423 04-07 "fix ground pick" (3-line fix); 9945748e 05-21 obs-layout fix for the 61D obs (passive jaw joints).
- 91285077 05-27 "ground pick works but it hits the head on the ground": adds head_impact_contact sensor (neck
  subtree vs terrain) and head_impact_penalty w-0.5, threshold 2 N.
- dbc1bbfa/ac287546 06-30, dae8c011 07-06 port to mjlab 1.3.0 + BAM, DR matched to velocity, pushes kept at
  +-0.3 "softer than velocity's +-0.5 - a hard push mid-deep-crouch destabilizes this slow reaching task".
- 5593d4dd 07-06 "improve ground pick": feet_grounded w3. Why: "Without this the cheapest way to get the
  mouth to the ground is to tip forward and faceplant (feet lift off) - exactly the failure seen in play".

### drenayaz, 2026-07-24 .. 07-28 (branch new_pre_alpha_ground_pick; every commit co-authored by Claude Opus 4.8)
Spec: docs/superpowers/specs/2026-07-24-ground-pick-pose-following-design.md. Motivation: the task-space
recipe "descend[s] but rise[s] badly" (lazy optimum); a phase-interpolated STAND -> DOWN -> STAND joint-pose
target rewards rising exactly like descending.
- 8ae3157e 07-24 pose following interpolated by phase (DOWN = FOLD keyframe).
- ccc7c93f 07-24 DOWN_POSE = real robot read with read_pose.py, mouth on the floor; neck_pitch range widened to -2.6.
- 9d492100 07-24 "la policy arrivait trop fort au sol": head_impact -0.5 -> -2.0; DOWN head_pitch -0.91 -> -0.76.
- 8d28080c 07-24 "choc encore fort + tete coincee en bas au retour": neck_action_rate -1.0 -> -0.3 (heavy
  regularisation blocked the 2.8 rad neck return), longer rise, impact threshold 2 -> 1 N.
- 0e70e5b6, afca0792 07-24 DOWN head lifted via neck_pitch instead of head_pitch.
- 5fe42b7f 07-27 "bouche ne touchait plus ... instabilite au relever": neck_pitch -2.35, slower rise.
- acfdee77 07-27 "le coup au sol empire avec l'entrainement + relever difficile": diagnosis that
  mouth_ground_proximity rewarded z=0 (in the floor) against the pose target, so the policy "piquait dans le
  sol de plus en plus fort"; proximity removed, period 4 -> 6 s with a long rest, impact threshold 1 -> 3 N.
- b49c0ebc 07-27 head rearing ("cabrage") is learned: impact -2.0 dominated the pose term, the policy lifted
  the head to dodge contact cost; impact -2.0 -> -0.3.
- 24d5f8dc 07-27 "La pose DOWN (lecture brute) etait la vraie cause": DOWN put the mouth at z=0 with feet
  down (head driven into the floor) and had asymmetric legs (hip_pitch L+0.71/R-0.57) so the robot leaned and
  could not rise. Regenerated symmetric, mouth skimming at ~+0.6 cm.
- cc7a3e22 07-27 sequenced rise (head first, then legs); action_rate end -2.0 -> -3.0.
- ffd0b055 07-27 ABANDONS pose following: "elle enfoncait la tete et peinait a se relever". Back to the task-
  space recipe tuned for "closest without touching": proximity 2 -> 3, head_impact -0.5 -> -2.0 thr 1 N,
  perpendicular 1 -> 2, neck_pitch XML range restored.
- 6061dc17 07-27 "Un pied se levait": proximity at 3 had caught up with feet_grounded 3, so lifting a foot
  paid; feet_grounded 3 -> 5.
- 81a1ea38 07-27 feet_flat_penalty w-2 ("il se retourne le pied": foot rolling on the ankle while keeping a
  contact point). 3be970f7 feet_grounded back to 3.
- 7bee7ae0 07-27 return_upright w2 gated on the rise: "Le retour de pose seul ne garantit pas l'equilibre
  dynamique en se relevant".
- 2ec7ef75 07-28 segmented phase gates replace the sinusoid weighting ("qui couplait tout"): slow descent,
  short low hold, slow rise, long rest; period 6 s.
- 52c9665d 07-28 "Il tombait meme droit": pushes +-0.3 -> +-0.15; play push interval 2-4 s.
- 1df419fd 07-28 neck_vel_descent_penalty w-0.1 (anti-dive, gated off on the rise).
- 7a7e081a 07-28 "Il avait du mal a se relever": legs return 4 -> 6, return_upright 2 -> 4, RISE_END 0.60 -> 0.70.
- c931b872 07-28 real robot: "Geste OK en sim ... mais remontee non transferee en reel"; period 6 -> 4 s to
  test the runtime-slot-window hypothesis. No later commit records the outcome.
- 1699fa96 07-28 segments 1.5/0.2/1.5/0.8 s at 4 s (note: RISE_END 0.80 > the 0.7 cut in infer_policy).
- 9b96bf10 07-28 random 10-40 g mouth payload applied as a force on the rise.

Final recipe has no term on hip versus knee during the descent: legs are rewarded only on the return
(ground_pick_return_pose_legs, gated phi >= HOLD_END). The descent shape is whatever puts the mouth tip low with
both feet flat and down, trunk upright weight only 0.2.

## Sit / stand lineage

Three task files, in order. Commits on HEAD: old sitstand 6 (05-11..05-13) + later edits, deleted sit env 27
(05-15..08-12, deleted c2b5419f 08-25), standup env ~95 (03-05..08-25, the rise lessons), rebuilt sitstand
5 substantive (08-12 x4, 10-01). All apirrone.

### 1. Phase-cycle sitstand, 2026-05-11 .. 05-13 (841bb857 .. 3b44ef24)
Copy of the ground-pick structure: cmd [cos, sin, 0], period 8 s, SIT keyframe knee +-1.0472 at HOME
hip_pitch, neck_pitch 1.22 / head_pitch -1.22; rewards phase_height_track 5, sit_grounded 5, sit_stability 3,
stand_pose_* 2/6/4, action_rate -2.0. Commit messages are all "sitstand"; no outcome recorded. Replaced.

### 2. One-way sit env `microduck_sit_env_cfg.py`, 2026-05-15 .. 07-28 (deleted 08-25)
- 05-15 .. 05-18: 24 commits titled "sit"/"sit env"/"sit gently"; no reasons recorded.
- 7eb45349 07-27 rewrite ("previous robot sat BRUTALLY"): |a_z| at -0.02 was negligible against ~21 of task
  reward, so a fast drop was near-optimal -> descent-speed cap; DR/obs/regularisers matched to velocity2 and
  task-reward mass cut to ~10 so the shared regularisers act at the same relative strength.
- ed9e0429 07-28 "sit working in sim", docstring rounds 2-5 (one commit):
  - round 2, run sisazwss (= run 1): sat then hopped on its butt at ~3.4 Hz. SIT_Z was the old robot's 0.07;
    hopping farmed height_l1. Fix: measured SIT_Z, seated_stillness, descent cap -10 from step 0 ("crash-sit
    was net-positive at -5").
  - round 3, run 2: sat, then flopped onto its BACK and stayed. Every seated reward was orientation-blind.
    Fix: stillness tilt-gated (full <25 deg, zero >60 deg), upright_linear 1.0 -> 2.5.
  - round 4, run 3: "head-plank - head on floor, feet flat, shaking". "Discovery failure, not preference":
    the final backward rock over the heels never survived exploration, so the plank became the attractor. Fix:
    multiplicative seated_composite, 35 % already-seated resets, head-ground contact penalty.
  - round 5, root cause of runs 1-3: the SIT keyframe (knee +-1.0472, hip_pitch HOME) "is NOT a statically
    stable sit on this robot: held perfectly, it tips to ~88 deg within 1 s ... training converged to the
    nearest STABLE state instead - hop (run 1), back-flop (run 2), head-plank (run 3)". Fix: knee x hip_pitch
    stability sweep with noisy resets -> knee +-1.35, hip_pitch HOME -+0.05, ankle 0, settles at 3-5 deg tilt,
    95-100 % robust, SIT_Z 0.060. "If the robot or keyframe changes, RE-RUN THE SWEEP - verify tilt, not z."
  - pushes: "pushes at iter 500 made the policy unlearn sitting and converge to 'just stand doing nothing'"
    -> delayed ramp from iter 1000.

### 3. Standup env lessons reused for the rise (microduck_standup_env_cfg.py, 03-05 .. 08-25)
Quoted in the sitstand cfg: destination-only rewards have zero gradient at zero motion, "without this the
standup env parked seated" (-> rise_bootstrap); low height L1 let it stay seated under a stand command
(-> L1 6.0); any motion tax during discovery makes attempts net-negative (-> rise-speed cap by curriculum only);
standup cfg :320 "L1 bumped 10 -> 30: previous run plateaued sitting still".

### 4. Rebuilt sitstand `microduck_sitstand_env_cfg.py`, 2026-08-12 (the sitstand61 recipe)
- 383769b1 08-12 11:08 rebuild from scratch: posture flag in vx slot, posture-conditioned single-target
  rewards (legs to SIT keyframe or HOME, trunk z to 0.060 or 0.115), full-collision model, NO head-ground
  penalty and NO fall termination ("using the head as a third support point during transitions is explicitly
  allowed"), 50/50 seated/standing resets, descent cap, |a_z|.
- d1894005 08-12 12:03 "sit stand env slower": POSTURE_RAMP_S = 2.0 slewed target. Why: "run-1 failure:
  near-instant transitions ... crashing won ~7x" against the speed caps.
- 17a1a629 08-12 14:27 sign fix: run 7ev90yd9 had negative weights on self-negating penalties, "the double
  negative made them REWARDS for violence ... trained a butt-hopping, crash-sitting policy".
- a9f2b15e 08-12 15:33 (= c832147, the jngaedcs code): (a) head factor in posture_composite: "the first
  sign-fixed run rested with the head DANGLING to the floor (trunk/legs/z all on target -> full composite ...
  the hanging head adds passive stability)"; (b) rise-speed cap 750/1250 -> 1500/2500: "the first sign-fixed
  run stalled in a head-down forward fold - a half-finished rise". Next run jngaedcs@1250 was deployed.
- 4d34d845 08-25 rename only (velocity2 -> velocity).
- 77ffadf4 10-01 seated fall-back hardening (real robot tipped backward on abrupt head moves while seated,
  neck overload; sim bench on r78hyhck@1250): seated_head_jerk and seated_tip events by curriculum from
  iter 1500, neck_strain_leaned -0.5. Resume run vfhxgrum from jngaedcs@1250, model_2250 validated on the robot.

Recorded runs for sit/stand: sit env runs 1 (sisazwss), 2, 3 failed, then one working run (unnamed); sitstand
run-1 (unnamed, crash), 7ev90yd9 (sign bug), first sign-fixed run (unnamed, head dangling / head-down fold),
jngaedcs (deployed), vfhxgrum (fall-back fix); r78hyhck named only as a bench checkpoint. Six recorded
failed runs before the deployed one, all on 07-27/28 and 08-12; the May work (30 commits) recorded none.

## Body and randomisation in the final recipes

Sitstand (microduck_sitstand_env_cfg.py): trunk CoM +-3 mm ramped to +-15 mm (:65, :829-841), head CoM +-3 ->
+-10 mm (:66, :843-854), trunk mass+inertia x0.95-1.05 via pseudo_inertia (:67, :765-776), friction and
armature x0.9-1.1, encoder bias +-0.015 rad, IMU misalignment 6 deg, foot friction 0.7-1.3 (:643); resets 50 %
standing z 0.11-0.12 / 50 % seated keyframe with 0.10 rad joint noise, tilt <= 8 deg, z 0.06-0.075 (:653-669);
pushes +-0.3 m/s every 3-6 s, zero until iter 1000, full at 2500 (:681-694, :860-873); no payload.
Ground pick (microduck_ground_pick_env_cfg.py): same DR set, trunk CoM ramped to +-20 mm (:636-649), head CoM
to +-10 mm (:651-662), mass x0.95-1.05 (:560-572); standing reset z 0.12-0.13 (:498); pushes +-0.15 m/s every
3-6 s from step 0 (:62, :500-516); mouth payload 10-40 g on the rise (:280-294, :489-495).
Neither task randomises total mass beyond the trunk's +-5 %, or adds a back payload.

## General method and reference motion

AGENTS.md (apirrone 2026-08-25 as CLAUDE.md 84930732, Andrew Ginns 08-27 51fa71dc, last 454ddb91 10-05) is
their written method: pick the closest template; verify the target pose is a stable equilibrium in sim
(check TILT) and measure target heights on the current model before training; single fixed target, "NOT
keyframe/waypoint trajectories (the policy camps at waypoints)"; slewed targets instead of jackpots; delay
taxes and pushes until the skill exists; reverse-curriculum spawns; "expect 2-5 iterations of reward-hacking
whack-a-mole". No task uses a reference motion or tracking reward: `mjlab.tasks.tracking` MotionCommandCfg
appears only in src/mjlab_microduck/export.py (export support); no task cfg defines a "motion" command.
