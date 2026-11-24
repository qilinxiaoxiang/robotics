# K1 against Pollen's own sit and bend training (read 2026-11-24)

Bottom line. The deployed sitstand61 is a from-scratch run stopped at 1250 iterations, so the sit-s1 and sit-s2 arms follow it closely. The official resume to 2250 comes after that run, and our robot never carried its result. The bend has no official baseline running. Nobody recorded how groundpick61 was trained. The only official-recipe bend arm (bend-p1) is held because it failed the reward audit. The bend arm that is running (bend4-s1b) uses a recipe built to fine-tune groundpick61, trained here from scratch instead.

Paths below are relative to `microduck-sim/microduck_rl/` (the team repo) unless they start with `extensions/` or `guide/`; those are relative to `microduck-sim/`. "Inference" marks anything not read directly from a source.

## 1. Official sit and stand (sitstand61)

Lineage
- What the robot carries. `sitstand61.onnx` has md5 `ae90646737b52e2c405ad5bf99882fb2` (runtime-overlay/models). The simulator's `BEST_alpha_sitstand.onnx` has the same md5. `docs/sitstand_policy.md` line 18 names that md5 as `jngaedcs` `model_1250.pt`: "the previously deployed `alpha_sitstand.onnx` ... identical md5 `ae90646…`, exact weight match". sitstand61 is therefore the stage 1 policy.
- Stage 1, run `jngaedcs`, from scratch (`docs/sitstand_policy.md` lines 12 to 26). It used code commit `c832147` ("better sit stand", 2026-08-12) on an RTX 4090 with the command `uv run train Mjlab-SitStand-Flat-MicroDuck --env.scene.num-envs 4096 --agent.max-iterations 10000`. The checkpoint used is `model_1250.pt`. The doc lists a known defect at lines 24 to 26: "an abrupt head move while seated tips the robot backward; it stays leaned ~30° ... the neck servo overloads".
- Stage 2, run `vfhxgrum`, a resume of the same task (lines 28 to 51). It used commit `77ffadf` ("fix sitstand fall back"). It started from `jngaedcs` @ `model_1250.pt` with `--agent.resume True --agent.max_iterations 2250` and kept the iteration counter. The checkpoint used is `model_2250.pt`; the run was killed at 2761. Line 49 explains the flag: "`--agent.max_iterations` counts iterations **added** to the loaded one". Lines 45 to 51 explain why this was a resume and not a warm start: same task, so "every existing curriculum ... continues exactly where the base run left it at 1250"; "`MICRODUCK_WARM_START=1` would instead restart every curriculum at stage 0 under a policy trained past it — only for cross-task seeding". This was validated on the real robot on 2026-10-01 (line 9).
- Chain summary. One from-scratch run plus one same-task resume. Neither step used a warm start, another task's checkpoint or MICRODUCK_WARM_START. sitstand61 is only the first link.
- Code drift. Between `c8321477` and `77ffadf4` the sit cfg gained only the fall-back hardening (git diff). From `77ffadf4` to HEAD it has no functional change. One consequence: `neck_strain_leaned` (weight -0.5) is now active from step 0, and stage 1 trained without it.

Recipe (`src/mjlab_microduck/tasks/microduck_sitstand_env_cfg.py`)
- Task and factory. The task is `Mjlab-SitStand-Flat-MicroDuck` (`tasks/__init__.py` lines 131 to 136) and the factory is `make_microduck_sitstand_env_cfg` (line 195). It builds on mjlab's `make_velocity_env_cfg()` (line 232) with `MICRODUCK_STANDUP_ROBOT_CFG`, a full-collision model (line 236). The action scale is 1.0 (line 245).
- Command (lines 603 to 618). A posture flag in twist vx: 1 means sit, 0 means stand. Each resample sits with probability 0.5 (line 90), with a dwell of 3.5 to 6.5 s (line 87). The command slews an internal target over 2.0 s (line 137), and the observation stays binary. Head pose is commanded in both postures (lines 575 to 583) and resampled at `HEAD_POSE_CMD_RESAMPLE_S`. The body slot is zero-padded (lines 588 to 594).
- Targets. The SIT keyframe has knee ±1.35, hip pitch ∓0.4079, ankle and hip roll 0 (lines 101 to 111). Target heights are STAND_Z 0.115 and SIT_Z 0.060 (lines 118 to 119). Both were "MEASURED in sim, never carried across robot or keyframe changes" on Pollen's body.
- Reward terms and weights.
  - Pose: posture_pose_legs 4.0 (std 0.5), head_pose_tracking 0.75, posture_pose_l1 1.0.
  - Height: posture_height 1.0 (std 0.04), posture_height_sharp 1.0 (std 0.015), posture_height_l1 6.0, rise_bootstrap 0.75.
  - Gentleness (positive weights on self-negating functions): descent_speed 10 (cap 0.05 m/s), rise_speed 0 (cap 0.08 m/s), gentle_motion 0.05.
  - Upright and rest: upright_linear 2.5, upright_while_tall 1.5, posture_stillness 2.0, posture_composite 3.0.
  - Regularisers: action_rate_l2 -0.1, joint_torque_rate_l2 0, body_ang_vel -0.05, angular_momentum -0.02, neck_strain_leaned -0.5, self_collisions -1.0. soft_landing and upright are removed.
  - Source: lines 269 to 500.
- Spawn (lines 646 to 669). 50 % standing (z 0.11 to 0.12) and 50 % already seated (SIT keyframe, joint noise 0.10 rad, tilt up to 8 deg, z 0.06 to 0.075). The flag is drawn independently, so all four cases train: sit, rise, hold stand, hold sit. There is no reverse curriculum beyond the seated spawn.
- Terminations (lines 623 to 628). fell_over is removed and only nan_state remains, so every episode runs the full 12 s (600 steps, line 83).
- Domain randomisation (lines 53 to 79 and 716 to 788).
  - Centre of mass: trunk ±3 mm, ramped to ±15 mm; head ±3 mm, ramped to ±10 mm.
  - Mass: `dr.pseudo_inertia` on trunk_base only, 0.95 to 1.05, at startup.
  - Actuators: armature 0.9 to 1.1, BAM friction scale 0.9 to 1.1, no kp or kd randomisation.
  - Sensing and contact: encoder bias ±0.015 rad, IMU misalignment 6 deg, foot friction 0.7 to 1.3.
  - Pushes: ±0.3 at 3 to 6 s intervals, introduced late.
  - Observation noise and delay: gyro ±0.03, gravity ±0.01, joint position ±0.001, joint velocity ±0.25; IMU lag 0 to 1 tick, joint velocity 1 tick (lines 526 to 537).
  - Solver: nconmax 200, iterations 30/50 (lines 677 to 679).
- Curricula, in iterations (step / 24, lines 813 to 970).
  - Head range: ±0.05 at 0, ±0.17 at 500, ±0.39 at 1000, ±0.72 at 1500, ±1.10 at 2000.
  - Trunk centre of mass: 3 mm at 0, 5 mm at 500, 10 mm at 1000, 15 mm at 1500. Head centre of mass: 3, 5 and 10 mm at 0, 500 and 1000.
  - Pushes: 0 until 1000, then 0.05 at 1000, 0.10 at 1500, 0.20 at 2000, 0.30 at 2500.
  - action_rate: -0.1, then -0.2 at 500, -0.4 at 750, -0.6 at 1000, -0.8 at 1250, -1.0 at 1500.
  - descent_speed: 10, then 20 at 500. rise_speed: 0, then 5 at 1500, 10 at 2500.
  - seated_head_jerk probability: 0, then 0.2 at 1500, 0.4 at 2000.
  - seated_tip kick: 0, then (1.0, 2.5) at 1500, (1.5, 3.25) at 2000, (2.0, 4.0) at 2500 rad/s.
  - joint_torque_rate: 0, then -5e-4 at 750, -1e-3 at 1250.
- Effect on stage 1. A run stopped at 1250, like stage 1, never sees the rise cap, the seated jerks, the tip kicks or pushes above 0.05. The policy chosen in stage 2 (model_2250) saw jerk probability 0.4 and tips of (1.5, 3.25). It never reached the (2.0, 4.0) stage (`docs/sitstand_policy.md` lines 66 to 68).
- Runner (lines 977 to 1014). Network 512-256-128 ELU with observation normalisation. Initial std 1.0, scalar. lr 1e-3 with an adaptive schedule, desired KL 0.01, entropy 0.01, clip 0.2, 5 epochs, 4 minibatches. 24 steps per env, save every 250, `max_iterations` 15000 (the cfg default). Stage 1 ran with 10000 and was used at 1250. No symmetry.

## 2. Official bend to the floor (groundpick61)

Lineage
- What the robot carries. `groundpick61.onnx` has md5 `9852e1c75ca03d3cba52cf074d1603da`, the same file as the simulator's `alpha_ground_pick.onnx`. That file was added in microduck-simulator `d202596` on 2026-08-21 (git log). `cmu/whole/runtime-overlay/source-lock.json` lines 28 to 32 record it as "Pollen alpha_ground_pick". Its ONNX metadata has `run_path = None` and `command_names = twist`, with no head_pose.
- What is not recorded. The repo has no ground-pick policy doc, and no file names the wandb run, the iteration count or any warm start for groundpick61. The only training command in the repo is `uv run train Mjlab-GroundPick-Flat-MicroDuck --env.scene.num-envs 4096 --agent.max_iterations 20000` (`docs/superpowers/specs/2026-07-24-ground-pick-pose-following-design.md` line 148). The runner cfg default is also 20000 (`microduck_ground_pick_env_cfg.py` line 705). Nothing in the cfg, the specs or `MICRODUCK_WARM_START` points to seeding from another task.
- Inference: a from-scratch run of the 2026-07-28 cfg. The reasons:
  - drenayaz's tuning series ran 2026-07-24 to 07-28, about 20 commits ending at `9b96bf10`, "mouth payload".
  - Later commits only translate (`8859a1a5`) or revert (`c690e559`).
  - The ONNX command layout matches this cfg.
- Iterations for groundpick61. Unknown. AGENTS.md line 232 gives the general budget: "simple episodic tricks ≈ 1000 iters at 4096 envs; gaits and curriculum-heavy recovery need 4000–6000".

Recipe (`src/mjlab_microduck/tasks/microduck_ground_pick_env_cfg.py`)
- Task and factory. The task is `Mjlab-GroundPick-Flat-MicroDuck` (`tasks/__init__.py` lines 150 to 153) and the factory is `make_microduck_ground_pick_env_cfg` (line 114). It builds on `make_velocity_env_cfg()` with `MICRODUCK_GROUND_PICK_ROBOT_CFG` (lines 155 to 157).
- Command (lines 459 to 467, 108 to 111). The phase goes in the twist slot as [cos 2πφ, sin 2πφ, 0], with a period of 4 s, randomised per env on reset. Segments: descent 0 to 0.375, low hold 0.375 to 0.425 (0.2 s), rise to 0.80, rest to 1. Head and body slots are zero (lines 450 to 456), so groundpick61 never trained with a head command.
- Reward terms and weights (lines 187 to 368).
  - Task: mouth_ground_proximity 3.0 (std 0.10, target 0), mouth_perpendicular 2.0, return pose legs 6.0 (std 0.3), return pose neck 6.0 (std 0.15), return_upright 4.0, upright 0.2.
  - Contact and impacts: feet_grounded 3.0, feet_flat -2.0, head_impact_penalty -2.0, self_collisions -1.0, soft_landing -1e-5.
  - Regularisers: neck_vel_descent -0.1, body_ang_vel -0.05, angular_momentum -0.02, action_rate_l2 -2.0, neck_action_rate -1.0, joint_torques -5e-3.
  - mouth_payload_force has weight 0. It is a hook that applies a 10 to 40 g mouth load during the rise (lines 284 to 294, 491 to 495).
- Spawn. Standing at z 0.12 to 0.13 (line 498). There are no seated or crouched spawns and no reverse curriculum.
- Terminations. nan_state is added (lines 471 to 474). Unlike the sit cfg, the base template's terminations are not deleted.
- Domain randomisation (lines 39 to 64 and 518 to 596). The same set as the sit, with these differences:
  - pushes ±0.15 (line 62);
  - IMU lag 0 to 3 ticks (lines 392 to 397);
  - trunk centre of mass ramped to ±20 mm.
  - Mass is again trunk_base pseudo-inertia 0.95 to 1.05.
- Curricula (lines 622 to 662).
  - action_rate: -0.8, then -1.5 at 250, -2.0 at 500.
  - Trunk centre of mass: 3 mm at 0, 5 at 500, 10 at 1000, 15 at 1500, 20 mm at 2000. Head centre of mass: 3, 5 and 10 mm at 0, 500 and 1000.
  - No push or event curricula.
- Runner (lines 669 to 706). The same PPO settings as the sit (lr 1e-3 adaptive, entropy 0.01, initial std 1.0). Experiment `ground_pick`, `max_iterations` 20000.

## 3. What K1 runs, and every difference from 1 and 2

Shared by every K1 arm (`cmu/finetune/kaggle/skill_worker.py`, `src/mjlab_microduck/tasks/cmu_skill_env_cfg.py`)
- Body. The robot's spec_fn is swapped to `current` (cmu_skill_env_cfg.py lines 129 to 153). Every launch passes `--expect-manifest-sha be3d2984`, which is the 918.00 g weighed body (COMMANDS.md).
- Where 918 g sits. Pollen's stock model is 737.2 g (S1 launcher.config_check; KY controls "Pollen 737 g body"). The official mass randomisation scales only trunk_base by 0.95 to 1.05, so the trained total mass stays inside about ±5 % of 737 g, under about 774 g. 918 g is 24.5 % above Pollen's nominal and far outside the official range. K1 makes 918 g the nominal and keeps the same ±5 % trunk scaling around it.
- Robot conditions (`--conditions robot`, cmu_skill_env_cfg.py lines 111 to 126; `robot_conditions.py` lines 40 to 65). These replace or add to the official sensing:
  - gyro noise K x leg speed, with K from 0.15 to 0.30;
  - servo read drops 4 %;
  - BAM friction 1.0 to 1.5 (official 0.9 to 1.1);
  - joint velocity noise sd 0.5;
  - gravity noise 0.02;
  - joint position one tick old;
  - hidden zero shifts on left and right hip roll, head roll and head yaw;
  - IMU age 0 to 2 ticks. This is wider than the sit's 0 to 1 and narrower than the ground pick's 0 to 3.
- Overrides. Runner bookkeeping only: seed, max_iterations, save_interval, the tensorboard logger and run_name (skill_worker.py lines 115 to 125). Rewards, commands, curricula and PPO settings are Pollen's. bend4 is the exception, below.
- Foot contact. The skill cfgs reject a body variant with a foot-contact layer (cmu_skill_env_cfg.py lines 132 to 134), so every K1 arm trains on the rigid mesh sole.
- Targets not re-measured. STAND_Z, SIT_Z and the SIT keyframe's tilt stability were measured on Pollen's body and were not re-measured on the 918 g body: the contract and skill_audit.py hold no such check. AGENTS.md lines 101 to 108 make this a pre-training step ("A 5 mm-wrong STAND_Z once turned the goal into an impossible target for days").

sit-s1, sit-s2 (`--task sitstand`, from scratch, `--max-iters 1250`, seeds 1 and 2, 4096 envs)
- Matches stage 1 in iterations (1250), in starting from scratch, and in the curriculum timeline from step 0.
- Differs in:
  - the body;
  - robot conditions;
  - neck_strain_leaned active from step 0 (absent in `c832147`);
  - targets not re-measured on our body.
- Planned resume to 2250. The contract's launcher only says "then the resume to 2250 from its model_1250.pt". skill_worker's `learn(num_learning_iterations=args.max_iters)` (line 528) adds iterations, as Pollen's flag does. bw-k1-smoke-b confirmed it: started from model_4 with `--max-iters 3`, it ran iterations 5 to 7 with the step counter restored. To end at 2250, the resume must therefore be `--init-checkpoint .../model_1250.pt --max-iters 1000`. `--max-iters 2250` would end at 3500, past Pollen's checkpoint and into stages the chosen official policy never saw: tips of (2.0, 4.0) rad/s, rise_speed 10 and pushes of 0.3.

sit-w1 (`--init-onnx-actor sitstand61`, `--warmup-iters 100`, `--max-lr 0.0001`, `--max-iters 2250`, warm-counter default `zero`)
- Not the official recipe. Pollen's second step was a full-checkpoint resume: critic, optimiser and std came with the weights, the counter stayed at 1250, and the adaptive lr started at 1e-3.
- What sit-w1 does instead (skill_worker.py lines 17 to 27, 146 to 181, 288 to 291, 504 to 505):
  - loads the actor and normaliser only;
  - starts a new critic;
  - sets the action std to 0.25;
  - sets the counter to 0;
  - caps the lr at 1e-4 after the warm-up.
- The counter. With the counter at 0, the head range drops back to ±0.05 for 500 iterations, pushes stay off until 1000, and action_rate drops back to -0.1. sitstand61 was trained to the 1000-iteration stage (±0.39 head, pushes 0.05, action_rate -0.8). Neither option skill_worker offers reproduces sitstand61's own counter of 30000 (1250 x 24): `zero` gives 0 and `final` gives 60024.
- AGENTS.md lines 213 to 222. For a warm start it asks to "collapse the inherited curricula of the SOURCE task to their final stage ... the loaded policy was trained under those conditions". Here the source stage is the 1250 one.
- Two side effects:
  - The normaliser count is set to 1e9 (line 170). By 2250 iterations about 2.2e8 new samples carry under a fifth of the weight, so the input scaling stays close to Pollen's body statistics. The figure is inference, by the same arithmetic as S2's known_unknowns.
  - Over 2250 iterations from counter 0, the curricula end at the same stages as the official model_2250. The curriculum endpoint matches; the starting state does not.

bend4-s1b (`--task groundpick --bend-recipe bend4`, from scratch, `--max-iters 4000`, seed 1, `--bend-guard observe`, hand-back to bw-s2c-b2)
- Not the official recipe.
- Where bend4 comes from. It was designed as a fine-tune of groundpick61 on the flight-pack body: `extensions/flight-20261110/train/NEXT-PLAN.md` line 113, "bend4 ... from the original groundpick61". The plan file is marked "NOT approved, NOT launched" (line 1). The repo has no record of bend4 being trained from scratch before K1 (inference).
- What bend4 adds to Pollen's reward from step 0 (cmu_skill_env_cfg.py lines 50 to 61, 82 to 99):
  - torque hinge -12 above 0.45 N m;
  - mouth_high_at_hold and mouth_low_at_rest at -240 each;
  - trunk_pitch_off_band -150;
  - knee_near_limit -20;
  - stance_off_at_rest -20;
  - a held crouch at phase 0.33 for 4 s in half the cycles;
  - a hand-back to a frozen walker in a quarter of the cycles.
- Risk from starting with these on (inference). AGENTS.md lines 155 to 157: "any attempt-tax active while a hard skill is being explored makes 'do nothing' win". The audit priced the finished bend4 recipe against Pollen's policy (audit-a: stand -2.47). It did not price the from-scratch discovery path.
- Iterations. 4000, against an unknown official count. The AGENTS.md budget for an episodic trick is about 1000.
- Seeds. One.

bend4-w1 (held; warm start from groundpick61, counter 0, lr cap 1e-4, 4000)
- This is our own recipe on top of a warm start.
- The counter. With the counter at 0, the ground pick's action_rate curriculum (-0.8, then -2.0 by 500) and the centre-of-mass ramp (to ±20 mm at 2000) restart. groundpick61's own counter is unknown.

bend-p1 (held)
- The only arm running Pollen's ground-pick recipe.
- Why it is held. It failed the incentive audit under robot conditions (audit-a, COMMANDS.md lines 85 to 86): squat 1.034 and stand_walker 0.898 of intended, against a gate of 0.8.
- The contract's caveat. In the same note the contract says that Pollen's recipe "fails this gate although it produced groundpick61 on Pollen's body". The gate rejects the recipe that made the deployed bend.

## 4. Lessons from S1 and S2 (line W), and whether K1 applies them

- Train on the weighed body. S1 trained on 1034.76 g; the robot weighed 918 g (S2 robot_mass_weighed_20261123). K1 applies this: every run carries `--expect-manifest-sha be3d2984`, and run_record.json "body" records the built mass.
- Measured noise from the first run.
  - S1 kept the official ranges (S1 ranges_decision). Its outcome_20261123 says: "gyro noise alone makes S1 jitter and fall". Both seeds made 10.3 to 11.5 action jumps per s on the robot, against walk61's 2.33.
  - K1 applies this with `--conditions robot` on every arm, and the incentive audit was rerun under robot conditions (audit-a).
  - Gap. The gyro leg-speed factor was measured in walking (robot_conditions.py lines 45 to 50). Its size during a sit or a bend has not been measured.
- Iterations needed from scratch.
  - S1 already walked in training at iteration 1000: 0.17 to 0.18 m/s, 19 s episodes (S1 control_arm_result, current_arm_result). It ran to 4000, about 5.3 h a run on Kaggle.
  - S2 added 1000 continuation iterations.
  - K1's 1250 for the sit equals Pollen's stage 1. The 4000 for the bend has no official anchor.
- Seed spread. The two S1 seeds differed in kind on the robot. Seed 1 drove right_hip_yaw to about 3.9 rad at zero command and fell after every release; seed 2 did not (S1 robot_trial_20261123, robot_trial_seed2_20261123). K1 applies this for the sit (two seeds). It does not for the bend: bend4-s1b is one seed, and the second bend arm is held.
- Training numbers did not predict the robot.
  - S1 passed its training kill line and its nominal sim screen, then failed on the robot.
  - S2 says "9 of 9 forward 'walks' or 'passes' calls were refuted on the robot" (S2 known_unknowns).
  - K1 applies this: its read points are training-side only, and the robot decides (K1 read_points_20261124; KY killed).
- Screen with the runtime's guards on.
  - S1 seed 1's zero-command habit appeared in the sim only with `--wired-guards` on: "Every earlier sim run had the stop off, which is why the sim said S1 stands" (S1 robot_trial_20261123).
  - K1 does not apply this. No K1 read runs a checkpoint through the brain's guards, which include the 3 rad action stop, the 30 deg tilt stop and the sit rise gate (`RISE_UPRIGHT_DEG = 12.0`, `guide/firmware/mac/walk_brain.py` line 179).
  - KY's sit note already ties one robot sit failure to that rise gate. On this body, balanced standing needs 8.5 deg of forward lean (line K feasibility.statement_20261124), close to the 12 deg gate (inference).
- Release and hand-over falls.
  - S1 falls came after the walk key was released. S2 linked 2 release falls to control-loop gaps over 100 ms (S2 loop_gap_finding_20261124).
  - K1 applies this partly. bend4 trains a hand-back to frozen bw-s2c-b2. The sit has no hand-back to the walker, and no arm trains the loop gaps: robot conditions model 4 % read drops, not 200 ms stalls.
- Foot contact.
  - The tip test found the model's centre of mass fore and aft within about 2 mm of the robot's. It also found "the real foot gives the centre of mass about 22 mm of fore-aft travel; a rigid model sole would give about 40 mm", and "the gap is the foot contact, not the mass" (S2 com_tip_test_20261123; the S2 decision was to use no centre-of-mass offset).
  - K1 does not apply this, because the skill cfgs cannot take a foot-contact layer. Sit and bend both depend on a forward lean over that support, so a sim policy can learn leans the real foot cannot hold (inference).
- Re-measure targets on the new body. This is an AGENTS rule (lines 101 to 108), and S2 also checked the stand statics on the 918 g body (S2 com_stand_statics_20261123). K1 does not apply it: STAND_Z, SIT_Z and the SIT keyframe's tilt were not re-measured on 918 g.
- Continuation adapts slowly. S2 known_unknowns: with 3.9e8 normaliser samples, new data weighs about 20 % by the end, the action std starts at 0.18 and the lr is 1.7e-4. K1's warm arms add the same limits: normaliser count 1e9, std 0.25 and an lr cap of 1e-4.
- Commands as the robot sends them. S2 added `--press-speed-share 0.5` so that training matched the robot's 0.25 m/s press. For the skills, the matching fact is how the brain drives each policy (see 5). K1 applies this for the bend4 held crouch only.

## 5. S3 elements that could carry over to sit and bend

- Starts from a quiet stand (S3 `--settled-start-share`).
  - Sit: the 3.5 to 6.5 s dwell and the 50 % standing spawn already give starts from rest. The standing spawn is HOME joints at z 0.11 to 0.12, not the walker's stand posture the robot hands over from.
  - Bend: Pollen's phase is randomised per env and cycles continuously. bend4 adds the hand-back rest.
  - Partial in both.
- Commands through the deployed path (S3 `--press-path deployed`).
  - Sit: the brain holds flag 0 for 0.8 s (`SIT_PREP_S`), then writes 1. It stands back up only through the rise gate: knees under 0.6, a quiet pitch rate and tilt under 12 deg (`walk_brain.py` lines 55 to 60 and 163 to 185). The sit env writes a binary flag directly and has no gate.
  - Bend: the brain slews the phase at 1/GP_PERIOD per s (lines 1062 to 1064) and can hold it. Only bend4's held crouch at 0.33 models the hold.
  - Neither skill has S3's pre-launch check that replays a logged robot command through the training path tick by tick.
- Phone head poses (S3 `--phone-head-share`).
  - Sit: head commands train in both postures. A run stopped at 1250 only reaches the ±0.39 stage. sitstand_policy.md lines 100 to 104 note the gamepad commands far beyond the trained range.
  - Bend: groundpick61 and both bend recipes have no head command at all.
- The receiving walker. S3 trains on b2 as the parent. bend4 hands back to frozen b2, and the sit does not. If the walker changes, the bend hand-back must be rechecked (K1 pass.conditions_20261124).

## 6. Verdict per run

- sit-s1 (live). Matches stage 1 in route and iterations (sitstand61 = jngaedcs@1250). It differs in body, robot conditions, neck_strain_leaned from step 0, and targets not re-measured. It can return a lesson at 1250.
- sit-s2 (live). The same as sit-s1, with seed 2.
- Sit resumes to 2250 (held). These match stage 2 only if they load the full model_1250.pt and run `--max-iters 1000`. With `--max-iters 2250` they end at 3500, in curriculum stages the official checkpoint never saw. This is the one setting that could quietly break the comparison.
- sit-w1 (live). Not the official recipe. Pollen resumed a full checkpoint at counter 1250. sit-w1 restarts the curricula at 0 with a new critic, std 0.25 and an lr capped at 1e-4. Most important mismatch: counter 0 against 1250, which spends the first 1000 iterations in easier conditions than sitstand61 was trained in.
- bend4-s1b (live). Not the official recipe. A fine-tune recipe for groundpick61, run from scratch with -240 and -150 penalties from step 0, on one seed. Most important mismatch: there is no official bend baseline beside it. A death here cannot tell "this body cannot learn the bend from scratch" apart from "bend4's penalties block discovery".
- bend4-w1 (held). Not the official recipe: our recipe on a warm start with counter 0. The ground-pick curricula restart (action_rate -0.8, then -2.0 by 500; trunk centre of mass to ±20 mm). groundpick61's own counter is unknown.
- bend-p1 (held). This would be the official recipe, at 4000 iterations against an unknown official count. It is held by an audit gate that Pollen's own recipe fails although that recipe produced groundpick61. While it is held, no K1 run tests Pollen's bend recipe on our body.
