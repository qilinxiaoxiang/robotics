# rcn030 extension stage: port digest (read only, 2026-11-24)
Source: microduck_rl `origin/pick-and-rise` 4f3e695f; paths are that branch unless marked. "Inference" = not stated in the files.

1. **Training run.** `cmu/step/queues/round7.sh` 16-33, job `rcn_l30:RCSNR13:0.30`, no warm start: `uv run --no-sync train Mjlab-WalkStep-RCSNR13-FromWalk61-MicroDuck-CMU-Current --env.scene.num-envs 2048 --agent.max_iterations 1500 --agent.actor.cap 0.30 --agent.actor.l1 0.3 --agent.actor.base-trim-deg 6 --agent.experiment-name walk_step_r7 --agent.run-name rcn_l30 --agent.logger tensorboard`.
   - **Where:** Michael's own Linux machine, local GPU (line 7 `/home/linok/Downloads/microduck_rl-dock`), 4 jobs at once (line 8). The GPU type is not recorded.
   - **Wall time and cost:** not found for round 7 (searched round7.sh, RESULTS.md, EXPERIMENT-rcn030.md, RUNBOOK.md). There was no cloud bill. For scale, round 4's 14 runs took 20:15 to 00:48 (RESULTS.md 130).
   - **.pt checkpoint:** it sits only on his machine at `logs/rsl_rl/walk_step_r7/<stamp>_rcn_l30/model_1499.pt` (round7.sh 35-36). It is not in any remote branch (all scanned), not on the MacBook, and not in the Mac mini repo mirrors. The logger was tensorboard, so there is no wandb copy. We have only `cmu/step/models/round7/rcn_l30_1499.onnx` (= `models/rcn030_w918.onnx`). The ONNX holds the correction MLP weights (`step_check.py` 43-45 reads `mlp.*`). It does not hold the critic, the optimiser or the log std, so we must ask Michael for the .pt or warm-start the actor alone.
2. **Command sampling.** `StepBurstCommand`, `src/.../tasks/mdp.py` 8381-8498; constants are in `cmu_walk_step_env_cfg.py` 43-52 and 84-87.
   - **How a pulse is drawn:** each episode starts with a rest of FIRST_REST_S 0.8-2.0 s. IDLE_PROB 0.2 of episodes only stand (mdp 8427). Each pulse has vx BURST_VX 0.24-0.26, vy ±0.01 and wz BURST_WZ ±0.3, with STRAIGHT_PROB 0.3 of pulses at wz=0 (mdp 8449-8451). Pulses last PULSE_S 0.2-1.0 s. LONG_PROB 0.15 of pulses are LONG_PULSE_S 1.5-5.0 s at LONG_VX 0.18-0.32 (mdp 8452-8456). Every pulse is followed by REST_S 1.5-4.0 s of zero (mdp 8444).
   - **Why there is no backward walking:** every vx range is positive, so backward is excluded by the range values alone. No sign is ever drawn (mdp 8451, 8456).
   - **Backward bursts:** need a new BACK_VX (-0.4, -0.1) and a back-share option in the cfg and in mdp 8451/8456.
   - **5-15 s walks:** change LONG_PULSE_S (line 87), and LONG_PROB (line 86) if wanted.
   - **At least 5 s of zero after a walk:** REST_S is drawn the same way for every pulse, so this needs a rest that depends on pulse length (mdp 8441-8444).
   - **Turns up to 0.5:** change BURST_WZ (line 46). Turning in place also needs a vx=0 option, because every pulse draws vx from the burst range today.
   - **Episode length:** about 20 s. This is mjlab's default (`velocity_env_cfg.py` 452 in our venv), and neither the step cfg nor the velocity cfg sets `episode_length_s` (inference from grep). A 15 s walk plus 5 s rest plus the first rest is over 20 s, so `cfg.episode_length_s` needs about 25-30 s.
3. **Burst rewards** (mdp 8461-8470 and 8501-8529; weights in cfg 55-64 and 157-173).
   - **They assume forward and short.** The reference point always moves +REF_SPEED 0.10 m/s along the reference heading while a pulse is on. Its speed ignores the sign and size of vx, and it moves even when vx=0 (mdp 8463).
   - **What breaks:** a backward burst or a turn in place gets a reference that runs forward. On a 15 s walk the reference runs 1.5 m ahead unless the robot walks at exactly 0.10 m/s. `step_position` (std 2.5 cm) then decays to 0, `step_position_l1` sits at its 0.15 m cap, and only progress carries a signal.
   - **step_burst_progress** is speed along the reference heading divided by 0.10, clipped to ±1 (mdp 8517-8521).
   - **The fix:** reference velocity = ref_speed × (pulse vx, vy direction), scaled or signed by the command, and zero for vx=0.
   - **What scores coming to rest:**
     - `step_settled_speed` (-8 per m/s of trunk planar speed, from 1.0 s after the pulse ends, capped at 0.2; mdp 8524-8529);
     - position and heading held at the frozen reference;
     - the inherited `pose` term with its standing std at zero command;
     - action_rate, action_acc (-0.3) and leg_step_over (-10).
   - **Gap in that list:** none of these sees stepping in place while the trunk stays still. That is the evening fall pattern. A swing or air-time cost at zero command would cover it (inference).
4. **Standing still vs walking backward** under a backward pulse, as the code is written:
   - **Progress:** standing earns 0, backward walking earns -1 × 8 (mdp 8521).
   - **Position:** standing falls behind the forward reference by 0.10·t. Walking backward at 0.10 m/s falls behind by 0.20·t (mdp 8463, 8504-8509), so it scores worse on both position terms.
   - **air_time (+3):** it is gated on |command| > 0.01 (`microduck_velocity_env_cfg.py` 333-336), so it pays stepping in either direction. It is the only term favouring backward steps over standing.
   - **Verdict:** forward walking scores best, standing second, backward walking last. This matches the robot freezing at -0.2. The rewards must be changed before any backward data is added.
   - **What needs a run:** whether air_time outweighs the position and progress terms in practice, and whether walk61 plus a 0.30 rad cap can step backward at all.
5. **Exam tools.** Michael's three tools all run through the real brain code (`brain_sim_check.py` + `walk_brain`), but on fixed vx 0.25 schedules only:
   - `runtime_check.py` patches `Brain.tick` with walk_wired's CMD_ALPHA (lines 45-64). It runs stand, then vx 0.25 for T s at 4 s, then 3.5 s of zero, over 10 cases (lines 33-35, 68-71).
   - `diag_suite.py` runs the deploy gate's sim_suite 10 s cases through `bsc_pose.py` (lines 39-47).
   - `noise_eval.py` runs vx 0.25 for 0.6 / 1.0 / 1.3 / 8 s (lines 27-38).
   - **Log replay already exists** in `cmu/mac/brain_sim_check.py`:
     - `--cmd-replay` (branch 2038, main 1920) replays logged control-file commands at their logged times with CMD_ALPHA (branch 1450-1457, 1509-1514).
     - `cmu/mac/scorecard-20261109/scorecard.py` `replay_of` (92-102) builds that JSON from the log rows' `cmd` field and runs it with `--walk-s 0` (139).
     - Tonight's logs carry `cmd` on every row (for example `{"mode":"walk","vx":-0.4,...,"for_s":1.5}`).
   - So the falls can be replayed now with rcn030 in both slots, with no code change. Caveat: `for_s` is dropped on the assumption that the log records the expiry as a new cmd (line 1456). Check that before trusting it.
   - **Smallest change for a seeded sweep:** a `--cmd-replay FILE` flag in `runtime_check.one`. It would pass `--cmd-replay FILE --walk-s 0 --until T` in place of `--vx 0.25 --walk-s T` and skip its own tick patch (line 64) to avoid low-passing the command twice. About 10 lines.
6. **Port to main** (main 4 commits ahead of the branch, branch 106 ahead; merge base 5aa4226e).
   - **New files, not on main:** `cmu_walk_step_env_cfg.py`, `residual_model.py`, `servo_noise.py`, and `cmu_ball_dock_env_cfg.py` (needed only for WALK_ONNX; it drags in the dock chain, so redefining the constant is simpler). Also `cmu/step/*` (runtime_check, diag_suite, noise_eval, bsc_pose, step_check).
   - **Additions to existing files:** in mdp.py, `StepBurstCommand`, `StepLookHeadCommand`, `DroppedReadJointPositionAction`, the 5 `step_*` rewards, `action_acc_l2` and `leg_action_step_over_l2` (none of these are on main). In `__init__.py` 804-856, `WalkStepResidualRunner` and the registrations. In brain_sim_check, the `--servo-noise` change.
   - **Conflicts:** `git merge-tree origin/main origin/pick-and-rise` conflicts in kaggle_job.py, brain_sim_check.py, tasks/__init__.py and mdp.py. walk_wired.py auto-merges.
   - **Launchers:** `scratch_worker.py` builds a plain MLP, so it cannot load a residual actor (inference). `aws_train.py --cmd ... --repo DIR` (lines 1022-1023) can run `uv run train <task> ...` in a packed worktree, so a port branch plus `--cmd` is the shortest route.
