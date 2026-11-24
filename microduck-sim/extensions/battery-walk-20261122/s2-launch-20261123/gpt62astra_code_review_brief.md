# Read-only code review before a training launch tonight (answer in at most 60 lines, plain prose plus file:line evidence)

You are reviewing, not editing. Do not run training. You may read files and run short read-only commands.

## Context
MicroDuck (small biped). Tonight we fine-tune a walking policy for 1000 PPO iterations on Kaggle, two arms:
arm A = control, arm B = arm A plus "heading hold in training": on forward zero-turn environments the yaw-rate command
is produced every control tick by the same law the robot's brain uses on a straight walk (PI + trim, anti-windup,
clamp 1.0, heading read 0 to 2 ticks old), so the policy trains inside the loop it will run in.
Arm B flags: --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35
Both arms: --model current --conditions robot --press-speed-share 0.5, continuing checkpoint
cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.pt.

## A bug found and fixed one hour ago (verify the fix)
A CPU smoke showed 77 % of heading-hold ticks at the clamp. Cause: mjlab's ManagerBasedRlEnv._reset_idx calls
command_manager.reset (which resamples) BEFORE sim.forward(); robot.data.heading_w reads data.xquat, so at an episode
reset the hold target and the heading history were taken from the ended episode's heading while the reset event had
written a new random yaw. Fix: HeadingHoldVelocityCommand.reset() marks the envs, and _update_command (called after
forward()) re-anchors target and history. Test: tests/test_heading_hold.py::test_target_is_the_new_heading_after_an_episode_reset.

## Files (repo root /Users/xiangzheng/code/robotics/microduck-sim)
- microduck_rl/src/mjlab_microduck/heading_hold.py  (the command term; all of it)
- microduck_rl/tests/test_heading_hold.py
- microduck_rl/cmu/finetune/kaggle/scratch_worker.py  (flags, make_env_cfg, metrics line with tick_stats)
- microduck_rl/src/mjlab_microduck/tasks/mdp/ (VelocityCommandCommandOnly, the parent class) and
  microduck_rl/src/mjlab_microduck/tasks/microduck_velocity_env_cfg.py (commands, rewards that read the command, curriculum)
- microduck_rl/.venv/lib/python3.12/site-packages/mjlab/envs/manager_based_rl_env.py (step and reset order),
  .../mjlab/tasks/velocity/mdp/velocity_command.py (parent sampling), .../mjlab/managers/command_manager.py
- guide/firmware/mac/walk_brain.py lines 1090-1145 (the robot's straight-walk law: the reference)
- extensions/battery-walk-20261122/s2-launch-20261123/COMMANDS.md (the exact launch commands)

## Questions, in order of importance
1. Is the reset fix correct and complete? Name any other path where the term reads a stale or wrong heading, or where
   state (integral, age, trim, history, is_heading_hold_env, is_press_speed_env) survives a reset or resample it should not.
2. Other bugs of the same family: anything in heading_hold.py or its use in scratch_worker.py that makes the command the
   policy sees, or the reward that tracks it, differ from what the docstring says. In particular: does the parent's
   _update_command or any curriculum/standing/turn-in-place logic overwrite or fight wz on hold envs; does the velocity
   tracking reward use the per-tick wz (it should); is the sign convention the brain's (positive error => positive wz
   turns the robot toward the target)?
3. Remaining differences from walk_brain.py that could matter for a 1000-iteration fine-tune (list at most 3, ranked,
   each with whether it should block tonight's launch).
4. Is arm B vs arm A still a one-change comparison in the code path (same random draws aside)? Anything unfair?
5. For the Kaggle smoke (64 envs, 6 iterations, actor from the checkpoint): which values of the metrics hold_share,
   hold_clamp_share, hold_abs_wz, hold_sd_wz should block the launch, and why those numbers. On the robot this policy
   had the turn input at the clamp on 18 to 22 % of straight-walk ticks.

End with one line: LAUNCH or BLOCK, and if BLOCK the single change required.
