# Round 15: how the walking reward should see stuttering turns and quick short steps (read-only; run nothing)

Context. MicroDuck biped, 918 g, training code = Pollen's microduck_rl on mjlab (repo root
/Users/xiangzheng/code/robotics/microduck-sim). The owner's complaints about our walking policies against Pollen's
walk61: turns stutter (turn, stall, turn), steps are quick and short-looking, feet toe out. He asked: "碎步和转弯顿挫
为什么没有奖励呢？它不是已经覆盖在指令遵循里面了。顿挫算指令遵循了，还是没遵循？如果算遵循了，我们是不是能调整一下
计算方式？" (why is there no reward for short steps and stuttering turns; is it not covered by command following; does
a stutter count as following; if it does, can the calculation be changed).

Facts, each with its source:
- Turn tracking as trained: per tick exp(-((cmd_wz - wz)^2 + wx^2 + wy^2) / 0.5), weight 2.0, on the body's
  instantaneous angular velocity (`microduck_rl/.venv/lib/python3.12/site-packages/mjlab/tasks/velocity/mdp/rewards.py`
  track_angular_velocity; `microduck_rl/src/mjlab_microduck/tasks/microduck_velocity_env_cfg.py` 342 to 345). Linear
  tracking: exp(-(xy error^2 + vz^2) / 0.1), weight 2.0. No phase clock, no reference motion, no step-frequency term.
  Air time: weight 3.0, pays each tick a foot's elapsed air time is inside (0.125, 0.300) s.
- The same term evaluated on the robot's logged gyro during turn-in-place presses at 0.5 rad/s
  (`extensions/battery-walk-20261122/walk-measures-20261124/turn_reward.txt`, script `turn_reward.py`):
  per tick as trained, walk61 earns 0.28 to 0.32 and our five policies 0.23 to 0.32: no separation. Mean squared
  roll and pitch rates are 0.76 to 1.16 (rad/s)^2 and the yaw error 0.47 to 0.97, against the 0.25 a full stop costs.
  With the three rates averaged over one gait cycle (0.44 to 0.55 s) before the exponential and yaw only, width 0.1:
  walk61 0.72 to 0.77, ours 0.45 to 0.64. Cycle-mean yaw squared error: walk61 0.045 to 0.055, ours 0.068 to 0.208.
  Data: walk61 91 s over 28 presses, ours 10 to 32 s each.
- Cadence on the robot (`walk-measures-20261124/walk_measures.txt`): walk61 1.8 swings per second per foot, swing 288
  to 292 ms; ours 2.0 to 2.3 and 230 to 262 ms; step length the same (23 to 33 mm). Both walk 0.11 m/s under a 0.25
  command. walk61 was trained by the same recipe on Pollen's lighter body (centre of mass 18.8 mm ahead of the heel;
  ours 6.1 mm).
- Planned form: continue from our current policy for 1000 iterations, one change per arm, two seeds, controls of the
  same age on disk (`extensions/battery-walk-20261122/PLAN-RESTART-20261124.md` section 1).

Questions. At most 8 lines each; name the published work or widely used code base (legged_gym, IsaacLab, mjlab,
Berkeley Humanoid, Cassie papers, Disney BDX, Open Duck Mini) behind each recommendation, and say "I would cut this"
where you would.

1. Stuttering turns. Candidates: (a) narrow the per-tick yaw width from 0.5 to 0.2 or 0.1; (b) track a moving average
   of the yaw rate over about one gait cycle (0.5 s window or an exponential average) with width 0.1, keeping or
   dropping the per-tick term; (c) a penalty on the variance of the cycle-averaged yaw rate; (d) something else that is
   standard. Which one would you run as the single arm, with what weight against the existing terms, and what are its
   known failure modes (burst-and-stall inside the window, standing still, loss of the standing behaviour, the roll and
   pitch rate part of the term swamping the change)? Is a windowed or averaged tracking reward used in published work?
2. Cadence. Candidates: (a) raise the air-time window's lower edge from 0.125 to 0.18 s; (b) the legged_gym form that
   pays (air time - threshold) at touchdown; (c) a gait clock or frequency command; (d) a step-frequency or
   contact-change penalty. Which is the single arm, and what breaks (hopping, dragging feet, falls under pushes on a
   body whose centre of mass sits 6 mm ahead of the heel)?
3. Is there a reason to expect that quick steps and stuttering turns are the policy's answer to this body (centre of
   mass far back, robot-condition noise in training) so that no reward term fixes them without changing the body or
   the noise? What reading would tell the two apart before a run is paid for?
4. Anything in the robot numbers above that you read differently (for example gyro noise or the 47 Hz log rate
   inflating the per-tick errors, so that the "no separation" finding is an artefact).
