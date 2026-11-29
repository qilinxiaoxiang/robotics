# Handover: a pick model that holds over a wider ball range (fetch problem F01)

Written 2026-11-28 22:10 by the takeover session, for a fresh session that writes the stage sheet. Nothing is launched and
nothing is approved. Current facts are in `microduck-sim/CURRENT-STATE.json` (`ball_pickup_runtime`, `walking_policy`)
and in `../FETCH-PROBLEMS.json`; this file only orders them.

## What Shawn asked and said

- 2026-11-28 19:28 "就可拾取的范围太窄"; 21:52 "可见现在的叼球模型就是一坨屎"; 21:57 "所以全是手动规则".
- 21:35 "这还是robot learning吗": he wants the near-ball behaviour learned, not coordinated by hand-written rules.
- 21:55 "现在的低头看经常踉跄 导致位置变化 这也是个大问题".

## What the robot showed on 2026-11-28 (918 g body, set bw-q-lean-imu)

- Pick: 19 bites; inside x 0.078 to 0.098, y -0.002 to 0.052 (foot frame) 4 of 5 held, outside 1 of 14; x 0.111 to 0.115
  gave 0 holds and 2 forward falls in 5. The beak follows the commanded ball only partly (x slope 0.58, y slope 0.44).
- Shawn with the phone remote and the live picture stopped the ball at x 0.104, y 0.045 twice; the tool skipped both.
- Walker near the ball: slow commands do not step (9 of 9); a 0.5 s forward press moved 6.1 cm and turned 16 deg; a
  right turn in place walked the duck onto the ball; backing at -0.20 does nothing, at -0.30 it steps and turns 6 to 24 deg.
- Look-down: lowering the neck from the walk pose while standing was followed by steps in 3 of 4 (F20).

## What was trained and killed (TRAIN-CONTRACT.json, lines Q and N)

- seepick61 itself: trained 2026-10-27 on the old lighter body, window grown to +-3 to 4 cm, sim 78 to 81 % at +-3 cm
  (`microduck_rl-pick918/cmu/grasp/PLAN-seeing-pickup.md`). On the robot it runs with a fixed ankle lean and IMU offset.
- Q1: a correction capped at 0.30 rad on the frozen pick, 590 updates: 29 of 64, the untrained count. Killed.
- N1: the walker continued on small commands: 0 cm on a 4.8 cm goal, no foot lift in 10 of 10. Killed.
- Q0, Q0b, Q0c: the pick replay never reproduced one robot-ranked cell (sim 0 of 32, robot 10 of 10). Killed.

## The stage to write

Route (line Q's second route, deferred, never tried): continue seepick61 from its full checkpoint with the critic
(`sp-b-1027 model_2500.pt`) on the current body model, the ball window widened to at least +-3 cm in x.

The sheet must settle, each with a number and its source:
1. Reach: how far ahead and to the side the beak can touch the floor on this body without the trunk passing the
   forward-fall tilt seen at x 0.111 to 0.115. If the reach is under +-3 cm, the stage is a design question, not training.
2. Exam: the simulator was killed three times as the pick's yardstick. Either the stage is judged on the robot by the
   bite grid (`robot-20261128/bite_grid.py`, hand-placed ball, about 10 minutes), or it carries Shawn's `early_training`
   words; a fourth simulator fit is not a plan.
3. Pass and kill lines anchored on the 19 bites (good: 4 of 5 inside the band; bad: 1 of 14 outside).
4. Incentive audit: what a bow that never reaches earns against a hold (the 10-26 audit found 0.96x before its fix).
5. Whether the neck look-down from the walk pose is sampled in this stage's start states (F20).
6. Line QR (a Codex session) prepares a pick continuation for holding the ball after the rise. Both change the same
   model: agree with that session on one parent and one order before either launches.
7. Budget: Q1's two arms cost about 2.5 USD; the 10-27 run took 11 h on a Kaggle T4 for 2600 iterations.
8. The contract file is 491 kB of the 500 kB limit: archive closed attempts before adding the stage.

Before the sheet goes to Shawn: the mature-route list reopened in writing, a second opinion (`consult-gpt-astra`
memory), and a fresh-context reviewer on the sheet (skill `training-effort` section 6).
