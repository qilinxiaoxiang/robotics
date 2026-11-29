
## Head ramp, 2026-11-28 18:55 onward

Shawn: "往前低头太猛 导致一低头就失去平衡往前走几步找平衡", "低头看地阶段太猛". Cause: the first look jumped the neck
command 0.35 -> -0.75 rad in one tick. `robot_slow_moves.HEAD_RATE` = 0.35 rad/s now ramps every head command
pick_map/SlowMoves write (test `test_head_commands_ramp_at_most_head_rate_between_walk_writes`); deployed to the A7Z
(previous copies in `~/duck-bak-1128-ramp/`).

- r01: 4.0 cm ahead, 0.2 cm left (x 0.073, y +0.002): MISS, jaw -1.3 deg. Find phase gyro max 0.28 rad/s (calm). After
  the pick, walk_wired's own hand-back swung the neck -0.36 -> +0.13 in 0.3 s (gyro 2.76); that motion is the brain's,
  not pick_map's, and is not ramped.
- HEAD_RATE raised to 0.55 rad/s (about 2 s look-down) on Shawn's "3s也有点太长了 可以稍微快一点点"; he does not want the
  hand-back swing changed ("不需要").
- r02: 4.1 cm ahead, 5.2 cm left (x 0.074, y +0.052): MISS, jaw -1.3 deg. Find phase gyro max 0.09 rad/s.
- r03: 6.6 cm ahead, 0.3 cm left (x 0.096, y +0.003): HELD, jaw 9.8 deg. Find phase gyro max 0.21 rad/s.
- The 0.35/0.55 ramp left the head frozen part way down at the end of a run (last command head_pitch 1.06). Shawn: "叼完
  可以把头抬起来 不需要一直低着头 对保持平衡不利有点". `SlowMoves.head_home()` now ramps the head to HOME_HEAD after every
  pick and before the end (test `test_the_head_is_raised_home_after_the_pick_and_at_the_end`); deployed.
- r04: 5.2 cm ahead, 0.1 cm right (x 0.080, y -0.001): HELD, jaw 9.7 deg. Gyro max find 0.14, pick and hand-back 1.11
  (r01 2.76); last command the home head.
- r05: ball measured at x 0.095, y -0.054 (about 6.2 cm past this stance's toes, 5.4 cm right). FELL FORWARD during the
  bite: the seepick command ran 6.7 to 10.7 s, the hand-back came at about 11.1 s with the trunk already pitched 20 deg
  nose down (gb x 0.343) and the neck at -1.13, 0.06 s later 27.5 deg (neck -1.31, gyro 9.6); pick_map stopped at 41 deg,
  the brain went to stand. Find phase gyro max 0.25 (the look-down was calm). Not counted as a try (aborted).
- Shawn after r05: "鸭嘴有宽度 只要往前够 嘴的宽度够 就不需要做大幅度的身体左右拉扯 只要超过嘴的宽度才需要做".
  `seepick.bite_send_y`: the pick is told y 0 while the ball lies within BEAK_HALF_M (0.035) of BITE_Y (beak spans y
  -0.010 to +0.060 on the straight bite); beyond, only the excess (y -0.054 -> -0.044). Deployed (old copy
  ~/duck-bak-1128-ramp/seepick.py.b888). The brain was put back into walk mode at zero command (the set's S3 walking
  policy; the set's stand61.onnx slot holds the same file as walk61.onnx, the old stand61 is retired).
- r06: 6.1 cm ahead, 5.1 cm left (x 0.093, y +0.051), told y 0: HELD, jaw 10.4 deg. Gyro find 0.25, pick 2.48.
- r07: stopped before any move: pick_map's own loop on the A7Z paused 0.62 s between two ticks (brain log had no gap;
  A7Z iowait 12 %, load 3), so its 0.5 s stale-state guard fired. Nothing written but the stand command. First time today.
- r08: 6.7 cm ahead, 4.1 cm right (x 0.095, y -0.041), told y -0.031 (3.1 cm past the beak's right edge): MISS, jaw
  -1.3 deg, no fall. Gyro find 0.23, pick 4.69 (the sideways bite still swings the trunk hard).
- r09: ball sent at x 0.114, y 0 (about 8.4 cm past the toes, centre). FELL FORWARD right after the hand-back; Shawn:
  "嘴把球扒拉跑了" (the beak pushed the ball away). End of the bite: the trunk tipped from 3 to 18 deg nose down while the
  pick raised the neck to +0.19; at the hand-back pick_map's first walk command ramped the neck UP from the drooping
  reading -0.57 at 0.55 rad/s, so the head stayed low (neck read -1.26) and the brain's guard went to stand at 35 deg.
- Second forward fall right after a hand-back (r05, r09). Hand-back trunk pitch gb x: falls 0.325 and 0.314, no fall
  0.12 to 0.28 (t01 0.137, t02b 0.123, r01 0.166, r02 0.284, r03 0.184, r04 0.182, r06 0.179, r08 0.180). Both falls
  came after the ramp was added; the raise before it went out at once (t01, t02b, no fall). Change: `HEAD_DOWN_SIGN`,
  only lowering is ramped, raising goes out at once (test `test_raising_the_head_is_not_ramped_only_lowering_is`);
  deployed. Open: whether the bite's own end (trunk tipping to 0.3 before the hand-back) falls without the low head;
  the next trials near x 0.11 answer it.
- Shawn: "低头变成1s 2s还是慢 除了低头速度 其他都不要限制": HEAD_RATE 1.1 rad/s, only lowering (neck down, head pitch
  down) is ramped; raising and head yaw go out at once. Deployed.
- r10 did not start: something wrote {"mode": "stand"} to /tmp/duck_cmd.json about 5 s after the walk command; the
  command file's lease (/tmp/duck_cmd.json.driver) names the phone remote page client "guest-8hcv" (writer pid 750,
  "Remote-control writer for robot-live.html"). Not settled further: Shawn asked for a tool to run trials himself.
- Shawn runs trials with `guide/firmware/mac/pickrun.py` (one trial per run: walk mode zero, pick_map --tries 1, copies
  result, per-tick record and brain slice to pickrun/<stamp>/, appends pickrun/results.jsonl; --list prints all).
  r01 to r09 imported into results.jsonl.
- pickrun 1128-191619 (Shawn's first own run): 8.2 cm ahead, 3.7 cm left (x 0.115, y +0.037), told y 0 (within the
  beak): MISS, no fall (pickrun first called it a fall from the 49.5 deg bow; fixed, fall now judged after the
  hand-back: max 17.4 deg). Shawn: "球在左边 但是它往右探". Brain slice (joint order duck_posture.NAMES): first bow
  0 to 1.5 s, head yaw -0.09 to +0.06, trunk roll gb y within +-0.04, hip yaws L -0.06 to -0.11 / R +0.04 to +0.12;
  at the close (1.8 s) the usual left twist (L +0.25, R +0.12); a second dip 3.4 to 3.9 s leaned the trunk right (gb y
  -0.08 to -0.11, about 6 deg). The pick was never told "left".
- Reach readout (deepest point of the first bow, brain log; joint order duck_posture.NAMES). Holds x 0.080 to 0.096:
  neck -1.56 to -1.59, hip pitch about 1.2 to 1.3, trunk 27 to 39 deg. Far tries x 0.111 to 0.115 (pickrun 191619,
  191740, 191829, r09): neck -1.51 to -1.52, hip pitch about 1.0, trunk 16 to 28 deg; 0 holds of 4 (3 misses, 1 fall),
  including 191740 at y +0.027, the straight bite's own beak centre. Too near (x 0.073, 0.074): 2 misses. Reading:
  with the current pick the reliable bite band is x about 0.08 to 0.10 (toe line +5 to +7 cm in this stance);
  FAR_X_M 0.135 is beyond it. Not yet changed in pick_map (Shawn's call on the probe range).
- pickrun 1128-191919: x 0.114, told y -0.018: FELL FORWARD during the bite (hand-back already 35 deg nose down).
  Far x 0.111 to 0.115 now 0 holds in 5, 2 falls. pick_map FAR_X_M 0.135 -> 0.10 (balls past it are skipped without a
  bite); `pickrun.py --far` (pick_map --far-x 0.135) still probes the far band. Deployed.
- pickrun 191959, 192129, 192227 refused "大脑状态没有更新" with the brain running and no gap in its log: the log tail
  opens at the end and pickrun's instant Enter made the first state read before any new row. Fix:
  robot_slow_moves.FIRST_STATE_S, preflight waits up to 1 s for the first row. Deployed.
- Sideways bites: of the picks told a nonzero y (r05, r08, 191919, 192059, 192144) 0 held, 3 fell forward. Straight
  bites at x 0.080 to 0.096: 3 held of 4 (192020 at y +0.059, the beak edge, missed). pick_map now skips a ball outside
  the straight bite's beak (seepick.bite_send_y nonzero: y below -0.010 or above +0.060); `pickrun.py --side` bites it
  sideways. Deployed.
- pickrun 192144 (old code: sideways y -0.017, raise at once): the fall came AFTER the hand-back. pick_map read the jaw
  at once and sent the home head in one step (neck command -1.40 -> +0.35); within 0.6 s the trunk went from 20 deg nose
  down to 50 deg nose up, then rolled onto its right side (102 deg). So a raise at once throws it backward, a ramped
  raise from a drooping neck (r09) let it fall forward. Raise speed is open; Shawn asked for no limit except the
  look-down.
- pickrun 192321, 192400: the ball measured 3.7 to 4.0 cm past the toes and 7.7 to 7.9 cm left (5 sightings each, steady) is past SIDE_Y_M 0.06; a skip is not a counted try, so pick_map asked again and pickrun's auto-Enter made it look three times (22 to 25 s) before 连续 3 次 stopped it. pickrun now passes --skip-ends: one look, a skip ends the run with its reason. Deployed. 192248: HELD at 5.6 cm, 2.6 cm left.
