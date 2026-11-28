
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
