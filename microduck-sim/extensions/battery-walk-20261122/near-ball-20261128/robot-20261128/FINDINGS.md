# Robot record of near-ball moves, 2026-11-28 (918 g body, policy set bw-q-lean-imu, walk policy bw-s3-wh-2)

Source logs: the brain-log slices and seepick traces of the runs back_t1..t3, q0r_lean, q0r_leanimu, e2e_a1, e2eb, e2ec
(two end-to-end runs, no pick, one fall). Raw brain logs and camera frames stay on the A7Z (`~/duck-logs`,
`~/duck-video`); this folder holds the per-move tables, the per-frame scans and the scripts that made them.
`frames-local/` (contact sheets of camera frames) is kept out of git.

## 1. What each move did (move-scatter/moves_final.json, 44 command segments)

Truth for translation is the ball seen by the standing camera before and after a move; it exists for 5 moves only.
Heading is the yaw of `walk_brain.body_quat(quat)`, + is a left turn.

- Step back, vx -0.4 for 1.2 s, head low (n 11): heading change mean +0.6 deg, sd 10.3, range -20.1 to +12.9. Most of
  the turn comes after the command ends. Translation truth, one move: 3.4 cm back, 1.6 cm to the side. A 0.26 s step
  back moved 0.1 cm. Peak tilt 8.3 +- 1.1 deg, peak gyro 3.0 +- 0.5 rad/s. In the e2ec runs the body did not retreat in
  any of the step backs (the ball stayed 3.4 to 5.7 cm from the body).
- Turn in place, vtheta 0.3 rad/s for 3.5 s (n 21): 15 turns stepped and turned at 13.1 +- 2.7 deg/s (76 % of the
  17.2 commanded); 6 turned 1.9 to 14.8 deg in all, 3 of them never stepped.
- Face turns before a pick (n 2): 30.3 deg of a 29 deg target; 29.6 deg of a 56 deg target (time limit). In the second
  the body walked about 10 cm toward the ball while "turning in place" (ball before (0.119, -0.111), after
  (0.059, -0.035), IMU turn -29.3 deg); the first reads +5.7 cm forward.
- Forward creep, vx 0.25 for under 2 s (n 6): heading change +11.1 +- 7.9 deg, up to +18.4. Translation truth: 0.37 s
  gave 3.4 cm, 0.79 s gave 11.9 cm. A 1.4 s creep moved 7 to 8 cm.
- After the command returns to zero: stepping turns keep going +0.6 +- 4.4 deg (range -7.9 to +7.4); a forward burst
  kept going at least 1.2 of its 3.6 cm.
- Sustained backward command -0.4 on this policy (W line record): +0.016 m/s, it does not walk backward.

## 2. Can the robot measure its own displacement? (move-scatter/legodo.json, moves.py)

- Heading: yes. IMU yaw at stand has 1 s sd 0.002 deg and 5 s drift under 0.04 deg (95th percentile, n 339); the gait
  sways it +-2.1 deg while stepping, so a stop decision needs filtered yaw.
- Position from the accelerometer (raw specific force rotated by the quaternion, stand bias removed, zero-velocity reset
  at the end): errors 3.9, 13.0, 5.0, 9.3 and 2.3 cm on the 5 truth moves.
- Position from leg kinematics (lower sole as stance): errors 4.0, 2.4, 1.4, 3.3 and 1.6 cm; it reads 0.0 for the 3.4 cm
  step back and +7 to +9 cm forward on every stepping turn.
- Command times a fitted speed: forward 20.3 cm/s after 0.20 s, backward 3.7 cm/s after 0.24 s, each fitted through two
  points with no held-out check.

Reading: the target heading of a move can be closed on the IMU; the target position needs the camera (the ball is the
landmark the target is defined against).

## 3. Why the ball was lost or kicked in e2ec (e2ec-diag/a1.jsonl, a2.jsonl, scan.py)

The colour filter and YOLOE found the ball in every frame that showed it. The losses came from the robot's own rules
and movement:

1. Measurements were accepted while the head was moving (a 0.187 m reading for a ball at 0.090 m; two step backs
   stopped after 0.34 s on such readings). Projecting with the joints 0.06 s after the capture time reads within
   0.5 cm; the capture-time joints read 1.2 cm too far.
2. seepick's rocking pause sent a walk command with no head pose after each move: the head swung from 1.36 to 0.48 rad
   and the trunk turned 16 to 24 deg in the stop (+22, +16, -18, -24, -18 deg). The stagger before the fall began 0.06 s
   before one such pause; at 158.53 the brain's command became {"mode": "stand"} (not written by seepick) and the duck
   fell sideways at 158.59.
3. The own-foot zone (x under 0.085, |y| 0.015 to 0.07) dropped a ball lying 1 to 1.5 cm ahead of the right toe
   (x 0.040, y -0.032) and one cut by the bottom edge at x 0.06. In this stance the toes project to x 0.02 to 0.03.
4. The creep moved the body 7 to 8 cm in 1.4 s with the ball in every frame; one frame was gated out at 4.1 cm against
   a 4 cm gate, then the tracker lost the box in the sway and late YOLOE boxes are not used outside the aim.
5. The lowest look now shows the floor from behind the toes (x -0.04) out to x 0.07 and no further (the comments say
   0.07 to 0.19, the 2026-11-12 figure with the neck up). The robot sees its own toes and a ball at them (item 3); what
   the lowest look does not show is a ball at the pick spot x 0.087 or beyond. Measured coverage of every look:
   fact `camera_floor_view_standing` in `microduck-sim/CURRENT-STATE.json`.
6. One aim used a frame 8.8 s old, from before the turn.
7. The step-back headings printed in the traces (+24.5, +11.3, -41.3 deg) are a logging fault (`back_yaw` was never
   reset); the real change during a step back is +6 to +9 deg.

## 4. Bite skew (out_summary.txt, bite_skew.py)

In the pick the policy twists the trunk about 20 deg to the left through the hip yaws 0.10 to 0.17 s before the jaw
closes; the beak's centre closes 2.7 cm (2.3 to 3.3) to the left of the y it was given. All holds had the ball 2.0 to
3.5 cm to the right of the beak centre. The policy follows the given y by about 0.4 cm per cm.
