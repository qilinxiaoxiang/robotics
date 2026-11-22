# 2026-11-21 20:12: two right turns in place that did not turn at all (Shawn driving)

Shawn drove the robot himself from the phone remote, on a hard floor (not the carpet), charger pack, 1 m C-to-C lead, policy walk61,
brain app1121-1938, no backward speed (`spin_vx` 0, `spin_max` 1.25). His words: "我刚才又走了一段，虽然不是地毯路面，但右转完全转不动".
Where the power bank and the lead lay is not recorded (the camera looks forward; no frame was saved while he drove).

Source: tail of `duck_wired_log_app1121-1938.jsonl` (19:59:35 to 20:14:46), copied off the A7Z; leg odometry with the unchanged `odo2.py`
on the Mac mini (`/tmp/oldturns1121/o2/now2012.json`, per-second values from `fwd.py`).

Turn 1 (20:12:21, 7.1 s, vtheta -0.5, vx 0):

- heading change by the gyro: -9 deg; in 2 s steps -15, +7, -3, +13
- 2.5 s after the command ended: +21 deg, to the left
- policy turn input (mean) -1.13; hip-yaw action swing left 34, right 35 deg; summed servo current 561 mA; trunk pitch -1.0 deg
- leg odometry: 0.31 m forward (3 to 5.6 cm every second), about 0.09 m to the left; 3 to 4 steps per second

Turn 2 (20:12:32, 7.7 s, vtheta -0.5, vx 0):

- heading change by the gyro: +1 deg; in 2 s steps -8, +10, -9, +9
- 2.5 s after the command ended: +13 deg, to the left
- policy turn input -1.13 (bins -1.17 to -1.20); hip-yaw action swing left 37, right 35 deg; summed servo current 581 mA; trunk pitch -0.8 deg
- leg odometry: 0.27 m forward, about 0.10 m to the left; 3 to 4 steps per second

What the numbers say:

- The policy asked for the turn at nearly its largest input, the hips swung 34 to 37 deg (as much as in turns that work) and the legs stepped
  3 to 4 times a second, yet the trunk only rocked about 10 deg each way and ended where it began.
- When the command ended the trunk turned 13 to 21 deg to the LEFT by itself: something had been wound up against the right turn.
- The legs walked forward 3 to 5 cm every second by the joint angles. The log cannot tell whether the body really moved 0.3 m (dragging
  the bank) or the feet slid on the floor while the body stayed; leg odometry assumes the standing foot does not slide.
- Trunk pitch was -1 deg, the same as on the battery backpack, so this stuck turn does not need the +2 deg forward lean seen in the afternoon.
- The exam load used so far (`--yaw-spring 0.014 --yaw-torque 0.004`) cannot give this: with it walk61 still turns 46.8 deg right in 6 s in
  the sim. A restraint that stops the turn inside about 10 deg is roughly ten times stiffer (inferred: the policies so far stall near
  0.024 N m of resisting torque; 0.024 N m at 0.15 rad is 0.16 N m/rad).

Shawn, who watched (about 20:30): the lead was not taut. Most of the time it lies slack on the floor, and because the lead is stiff it
resists the turn either by dragging on the floor or by propping against the pack ("它有可能会提供拖拽的力，也有可能会顶住"). It joins the
pack at its lower left; only the right turn is affected, the left turn shows no problem.

My earlier guess that the lead was taut or wound is withdrawn. Open, to be tested in the sim (stage Y2): whether a slack lead of real
stiffness, bent where it leaves the pack sideways and runs down to the floor, puts enough moment on the pack to hold the right turn
and not the left.
