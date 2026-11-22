# Robot turn test, 2026-11-21 evening (walk61 baseline, before any candidate)

Brain `app1121-185057` (default models, walk61 md5 2b68446b, `--supply bench`), charger pack, yaw trim -0.196 rad/s.
Surface: a white table top (head-camera frames 18:52 and 18:55, chairs at eye level). The afternoon tests ran on carpet
(`guide/firmware/mac/charger-pack-20261121/HANDOFF.md` line 11).
Test: `charger-pack-20261121/seqtest.py 1.25:1.0 --left 2.5 --right 6`, heading from the gyro about gravity.

- Trial 1 (18:52): left +0 -> +44 deg in 2.5 s; right +43 -> -64 deg in 6.0 s (107 deg; heading at each second +43 +23 -4 -19 -43 -51), back to -59; tilt 8 to 9 deg.
- Trial 2 (18:53): left -59 -> -1 deg in 2.5 s; right -3 -> -120 deg in 6.0 s (117 deg; -3 -32 -36 -62 -72 -95), back to -126; tilt 9 to 11 deg.
- After trial 2 the A7Z lost power (up 1 min at 18:55:12); a third trial did not run.

Same policy this afternoon on carpet: right turn 38 to 44 deg in 8 s, no gain after about 2 s (HANDOFF.md lines 22-23).
The written prediction for walk61 (38 to 44 deg) was wrong on this surface.

Not tested: t3bt_a and t3btwist-b (the power cuts came first).

## 19:08 to 19:10, hard floor, USB-C-to-C cable (brain app1121-190700)

Five trials of `seqtest.py 1.25:1.0 --left 6 --right 6`, run in one call without looking at the robot's view (my error).
- Trials 1 and 2, open floor: left 167 and 140 deg, right 122 and 103 deg in 6 s.
- Trials 3 to 5: the robot had drifted forward into a bean bag (frame after the run: the camera is against it). Left 37, 24, 26 deg; right 12, 9, 10 deg. Invalid as turn measurements.
- No power cut in the 98 s; current peak 3629 mA (FAULTS.json a7z-power-loss T5).
- Shawn, about 19:10: "转身的时候位置不应该动". Position drift during a turn in place is now a reported number.

## Were the afternoon stalls the same thing as tonight's blocked turns? No.

Log comparison of 46 in-place turns (tonight's 11, 23 afternoon right turns, 12 afternoon left turns; scripts and per-trial results in the
session scratchpad `blocked/`, which may be cleared; the logs stay on the A7Z). Three measures separate tonight's free and blocked turns
with no overlap: hip-pitch goal error left plus right (free at most 25.4 deg, blocked at least 29.3), mean leg goal error (12.9 / 14.4 deg)
and mean roll (free at least +0.7 deg, blocked at most 0.0). All 23 afternoon right turns fall on the free side of the hip-pitch error;
17 are on the free side of all three. Afternoon right turns averaged 5.6 deg/s (tonight free 22.2, tonight blocked 3.3), afternoon left
turns 18.7 deg/s. In the afternoon the right turn gained 12 to 22 deg in the first second and faded to zero by seconds 3 to 4; a blocked
turn gains almost nothing from the first second. So the afternoon right-turn stall was not the robot pressed against something.
What differs between the afternoon and tonight's free turns: carpet against hard floor or table, and where the power bank and its lead were.
