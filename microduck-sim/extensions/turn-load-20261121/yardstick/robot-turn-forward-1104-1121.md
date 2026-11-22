# Robot: forward walk during turns in place, 2026-11-04 to 2026-11-21

Read on 2026-11-21 from every brain log of those days (copied off the A7Z earlier; nothing was parsed on the A7Z).
Walk-mode turns in place of at least 3 s, leg odometry by `odo2.py` and `fwd.py` (travel in the trunk frame from the
stance foot), pitch as the policy sees it: `atan2(gb_x, -gb_z)`, forward positive (`fwd-robot/fc_scan.py`, which
cuts walk-mode segments with torque on). Per-segment rows: `fwd-robot/segmetrics.jsonl` (580 segments: 114 turns,
361 zero-command stretches, 105 straight walks). Summaries: `fwd-robot/summary.txt`, `fwd-robot/extra.txt`.

## What the robot did

Forward speed during a turn in place, turns without a backward bias in the command:

- 2026-11-21, charger pack, all 35 turns: 3.33 cm/s (quartiles 1.68 and 3.70), 3.38 steps/s.
- 2026-11-21, the 27 of them taken with walk61, trim 4.0 and the plain turn gains: 3.33 cm/s (quartiles 1.61 and
  3.59); right 3.33 (17 turns), left 2.79 (10 turns, lower quartile 1.54); 3.34 steps/s; pitch seen +0.63 deg
  (quartiles -0.40 and +1.38); median length 6.0 s. Dropped: 14:18:50, 14:19:05 (trim 1.0), 14:45:19 (trim 1.5),
  14:37:29 to 14:39:07 (four turns with yaw_gain or spin_max raised), 19:29:02 (log t3bt1121-192827, another
  policy).
- Battery backpack, 2026-11-04 to 11-20, 72 turns: 0.40 cm/s (quartiles -0.03 and 0.84), 2.76 steps/s, pitch seen
  -2.2 deg, median length 4.2 s. The 20 turns of at least 5.5 s: 0.56 cm/s, pitch seen -2.4.

The forward walk does not depend on whether the turn went through (2026-11-21, 35 turns, heading reached per 6 s):

- over 80 deg: 3.54 cm/s (12 turns)
- 20 to 80 deg: 3.15 cm/s (15 turns)
- under 20 deg: 2.19 cm/s (8 turns)
- heading rate against forward speed: r = 0.02

It happens in both directions: left turns of 167, 99 and 97 deg (19:08:07, 19:24:54, 19:33:09) walked 3.6, 3.7 and
3.5 cm/s forward.

Walk mode at zero command, stretches of at least 3 s: 0.04 cm/s on 2026-11-21 (60 stretches at trim 4.0, nine in ten
under 0.65 cm/s in size, pitch seen +3.56 deg) against 0.00 on the battery days (291 stretches, pitch seen -1.03).

## When it started: per brain run

Median forward speed of the turns in each brain run, with the hip-roll zero shift the brain applied outside the
policy (CURRENT-STATE.json `imu_mount_trim`; left + and right - both put the foot outward):

- 2026-11-04 to 11-12, 16 brain runs, 62 turns, shift 0 or left only 2 to 4.5 deg: -1.0 to 0.9 cm/s per run
- 2026-11-17 `app1117-nooffset`, no shift: 1.11 cm/s (3 turns)
- 2026-11-17 from 16:28, shift +3.5 / -3.5: 1.01, 0.96, 0.78 cm/s (6 turns in 3 runs)
- 2026-11-20 17:12 `app1120-ours55b`, shift +5.5 / -3.5 (since 17:07:58), battery backpack: 3.21 cm/s (1 turn,
  heading -126 deg in 4.6 s, pitch seen -1.3 deg)
- 2026-11-21, shift +5.5 / -3.5, charger pack: 3.33 cm/s (35 turns)

So the one turn with the +5.5 / -3.5 shift before the charger pack went on already walked forward as fast as the
charger-pack turns, at the battery days' pitch. All 71 turns before it stayed under 1.6 cm/s. The shift and the
charger pack are confounded on 2026-11-21; the 14:21 test with the zero-offset file switched off has no turn of at
least 3 s in these rows.

## What else differs on 2026-11-21

Pitch the policy sees, trim 4.0 on both sides:

- during a turn: +0.63 deg (the 27 turns) against -2.1 to -3.2 deg per battery day (median -2.2)
- at zero command in walk mode: +3.56 deg against -1.03 deg

So the trunk sits about 2.9 deg further forward during turns and 4.6 deg further forward at rest than on the battery
days. The Fixed stand pose needed both ankles tilted back 0.06 rad (3.4 deg) on 2026-11-21 to stand level
(`guide/firmware/mac/charger-pack-20261121/HANDOFF.md`). Over all 107 turns, pitch during the turn against forward
speed: r = 0.78; inside 2026-11-21 alone: r = 0.55.

What does not fit a pitch-only reading: the 2026-11-20 turn above (pitch -1.3 deg, 3.21 cm/s); the two stuck right
turns of 20:12 (pitch -1.2 and -0.9 deg, 3.5 and 3.3 cm/s); and with the trim at 1.0 or 1.5 (three turns, 14:18 to
14:45) the forward walk stayed at 2.4, 2.7 and 1.7 cm/s.

Supply during turns: the per-turn median of the servo-reported voltage is 7.0 V on 2026-11-21 and on the battery
days, so the supply is not counted as a difference (6.4 V is the lowest reading in 60 s of turning).

## The sim before stage Y3 (stage Y2's 290 runs, same odometry, sensor pitch 0, no zero shift)

- charger mass list, no lead: 0.71 cm/s (right), 0.57 (left); pitch seen during the turn -1.8 and -1.4 deg
- with the lead, 29 placements: -0.7 to 1.4 cm/s in right turns; left turns up to 2.3 cm/s with the bank straight
  behind (pitch seen -0.7 deg in the right turn of that cell)
- the cell that holds the right turn (bearing 135, EI 4e-3): 0.63 and 0.56 cm/s

Rows: `y2-run1/simfwd_all.jsonl`, `y2-run1/simfwd_summary.txt`.
