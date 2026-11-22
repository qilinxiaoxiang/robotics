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

## 19:12 to 19:36, same floor, C-to-C cable: brain stop, right-first trials, hold-back speed, one fall

**19:12:50 the brain stopped by itself.** The A7Z card was full (0 MB free of 14 GB; `~/duck-logs` 7.0 GB), the tick log could not be
written and `walk_wired.py` (app1121-190700) exited; the servos kept their last goals. The hourly offload
(`guide/firmware/mac/a7z_offload.py`, launchd `com.xiangzheng.a7z-offload`) had crashed on every run since 2026-11-05 (347 runs):
its destination `~/Backups/a7z-duck-logs` had become a link to an unplugged external drive and `os.makedirs` raised before anything
was recorded or announced. Fixed the same evening: destination is `~/Backups/a7z-duck-logs-local`, a crash outside the recorded part
raises a notification. A partial run moved the life recordings off and freed 1.5 GB; the rest moves on the next hourly run.
A right-turn command sent at 19:14:50 was therefore never executed (frames before and after identical).

**Trials, one command each, frames looked at in between.** Heading from the gyro about gravity; "back to" is the heading 2.3 s after
the command ended. Policy input for a 0.5 rad/s command is about 1.0 to 1.15.
- A 19:22, walk61, right 6 s, plain: each second +4 +2 -20 -34 -55 -54, end -32, back to -7. The robot ended 5 to 10 cm from a chair leg
  that had been 30 to 40 cm ahead.
- 19:24, step back `vx -0.4` for 1.2 s (`drive_once.py`): about 10 cm back by the frame, heading +4.
- B 19:24, walk61, left 6 s, plain: +0 -2 +39 +64 +79 +80, end +99, back to +85. The frame before this turn was taken while the
  name-call program had the head scanning 80 deg aside (journal 19:24:46: call MOCHI, quack, scan); the body had not moved
  (tilt 5.1 deg and gyro 0.00 for the 30 s before). I told Shawn the robot looked as if it was being carried; that was wrong.
- C 19:29, candidate t3bt_a (brain restarted through `t1_robot_test.py restart t3bt`, which now passes `--supply` like duck-run.sh),
  right 6 s, plain: 0 -25 -40 -43 -44 -48, end -28, back to -10. Written prediction 70 to 100 deg: wrong. No better than walk61.
- D 19:32, walk61 again, right 6 s with `spin_vx -0.1` (a backward speed given to the policy during the turn):
  0 -23 -33 -39 -52 -53, end -52, back to -44.
- E 19:33, left 6 s, plain (seqtest did not yet pass spin_vx to the left turn): +0 +2 +47 +70 +85 +95, end +97, back to +102.
- F 19:33, right 6 s, `spin_vx -0.2`: +0 -18 -44 -62 -85 -98, end -102, back to -71.
- G 19:34, right 6 s, `spin_vx -0.2`: +0 -14 -38 -51 -77 -90, end -115, back to -121.
- H 19:35, left 6 s, `spin_vx -0.2`: +2 +32 +59 +85 +111 +134, end +158, back to +179; mean policy input +0.64.
- I 19:35:51, `~/duck-spin-boost.json` = spin_vx -0.2 on both sides installed, brain restarted (app1121-1937), plain right 6 s through
  `drive_once.py`: 90 deg, tilt 9 to 11 deg during the turn. The command ended at about 19:35:57; at 19:35:59 summed current reached
  2410 mA, from 19:35:59.2 the policy's largest action grew 1.24 to 2.91 rad and the side tilt 5 to 26 deg, and at 19:36:00 the robot rolled onto its side (the fourth occurrence of FAULTS.json yaw-oscillation-after-yaw-disturbance: an oscillation that grows after a turn stops; brain: "STOP -> stand: policy action over 3.0 rad in 3 of the last 10
  ticks"). The frame before this turn shows the power bank about 30 cm ahead and its lead running past the right foot; I sent the
  turn anyway. Shawn, who was watching, says it stepped on the charging lead behind it and tripped ("它是踩到后面的充电线摔倒的"); the log does not show the contact. The installed file was removed and the brain restarted in
  monitor mode (app1121-1938).

**What the numbers say.** Without the backward speed the right turn reached 48 to 59 deg and was carried back 18 to 48 deg after the
command; with -0.2 it reached 102 and 115 deg, and the left turn 158 deg against 97 to 99. Shawn, watching: "你转了半天，一直在往前走啊，
线都绷直了" and "你不仅不转，而且还在往前走啊，这跟线有屁关系啊". The turn in place walks forward, and cancelling that forward walk is what
restored the turn in these trials. Four turns with -0.2: three upright, one fall 2 to 3 s after the turn ended. Not established: the
position change per turn with -0.2 (odometry pending), whether -0.2 is safe as a default, and why the forward walk appears.
Name call: Shawn 19:34 "你还是把Call Name停了吧，好吧？不要开机启动了，它老是误触发"; `duck-namecall.service` disabled and stopped.

## Position change per turn, from leg odometry (analysis of the trials above)

Joint angles through the as-built model, run on the Mac mini; scripts and per-second output were in the session scratchpad `stall/`
(may be cleared). The odometry read about 35 % low on straight walks in an earlier check, so the values are a lower bound in size.
- No backward speed: every 6 s walk61 turn walks about 0.21 m forward along the trunk (A 0.229, B 0.221, E 0.214 m; the free 19:08
  turns 0.213, 0.057, 0.075, 0.215 m).
- `spin_vx -0.1` (D): 0.109 m forward. `spin_vx -0.2`: F -0.100 m, G -0.088 m, H (left) -0.044 m, that is 4 to 10 cm backward.
  A straight-line fit puts zero travel at about -0.15 to -0.16; one trial at -0.1 only, and the effect is not linear.
- During the stalled turns the policy's turn input stayed at the clamp (1.25) and the hip-yaw goal swing was as large as in the free
  turns (25 to 50 deg against 19 to 39); hip-yaw goal error and current were like the free turns for walk61 (5 to 11 deg mean, under
  30 mA mean). So the policy did not stop pushing and the servos followed. Foot slip could not be measured.
- Not explained: D slowed in its first second with 0.014 m of travel. The heading return after a stop happens mostly 0.5 to 1.0 s after
  the command ends, while the legs take one or two more steps.
