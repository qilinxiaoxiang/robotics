# Fixed stand, 2026-11-24

Goal (Shawn, 2026-11-24): "并行写一个新的fixed stand". The brain's open-loop fixed stand ({"mode": "stand"}) tipped
forward four times on the night of 11-23/24 on the 918 g robot with the 3000 mAh backpack. The robot can now also
wear the flight pack (manifest flightpack-v1-w918-20261124, 1823 g).

## Result

- Battery body: the pose stays (`STAND_POSE_20261122`, ankles -0.045, neck 0.25). The legs now ramp in 0.6 s instead
  of 2.0 s; the head and neck still take 2.0 s; the gain stays KP 400 (`pi/stand_pose.py` STAND_LEG_RAMP_S).
- Flight pack: hip pitch 0.10 rad further forward (trunk over the hips), leg gain KP 1600, head and neck KP 400, same
  0.6 s leg ramp. The brain uses it only when `~/duck-stand-body` (or MICRODUCK_STAND_BODY) says `flightpack`.
- Rollback: in `pi/stand_pose.py` set `STAND_LEG_RAMP_S, STAND_HEAD_RAMP_S, STAND_LEG_KP = 2.0, 2.0, 400` and remove
  `~/duck-stand-body`; that gives the 11-22 stand exactly.

## Why the battery pose stays

Real foot (tip sweeps 11-23, `extensions/battery-walk-20261122/com-tip-test-20261123/com_solution.txt`): tips back at
COM 6.25 mm ahead of the heel and forward at 28.5 mm. The pose's goal is at 10.24 mm. The loaded knees and ankles give
1.5-2.5 deg at KP 400, so the robot settles further forward: 17.8 mm at 23:54:40 (stand +3 s), 16.7-18.8 after the
00:00:27 entry. That is the middle of the 6.25-28.5 band. The four falls (`robot-logs-20261123/s2-night/stand_margin.txt`)
were entries: two were stumbles already under way in walk mode; 00:35:43 was a set-down at COM 20 mm, where torque-on
sag reached 27 mm in 0.35 s while the 2.0 s smoothstep had moved the legs under 10 % of the way; 00:29:47 was a 2 s ramp
out of walk with the head down.

## Sim

`standsim.py` replays the brain's stand entry from the robot's logged start poses (`starts.py` -> `starts.json`) on the
as-built model (evaluate_delay.load, BAM xl330, 7.2 V, mu 1.0) with the two measured-foot contact layers (box1, sole1),
open loop (the IMU delay does not enter). Yardstick cx = COM ahead of the heel from the sim's joints, the same frame as
the tip sweeps.

Validation (`val_*.json`): the sim reproduces both clean entries from torque off on box1 and sole1: 23:54:37 holds
(robot held) and 00:35:43 falls forward at 0.8-0.9 s (robot fell at about 1.0 s; sim cx 21 -> 26.5 against the robot's
20 -> 27). The printed-mesh foot does not (it holds 00:35:43). The sim cannot reproduce the three entries from walk mode
(robot: 2 held, 1 fell; sim with any lead scale gets at least one wrong) because they start mid-step, and its settled
COM is about 7 mm behind the robot's (it lacks the gear sag), so a stand set down exactly in the goal pose falls back in
the sim (old and new alike) while the robot has held that pose for 236-983 s. Friction scaling x2-x5 makes the joints
stick and loses the 00:35:43 fall, so it is not used.

Battery body, monitor entries (set down in the pose, set down 9 mm forward = the 00:35:43 pose, 23:54:37, 00:35:43;
no push and +-0.05, +-0.1 m/s at 4 s), falls of 20:
- box1: old 16, new 8. 00:35:43 no push: old falls forward at 0.9 s (tilt +1.8 / +4.7 / +7.5 deg at 0.2 / 0.4 / 0.6 s,
  peak cx 26.5); new holds (+1.7 / +3.2 / +3.2, peak cx 24.1, settles +2.0 deg, cx 20.3).
- sole1: old 19, new 11. 00:35:43: old falls at 0.78 s (+1.9 / +6.0 / +11.4, peak 27.2); new holds (+1.8 / +4.7 / +5.7,
  peak 25.6, settles +4.0 deg, cx 22.0).
- Legs at KP 800 with the new ramp: 5 (box1) and 12 (sole1); not adopted, the gain has not run on the robot.

Flight pack (same four starts with the set-down poses taken in each design's own pose; `r4_fp_*`, `r5_fp_*`):
- Old pose at KP 400: 20 of 20 fall on both foot layers (goal cx 6.0 mm, at the backward limit; hip load about
  150 mN m per leg, about 10 deg of droop at KP 400). Every pose tried at KP 400 falls within 0.3-4.7 s.
- New (hip +0.10, KP 1600): 0 of 9 on box1, 1 of 9 on sole1 (set down in the pose, set down forward, 00:35:43; pushes
  +-0.05 m/s); peak cx 21.6 / 22.3, settled 9.6-11.9 mm. KP 1200: 1 and 2 of 9. KP 800: 4 and 6 of 9.

Line-by-line numbers: `summary_r4_r5.txt`. Statics: `statics.py`, `torque.py`. Runs: `run_r4.sh`, `run_r5.sh` on the
Mac mini under `~/code/flight-train-mirror/scratch-fixedstand`.

## Not checked

- Walk handover from the flight-pack pose (hips 0.10 rad off the policies' start) and the 0.6 s leg ramp out of walk
  mode on the robot: the sim cannot judge entries from walk.
- KP 1600 on the XL330 leg servos (heat, buzz) has never run on the robot. First try held by hand.
