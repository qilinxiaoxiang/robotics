# Tip-point take-off (plan, not run)

Shawn, 2026-11-24: straighten the trunk slowly with the legs until the four fans stand vertical; past a critical lean
the duck tips backward, so the take-off fires at that point or just before it. Script: `a7z_tip_takeoff.py`
(`--dry-run` prints the plan from the newest brain log row; `--go` is a draft that has never run). Model numbers:
`tip_takeoff_statics.py` -> `tip_takeoff_statics.json` (flight-pack manifest, 1823 g, feet flat, run on the Mac mini).

## Result in one paragraph

Move the hips, not the ankles or knees. Every joint turns the trunk 1:1 (0.58 deg per 0.01 rad), but per degree of
straightening the COM moves back 0.84 mm on the hips, 1.40 mm on the knees and 2.02 mm on the ankles, so the hips give
the most trunk rotation per millimetre of the 6.25 to 28.5 mm foot. The model says the fixed stand with the pack square
on the trunk already has the fans vertical (model trunk pitch +0.5 deg, FC +0.9 at the reference) with the COM 0.7 mm
from the back tip. So the take-off starts from a forward pre-lean on the hips (0.10 rad, the FLIGHTPACK_POSE hip),
puts 0.3 to 0.45 of the weight on the fans, and straightens the hips back at 0.01 rad per 1.5 s. With a square pack
the fans reach vertical (FC pitch -1) about 2.6 deg before the predicted tip, so the trigger is "fans vertical"; the
rate trigger is the backup for a pack or body that is not where the model puts it.

## How the legs are commanded live

The running brain (`walk_wired.py` on the A7Z, `/home/radxa/rt/microduck-sim/guide/firmware/mac`) in stand mode takes
joint overrides in model rad from its control file `/tmp/duck_cmd.json`:
`{"mode": "stand", "right_hip_pitch": R, "left_hip_pitch": L}`. `walk_brain.Brain.tick` sets desired = STAND plus the
overrides and ramps to it over 1.5 s (smoothstep) from the present goal; a new override starts its ramp only after the
last one ends, so one override per 1.5 s is the fastest smooth rate. The legs keep KP 400 (the A7Z `stand_pose.py`
has no flightpack entry and `~/duck-stand-body` is absent, so STAND is `STAND_POSE_20261122`: hips +-0.4579, ankles
-+0.408, neck 0.25). The script replaces the file atomically. Hip sign: right = 0.4579 - d, left = -0.4579 + d, where
d > 0 straightens (leans the trunk back) and d < 0 leans forward.

## Numbers

- Trunk pitch per step: 0.01 rad of hip = 0.58 deg nose-up; COM -0.48 mm (model, every start pose tested).
- Rate: 0.01 rad per 1.5 s = 0.38 deg/s; the 0.10 rad pre-lean back to STAND takes 15 s. The backward tip e-folds in
  0.12 s with no lift, 0.17 s at L 0.5 (`sqrt(cz / (g (1 - L)))`, cz 142 mm), so the straightening is quasi-static.
- Pre-lean: hips d -0.10 -> model trunk +6.2 deg forward (FC about -4.9 with a square pack), COM 11.8 mm.
- Lift share L (total thrust / weight, equal on the four fans, FC holding the present attitude): the fitted thrust
  line gives cx - xT = 2.5 x pitch - 1.9 mm (from all three paths, within 1 mm over -11 to +12 deg), so the CoP is
  cx + L (cx - xT) / (1 - L). Forward lean puts the thrust behind the COM and lift pushes the CoP to the toe: the
  forward-tip limit is about L 0.30 at 10 deg forward, 0.50 at 6 deg, 0.75 at 3 deg (try 3 tipped forward from 24 to
  37 % throttle at 10 deg, consistent). At a level trunk the thrust is 1.9 mm ahead of the COM, so lift moves the CoP
  back and the tip comes earlier. Planned L = min(0.45, 0.8 x that limit), L0 0.35 at the pre-lean (0.27 if the legs
  already sag forward, as in the 21:37 row). Throttle estimate L x 52 % (observed hover 51-54 %, MOT_THST_HOVER 0.52).
- Trigger, first of: FC pitch >= -1.0 deg (fans vertical; reference +0.9); FC nose-up rate > 8 deg/s on two
  consecutive 50 Hz samples (the commanded rate is 0.38 deg/s, so this is the tip); model CoP from the live joint
  angles within 1.0 mm of the back tip (the small lead). Then STABILIZE throttle 1650 with level lean until the
  rangefinder reads +2 cm (0.6 s at most), ALT_HOLD at 1500, hold 3 s, descend at 1420, disarm, as `a7z_fc_hover.py`.
- Dry run on the live row 2026-11-24 21:37 (stand, ankles sagged forward, model trunk +3.9, IMU +3.3, COM 12.2 mm):
  with a square pack the trigger comes at hip d +0.03 (20 s into the straightening), CoP still 13.5 mm. With the try-3
  mounting (FC -9.8 at a level trunk) the fans never reach vertical before the tip: the tip-lead trigger fires at
  d +0.07 with the fans about 7 deg nose-down.

## Sequence (`--go`, never run)

1. Checks: brain in stand, torque on, log row under 0.5 s old; FC heartbeat, rangefinder, battery 15.2 V or more,
   roll under 5 deg. Pack offset = FC pitch + IMU pitch (duck_posture sign) is recorded.
2. Pre-lean: hips to d -0.10; after 2.5 s the FC pitch must have moved 3 to 8 deg nose-down (model 5.7), or stop.
3. Arm in STABILIZE at throttle 1100 with the lean target equal to the present attitude every tick (the FC does not
   fight planted feet; try 2 tipped backward levelling a -10 deg stance). Raise throttle to L0.
4. Straighten: one hip override of +0.01 rad every 1.5 s, lift share following the limit above, until a trigger.
5. Take-off and landing as above; legs hold their last goals after disarm; `{"mode": "stand"}` only with the duck held.

## Stop conditions (throttle 1100, forced disarm, legs hold)

FC pitch more than 4 deg nose-down from the pre-lean value (forward tip); roll over 8 deg; pack offset drifting more
than 3 deg from the start (pack moving on the trunk); brain leaves stand or its log is older than 0.5 s; FC heartbeat or
rangefinder lost for 1 s; 45 s since arming; the plan's last step (1.5 mm past the predicted tip, at most d +0.20)
reached without a trigger; Ctrl-C. After take-off: the hover tool's tilt 40 deg, yaw rate 150 deg/s, height 25 cm.

## Open risks

- The pack's pitch on the trunk is not fixed in the records: try 3 read FC -9.8 while the joints were within 0.03 rad
  of the fans-vertical reference (FC +0.9). The model and the IMU agree on the trunk (+3.9 against +3.3 on the 21:37
  row), so the 10 deg is in the pack mounting or under the feet. If the pack sits 10 deg nose-down, straightening
  cannot reach fans vertical before the tip; the take-off then starts with the fans tilted and the FC must rotate the
  body in the air. Measure FC and IMU together before every run (the script stops on a 3 deg drift).
- STABILIZE on the ground with a partial lift share has not been flown on this robot (tries 1-6 used ALT_HOLD, which
  wound throttle to 98 % on the ground); the throttle-to-lift estimate L = thr / 52 % assumes linearised thrust.
- KP 400 legs under the pack: the stand-fixed sim lost every flight-pack stand at KP 400 (the robot has stood held);
  as the fans unload the legs, the joint sag shrinks and the trunk moves by itself, which the measured-pitch trigger
  absorbs but the model plan does not.
- The rate trigger is detection, not prediction: at L 0.45 the tip has grown about 1.4 deg when 8 deg/s is seen, plus
  about 0.1 s of fan spool (thrust_sites lag estimate, not measured).
- The phone remote or another tool writing `/tmp/duck_cmd.json` during the run would override the hip goals.
