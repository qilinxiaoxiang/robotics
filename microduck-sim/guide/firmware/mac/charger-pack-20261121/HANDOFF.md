# Charger pack back on, 2026-11-21: handoff

Shawn swapped the battery backpack for the charger pack at about 13:50 EST. Since then the duck tips forward in both stands, and right turns in place are weak. Left turns are normal. Neither problem is solved. This file lists what the robot runs now, what was changed and measured, and what to do next.

Current facts live in `microduck-sim/CURRENT-STATE.json` and faults in `microduck-sim/FAULTS.json` (check with `python3 microduck-sim/faults_check.py`). Read those before acting on anything below.

## What the robot runs now

- **Brain:** the default runtime, started with `~/duck-run.sh <suffix>` on the A7Z. It uses the code in `~/rt/microduck-sim/guide/firmware/mac` and the original models (walk61 md5 2b68446b, stand61 md5 275af7d3, both under runtime-overlay). It runs with `--supply bench`, and `~/duck-policy` is absent. The newest run is `app1121-14xxxx`; its log is under `~/duck-logs/`.
- **dock-stage:** the code in `~/dock-stage/` (Michael's pick-and-rise patch) is no longer running. Another session (Micro Duck 项目进度与模型训练) started it at 13:55. Its `dock_watch.py` may still be running.
- **Fixed stand pose:** `guide/firmware/pi/stand_pose.py` has neck_pitch 0.25 and `ANKLE_BACK = 0.060`: the right ankle goes 0.06 rad more negative and the left ankle mirrors it, which tilts the whole body back. With this pose the robot stood level (gravity x -0.01). Copies on the A7Z: `~/rt/.../pi/` and `~/dock-stage/.../pi/`. The neck cannot go past about 0.35 because it presses on the saddle.
- **IMU pitch trim:** back at the original `IMU_PITCH_TRIM_DEG = 4.0` in `guide/firmware/mac/walk_brain.py` and on the A7Z. It was 1.0 from 14:18 to about 14:30 and -1.0 for one test. Shawn: "和俯仰也根本无关".
- **Zero offsets:** `~/duck-zero-offset.json` is unchanged and still loaded: left hip roll +5.5, right hip roll -3.5, head roll -3.5, head yaw -5.

## What was fixed today

- **Neck servo ID12 reset to factory settings.** Fixed with `rescue_factory_servo.py --id 12`; the scan then showed 15/15. This was the cause of the 39 Hz brain loop and the dead Fixed stand at 13:50: the brain's sync read also lost ID13 and ID14, so it refused torque. Recorded in `FAULTS.json` as `servo-factory-reset`, third occurrence.
- **SERVO-RESCUE.md** claimed that stopping the brain turns torque off. That is wrong: a stopped or restarted brain keeps the servos' torque and last goals. Corrected in `guide/firmware/pi/SERVO-RESCUE.md` and added as the fact `brain_restart_keeps_torque` in CURRENT-STATE.json. The team-repo copy `microduck_rl/cmu/pi/SERVO-RESCUE.md` is edited but **not committed**.

## Open problem 1: forward lean

**Cause (supported).** The centre of mass sits further forward than in the battery period. The goal ticks and measured ticks of the Fixed stand joints are identical on 11-02, 11-04 and today, yet the trunk reads x -0.01 to -0.11 then and +0.13 to +0.16 now. The balanced stand shows the same shift: stand61 sends the same goals, and the trunk reads +0.06 to +0.09 against -0.01 to -0.05.

**What moved it, from model masses:**
- The charger box is about 63 g at x -55 mm. The battery backpack is about 101 g at x -61 mm. The swap removes about 38 g from further back, which moves the COM about 2-3 mm forward.
- The 11-11 camera cable change removed about 10-15 g of rear mass.
- The V1.35 saddle is working loose ("鞍座一直往下掉"), and its front edge is likely what the neck now hits.
- The V4 saddle (release V1.42) has not been printed or fitted.
- On 10-26, 1 mm of COM shift was enough to tip the open-loop stand.

**No software cause.** A full comparison found nothing that moves pitch: stand pose, pitch zero offsets, KP values, models, hold file and yaw trim all match the working period.

**Applied.** `ANKLE_BACK 0.06` (Fixed stand level). The pitch-trim change was reverted.

**Not verified.** Switching from Balanced stand to Fixed stand fell at 14:08 under dock-stage. During the 2 s ramp the ankle and neck goals moved 40-60 ticks, the measured positions did not move, currents stayed at about 20 mA, and the body tipped forward. This switch has not been retested on the default brain with the ankle pose.

## Open problem 2: right turn in place is weak

**Measured on the robot today.** Each line is a 3 s turn at vtheta ±0.5, driven with `turntest.py` (below).

- **Trim 4 (dock-stage and app runs):** right about -1 deg/s, left about +18 deg/s. The turn input was pinned at -1.25 for 74-86 % of the ticks.
- **Trim 1:** right -22 and -36 deg, left +52 deg.
- **Trim 1 with the zero-offset file disabled:** right -26 and -5 deg, left +54 deg, and the last trial ended in a stop to stand. Worse, so the file was restored.
- **Trim -1:** the policy leaned too far back (gravity x 0.36-0.40) and the robot fell. Reverted.

**For comparison, 11-20 on the battery pack:** right turns made -22 to -23 deg/s (run app1120-ours55b).

**Ruled out:**
- **The charger lead.** Shawn lifted it and the right turn still failed. Hanging the lead is not the fix.
- **The brain passing the command badly.** The policy receives the full right command.
- **Hip yaw travel.** ID5 and ID10 positions and goals in right turns match 11-20 within about 10-20 ticks. Nothing blocks the leg.
- **The policy itself.** Same walk61, same hip-yaw actions as 11-20.

**Ruled out by Shawn: pitch.** "和俯仰也根本无关". Trim 1 measured a little better than trim 4, but the asymmetry stayed, and trim -1 fell. The forward lean is not the cause of the weak right turn; do not tune pitch for it.

**What still differs in the turn (unexplained).**
- Left hip pitch carries 62 mA against 33 on 11-20, and left knee 186 against 131 (mean |current| in right turns). The left leg carries more of the load in a right turn than it did on the battery pack.
- Together with the left outer-edge stance (problem 3), this points at the left/right load split and the roll side, not pitch. Untested.

**Sim.** On the current model (Mac mini `/tmp/yawsweep1121`, `/tmp/spinsweep1121`), shifting the COM 8 mm forward or 4 mm sideways leaves both turns at about ±165-170 deg. A steady 0.015 N m leftward torque does reproduce the asymmetry. The current sim model is the battery backpack, not the charger pack, so it has not tested the real mass layout.

## Open problem 3: left foot on its outer edge

This is `stand-leans-left-on-left-outer-edge` in FAULTS.json. Mechanism H7: walk mode holds the hips wider than the 3.7 deg at which the soles lie flat. The hip-roll zero offsets (+5.5 / -3.5) counter it. They were disabled for one test at about 14:21 and restored at once. Shawn saw the outer-edge stance again around then. Whether it persists with the file restored has not been checked on a standing robot.

## Next steps, in order

1. **Robot upright.** The duck is face down. Shawn lifts it. The brain needs no restart, and restarting never drops torque.
2. **Build the charger-pack sim model.** Swap the battery backpack in the mass manifest for the charger box, with sourced mass and position (`microduck_rl/cmu/model/current.json`; procedure in `microduck-sim` AGENTS rules). Check it against today's stand readings (x +0.13 to +0.16 at neck 0.25 with NEUTRAL legs). Then rerun the right/left spin sweep on it. This tells whether the mass layout alone explains the weak right turn, which the battery model cannot.
3. **Feet on a standing robot.** Recheck the left outer edge with the offset file loaded, using foot or leg currents and the hip-roll positions.
4. **Retest Balanced to Fixed stand switch** on the default brain with `ANKLE_BACK 0.06`.
5. **Hardware.** Re-seat or replace the saddle (V1.42 / V4), then recheck neck clearance and stand reading. Fix how the charger box sits; the Dual Lock back plate is not fitted.
6. **Do not** tune the pitch trim for the turn (Shawn ruled pitch out; -1.0 fell). Do not raise `SPIN_TURN_MAX` past 1.25 (on 11-01, inputs of 1.5 and above gave about 0 deg/s and preceded two falls).

## Tools and data

- **Turn test (drives the robot):** `python3 turntest.py -0.5 0.5 -0.5` in this folder. It writes walk commands to `/tmp/duck_cmd.json`, waits, copies a log slice and prints the degrees turned. Shawn has allowed agents to drive the duck for these tests ("你可以操作鸭子自己试").
- **Log slices and the analysis agents' scripts:** `/private/tmp/claude-501/-Users-xiangzheng--claude-spares-spare-Chfqvl/ede45c3d-7502-4555-aeb5-4e84e5281bdc/scratchpad/` (`stage.jsonl`, `app.jsonl`, `y.jsonl` = 11-20 battery, `logs/`, `ep/`). The scratchpad can be cleared; the A7Z keeps the full logs under `~/duck-logs/`.
- **Commits today:** 69c84343, 334c89a5, 4f84e5a5, 20f02d21, d0767c5b (stand pose and fault records); a996c121 (torque fact and rescue guide); 6a053ae5 (pitch trim 1.0, now reverted); 53a8e679 (spin-stall occurrence). Not pushed.
- **FAULTS.json caveat:** the 53a8e679 entry blames a leftward torque, probably the lead. Shawn's lift test refuted the lead, so that entry needs correcting.
