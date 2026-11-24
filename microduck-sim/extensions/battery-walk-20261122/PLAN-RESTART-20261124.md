# Restart plan for walking, sit and bend, 2026-11-24, version 3 (for Shawn's approval; nothing launched)

Versions 1 and 2 were attacked by GPT 6.2 Astra (`gpt-consult-20261124/answer_r14.md`) and twice by an independent
reviewer. They rejected: one cause for all three lines, moving the HOME pose, pass lines above what walk61 does, a
short-steps arm built on a misread log number, and a bend target that the head's shape cannot meet. This version
follows those findings. Its own edits have not been reviewed again.

Requirements served: REQUIREMENTS.json R7 (toe-out, short steps, stuttering turns, no backing) and R8 (forehead never
struck on the floor, ends standing, obeys commands after a failed rise, does not fight when lifted).

## What S3 got wrong, and the rule this plan follows

S3 was aimed at a fault of a policy we had already dropped, and none of the owner's complaints about the walk was in
it. Here every arm names the complaint it is aimed at, changes one thing, and has a control that already exists on
disk, so each run says whether that one change helps. A complaint with no measure yet gets its measure first and no
training arm.

## Step 0, before any run (no cost, about 2 h, no robot)

- Robot logs: one step-length counter and one turn-pause measure applied to walk61, b2 and S3. A measure that does not
  separate walk61 from ours decides nothing.
- Sim: walk61, our two stock-body controls, b2 and last night's W0 controls on stance-foot angle and step length, 12
  seeds each. The sim must rank walk61 ahead of b2.
- Sim: start the sit policy from the robot's stuck-rise pose (30 deg, resting on the forehead). The sim rose 15 of 15
  where the robot rose 0 of 2; if the sim gets up from that pose it is missing something, and that is found before any
  sit run is trusted.
- Kinematics, done: the search for a bend that reaches the ball with the forehead off the floor (result in section 2).
- Reward audit by script over complete attempts for each changed term.

## 1. Walking (new stage S4; S3 closes as failed)

Continue from bw-s2c-b2 (the robot's default) for 1000 iterations with b2's own training flags, two seeds per arm, one
change per arm. Control: bw-s3-w0-1 and -2 (b2's recipe continued 1000 iterations, saves at +500 and +1000).
- Arm T, toe-out: add the stance-foot heading cost that already exists in our code (`cmu/finetune/flight/style_terms.py`,
  written after the owner's 2026-11-11 "走路怎么有点外八"). It charges a foot's outward angle only while that foot is on
  the floor, so the leg's swing in a turn is not blocked.
- Arm V, backing: narrow the speed-tracking width from 0.1 to 0.04. Creeping at 0.1 m/s under a -0.4 command drops from
  0.41 to 0.11 of the term.
- Short steps, measured 2026-11-24 afternoon (`walk-measures-20261124/walk_measures.txt`, 184 s of walk61, 16 to 34 s
  per policy of ours): the steps are not shorter (walk61 25 to 32 mm, ours 23 to 33 mm). They are quicker: 2.0 to 2.3
  swings per second per foot against walk61's 1.8, each swing 230 to 262 ms against 288 to 292 ms. Arm A, proposed:
  move the air-time reward's lower edge from 0.125 to 0.18 s so that a 0.29 s swing earns 1.8 times a 0.24 s swing
  (1.4 times today). Pass: swings per second per foot under 1.9 and mean swing over 275 ms on the robot.
- Stuttering turns: no arm yet. Share of turn time spent turning slowly reads 0.22 for walk61 and 0.24 to 0.32 for
  ours; it separates, but by 0.01 to 0.02 for two of ours and on as little as 3 s of data. Long stops do not separate.
  The next robot session records 30 s of turning each way per policy before this measure decides anything.
Not in this round: moving the HOME pose; the robot's brain requires every policy to share one default pose
(`walk_brain.py` 551).

Kill, at both reads (+500 and +1000): 2 or more falls in 12 in a straight or turn test, or straight speed under 0.8 of
the control's at the same age. Arm T also dies when sim stance toe-out is still above 12 deg at +1000.

## 2. Sit and bend (line K, new attempt)

Sit: Pollen's recipe from scratch with last night's re-measured seat (2250 iterations, two seeds) plus one change: a
cost of 1 per tick while the forehead is closer than 45 mm to the floor in sim (the model read 16 mm high in the one
pose with known truth). Control: bw-k1-sit-rt-s1 and -s2 (saves at 750, 1250, 2249). Kill: at 1250 and at 2249 it
ignores more than half of the sit commands, or the forehead is under the line in more than half of the cycles.

Bend. The pose search is done (`bend-pose-20261124/bend_pose_search.txt`, kinematics, 2026-11-24): on this head the
forehead and the beak tip go down together. The lowest beak for a given forehead clearance is 8 mm at 10 mm, 13 at 15,
18 at 20, 28 at 30. The ball is 12 mm, so a bend that reaches it has the forehead 10 to 15 mm above the floor at
best; a bend with the forehead well clear cannot pick it up. Pollen's own held pose has the beak at 31 mm and the
forehead at 19 mm. So the aim is not a large clearance but no strike: today the hold itself sat at 34 mm, and the two
strikes were the overshoot of a 0.25 s drop (model 13 mm, on the floor in reality) and the dip in the rise (5 mm).
Pollen's recipe from scratch (2000 iterations) in two arms against the control bw-k1-bend-p1: arm C puts the robot's
measured ankle stop (1.25 rad, fact `ankle_bend_stall`; the sim's ankles go to 1.37 to 1.43, which holds the sim's
head about 8 mm higher than the robot's) into the training model; arm F is C plus a forehead cost, zero above 20 mm
and rising to 3 at the floor, in every phase, so that an overshoot or a dip is charged where it happens. Kill: more
than 5 falls in 20 at iterations 1000 and 2000, or the forehead under 10 mm in more than half of the cycles at 2000.
The model's head height was 16 mm too high in one deep pose on the robot, which is more than this margin: the sim
cannot promise a clear forehead, and the first robot bends are done over a soft pad.

Brain changes, no training, each rehearsed in sim with an injected failure before the robot:
- after a failed rise the robot accepts Fix Stand, stand-up and walk, and a hand on the head pads while seated stops
  the sit policy from driving the legs;
- the bend hands back to the walker only when the neck is within 0.3 rad of the walker's standing pose; if it is not
  there 2 s after the bend ends, the brain moves the neck there itself over 2 s and then hands back;
- the stops go back to 30 deg and 3.0 rad. They are not widened again.

## 3. How the two earlier problems are overcome

- "Aimed at the wrong thing": each arm is tied to one of his complaints by name; pass lines come from walk61 on this
  body by the same counter.
- "Changed almost nothing and could not tell": one change per arm against a control of the same age, read at the same
  checkpoints, every attempt counted, refusals included.
- "Passed in sim, failed on the robot": step 0 checks that the sim shows each failure the robot showed before a sim
  number may decide anything. Where it does not (backing), the robot decides.

## 4. Reward and model changes, all of them

- Walking T: plus stance-foot heading cost. Walking V: speed-tracking width 0.1 to 0.04.
- Sit: plus forehead-near-floor cost (1 per tick under 45 mm in sim).
- Bend C: ankle stop 1.25 rad in the model (a robot condition, not a reward). Bend F: plus forehead clearance cost.
Nothing else moves. Code to write first, about 3 h: worker options for T and V; a forehead point on the head shell
(top-front corner of `top_head_shell`) and its cost term.

## 5. Evidence

- Toe-out is not forced by this body: walk61 on the same battery body reads R +4.4 / L -4.8 deg (robot 2026-11-22
  18:48, 9 s of forward walking; it fell after 13.9 s). Ours read 11 to 17 deg; the sim shows it too (b2: 19 deg).
- The stance-foot cost has one training run on record (flight effort, `fk-uni-a2`): toe-out came inside its limits at
  every load, from 18 to 22 deg before. That run failed on step width and falls, and has no robot result.
- Speed is not a gap to walk61: both read 0.111 m/s under 0.25 by leg odometry. No speed line is set above walk61.
- Backing: b2 0.03 m/s on the robot but 0.10 m/s in sim, and walk61's reference is one 1.9 s press on the old body.
  The sim does not show this failure; arm V is judged on the robot only.
- Sit: Pollen's recipe states that the head may be used as a third support and has no fall termination
  (`microduck_sitstand_env_cfg.py` 14 to 18, 224 to 227). The sim showed our sit's 31 to 38 deg dive before the robot.
- Bend: the reward pulls the beak tip to floor height and measures nothing else on the head; the forehead is 11 to 38
  mm lower than the beak in the logged poses (`robot-logs-20261124/head_point_check.py`). The robot's ankles stopped at
  1.2 to 1.3 rad today, as on 2026-11-01. Static torque at the bend pose is 0.186 N m against 0.538.

## 6. Expected result

- Walking T: stance toe-out in sim from 19 deg to under 8; on the robot under 8 deg per foot (walk61 on this body: 4.4
  to 4.8). My odds: 7 in 10.
- Walking V: travels backward over floor marks in every backward press, more than b2 in the same session. Odds: 1 in 3.
  If not, the finding is a sim-to-robot gap in backing, not a reward question.
- Every walking arm: no fall in the fixed routine; action jumps and yaw steadiness not worse than b2 (6.6 per s,
  17.6 deg/s). Short steps and stuttering turns are not claimed fixed by this round.
- Sit: 5 of 5 sit-and-rise cycles on the robot at the default stops, forehead clear throughout, stands 10 s after each
  rise and takes the next command. Odds: 1 in 3. Either way the reads say which of hold, way down and rise fails
  without the head.
- Bend: 5 of 5 on the robot without a forehead strike on the way down or in the rise and without a fall after
  hand-back; the forehead passes within 10 to 20 mm of the floor by geometry. Odds: 1 in 2.
- Brain changes: after an injected failed rise, Fix Stand works and a gripped robot goes quiet. Not dependent on
  training.

Cost and time: walking 4 runs about 3.6 USD, sit 4, bend up to 6, reads 2; cap 18 USD of about 110 or more left. About
7 h from the go to robot candidates; the robot session with the owner is about 40 min. One round: a line that misses
is not retried with another reward; it comes back with its reading.
