# Robot session 2026-11-24 13:04 to 13:13: walking (S3 wh-2), sit, bend

Owner's report (13:1x): S3 walking shows no real difference from yesterday's b2 (toe-out, short steps, stuttering
turns, backing worse); sit hits the head on the floor, the rise tips forward onto the head, the robot sits back,
ignores every command including Fix Stand, and struggles when lifted; bend hits the head going down and again
during the rise.

Policy set on the robot: `/home/radxa/policies/bw-s3-wh2-skills` (walk61 and stand61 = s3-wh-2 model_5999,
sitstand61 = sit s2r model_2249, groundpick61 = bend model_1999), brain options `--hard-max-action-sit 4.5
--max-tilt-sit 45`. Logs copied from the A7Z into this folder (not committed): `duck_wired_log_deploy1124-130450.jsonl`
(13:04:53, 495 s), `duck_wired_log_day1124-skills.jsonl` (12:59 bend block), `duck_wired_log_app1124-125633.jsonl`.
Times below are seconds from the first row of the 13:04 log. Scripts: `timeline.py`, `trace.py`, `pose_replay.py`
(forward kinematics of the current model battery-v2m5-w918-20261123 in the logged pose), `check_hipyaw.py`,
`walk_compare.py` (helper agent, S2 scripts reused).

## 1. Walking: S3 wh-2 against b2 (yesterday 22:58)

Each line: what the owner sees, S3 wh-2 today against b2 yesterday, and the reading.
- Toe-out, hip yaw on straight presses (walk61: L -3.7 / R +1.4 deg): L -16.3 to -17.6 / R +15.1 to +15.9 against
  L -11.2 to -12.2 / R +13.6 to +14.5. Worse by about 5 deg on the left.
- Steps per second on straight presses (each knee's swings counted): 4.28 against 4.35. Same.
- Knee swing range, right / left: 0.70 / 0.40 rad against 0.67 / 0.56 rad. Left step shorter, more uneven.
- Forward speed by leg odometry at command 0.25: 0.110 against 0.119 m/s. Same.
- Turn in place, share of time paused / mean rate at command 28.6 deg/s: 0.19 / 32.3 deg/s (3 presses) against
  0.17 / 37.4 (4 presses). Same.
- Backward at command -0.4, leg odometry: +0.016 m/s, no backward travel (2 presses, 16.7 s) against -0.033 m/s
  (3 presses, 11.3 s). Worse; neither backs up properly.
- Straight steadiness, action jumps per s / slow yaw-rate sd: 6.31 / 17.1 deg/s against 6.59 / 17.6. Same.

The helper's step-rate line (2.38 against 3.93 Hz from s2-b1/feel.py) is a detector artefact: with the left knee
swinging 0.40 rad against the right's 0.70 it catches every second step. Counting each knee gives 4.28 against 4.35.
Leg odometry assumes no foot slip and under-reads; only the sign and the comparison are used.

Cause on the training side: stage S3 changed one thing, the way a press begins (after a quiet stand, through the
brain's command path, with phone head poses). Its question is start reliability; its written prediction said the
steadiness line would be missed. No term in S3, S2 or S1 acts on hip yaw, step length, turn rhythm or backward
tracking, and all six policies our training has produced (S1 seed 2, b2, a1, a2, b1, wh-2) toe out 8 to 16 deg more
than walk61. That is a property of the recipe on this body, not of a seed. The start routine S3 is judged on was not
run today.

## 2. Sit (two attempts, 134 s and 282 s, identical)

Trace of attempt 1 (`trace.py ... 133.5 148`):
- 134.3 to 135.0 s, preparation (flag 0): the trunk already leans 12 deg forward.
- 135.07 s, flag 1. By 135.30 s: trunk pitch +32 deg, neck driven from +0.10 to -1.32 rad (stop is -1.57), largest
  action 3.58 rad. In that pose the model puts the centre of mass 26 mm past the toes and the head's lowest point 8 mm above the
  floor: the policy sits down by diving forward and catching itself on the head while the knees fold (1.3 rad by
  135.86 s). Seated and quiet from 136.1 s.
- 138.45 s, stand-up (flag 0): knees straight by 138.98 s (leg current 3.5 A), then the trunk pitches to +30 deg with
  the neck at -1.45 rad, right knee 0.73, left 0.01, and nothing moves for 3.4 s (pitch rate 0.00). The model puts
  the centre of mass 72 mm past the toes in that pose, so the robot is resting on its head; the model's own head
  height there is +16 mm, which is how far the model's head-to-floor reading is optimistic in this pose (head
  geometry, IMU pitch trim or foot roll, not separated).
- 142.45 s: `sit: RISE FAILED, not up 4.0 s after the stand-up command (knees 0.73 rad, pitch rate 0.00 rad/s, tilt
  30.3 deg); sitting back down`. Attempt 2 (285.6 s): the same pose, 28.4 deg, knees 0.72.

Why it then ignores everything: `walk_brain.py` route(), written 2026-10-29: after a failed rise the brain stays in sit
mode with flag 1 and returns `{"mode": "sit"}` for every command except monitor, until `{"mode": "sit"}` is written
again. Stand at 158.6 s, walk at 175.8 s, stand at 181.1 s and groundpick at 186.5 s were all swallowed; the phone
shows nothing. Lifted by hand (about 187 to 201 s, head pads read a grip), the sit policy is still running with flag 1
and keeps driving the legs toward the seat. Only torque off (monitor, 201.5 s) ends it.

What the sim said before the robot: s2r model_2249 read peak tilt 31 to 38 deg and largest action 3.48 to 4.03 rad
(`k1-launch-20261124/reads.txt`), against 10 to 11 deg for Pollen's sitstand61 on the old body. The robot did exactly
that (32 to 34 deg, 3.58 rad). The descent is not a sim-to-robot gap; the motion itself was accepted by widening the
stops from 30 to 45 deg and 3.0 to 4.5 rad. No head-to-floor reading was taken for the sit. The rise is a gap: sim 3
of 3 and 15 of 15 hand back, robot 0 of 2.

## 3. Bend (12:59 block: 1 attempt; 13:04 log: 3 attempts)

Trace of attempt at 225.5 s (`trace.py ... 225.2 234.5`):
- Descent: phase advances 0.25 per s, but the policy is fully down at phase 0.10: knees 1.1 to 1.2, ankles 1.2 to 1.3,
  neck -1.29 rad within 0.25 s of the command, trunk pitch peaking at +25 deg (model head height +13 mm there, +34 mm
  in the quiet hold at +17 deg). A drop, not a paced bend. The hips barely flex (0.27 / -0.12 rad against Pollen's
  held pose 1.15 / -1.19): it is a deep squat with the head thrown down.
- Rise: knees straight at phase 0.57, then a second dip at phase 0.63 to 0.70 in every attempt (231.24 s: pitch rate
  +2.8 rad/s, pitch +21 deg, knees back to 0.5 to 0.6, neck commanded to -1.60, past its stop; 266.4 s: the same).
  Model head height +5 mm at 231.3 s. That is the second head strike.
- Hand-back: walk_wired.py hands over at phase 0.9 (GP_DONE_PHASE). At that moment the neck is still at -1.3 to -1.4
  rad. The walking policy then swings the head up in one move: at 232.4 s its action exceeded 3.0 rad in 3 of 10
  ticks, the brain stopped to fixed stand and the robot fell (roll 56 deg at 232.8 s). The 12:59 attempt fell the
  same way 0.2 s after hand-back. Attempts at 267.5 and 275.7 s survived the hand-back (leg current peak 3.8 A).
  So 2 of 4 fell after hand-back, 4 of 4 struck the head.

Sim read before the robot: "mouth lowest 2.75 to 3.1 cm". That read measures the site `mouth_tip`, the tip of the
closed beak (`guide/firmware/mac/brain_sim_check.py` line 1240). The mouth is not what strikes. The owner, 2026-11-24:
"最低的是额头，磕地上的时候都是额头磕在地上" and "下颌就是嘴". `head_point_check.py` on the logged poses agrees: the
lowest point of the head is on the mesh `top_head_shell`, at its top-front corner above the eyes (the forehead), 44 to
49 mm above the beak tip in the head's own frame. Heights above the floor, beak tip / forehead: sit dive 135.30 s 33 / 8
mm; stuck rise 140.0 s 49 / 16 mm; bend descent 225.95 s 40 / 13 mm; bend hold 228.0 s 45 / 34 mm; rise dip 231.30 s
43 / 5 mm. With the neck folded to -1.3 to -1.6 rad the forehead points at the floor and the beak stays 10 to 38 mm
above it, so a 3 cm beak reading and a forehead on the floor are the same pose. "Head lowest point" in sections 2 and 3
is this forehead point; an earlier version of this file called it the jaw because the model hangs the whole head shell
on a body named jaw_soft. The one pose with known truth (section 2) shows the model reads at least 16 mm high.

## 4. Common cause for sit and bend

The body's centre of mass stands 6.1 mm ahead of the heel (Pollen's body: 18.8 mm, `k1-launch-20261124/retarget.txt`).
Pollen's recipe, unchanged, has no cost on head-to-floor distance, on trunk pitch in the sit, or on speed of the
descent. On this body the cheapest way it found not to tip backward is to throw the trunk and the neck forward and
use the head as a counterweight and a third support. The reads counted completed cycles and falls, not head height,
descent time or peak tilt against the official motion, and the one number that showed the problem (tilt three times
the official) was answered by widening the brain's stops.

## 5. Not done in this session

No brain change, no training launch, no second S3 seed. Tests that would separate the open points: (a) head height
and centre of mass along the sit and the rise in the existing sim rehearsal traces, with the forehead (lowest point of the head shell) as the measured
point and a 16 mm allowance; (b) today's start routine for S3, which is the stage's own question.
