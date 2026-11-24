# Restart plan for walking, sit and bend, 2026-11-24, version 5 (for Shawn's approval; nothing launched)

Versions 1 and 2 were attacked by GPT 6.2 Astra (`gpt-consult-20261124/answer_r14.md`) and twice by an independent
reviewer. They rejected: one cause for all three lines, moving the HOME pose, pass lines above what walk61 does, a
short-steps arm built on a misread log number, and a bend target that the head's shape cannot meet. This version
follows those findings. Its own edits have not been reviewed again.

Version 4, 2026-11-24 evening, after the owner's three points on version 3: the sit section now starts from the rise
(joint-level trace and the sim's own stuck rises), the bend section is rewritten from the official bend's robot logs
(a hip fold, not a squat), the walking section drops the step-rhythm arm on his words and adds a turn arm from the
reward's own arithmetic on robot turns. GPT round 15 covered the turn and step questions only
(`gpt-consult-20261124/answer_r15.md`); the sit and bend rewrites have had no outside review.

Version 5, 2026-11-24 night, after the owner asked why the odds were 1 in 3 and whether Pollen's own adjustments can
be followed. Pollen's development history (`pollen-recipe-history-20261124/timeline.md`) and a review of last
night's runs (`k1-review-20261124/runs.md`) changed the sit and bend section: the one-round reward changes of
version 4 are replaced by a ladder (section 2, "The ladder"), the bend pose target (arm H) is withdrawn because Pollen
tried pose following and abandoned it, and the odds in section 6 are restated per step. Walking is unchanged.
GPT round 16 on the ladder: `gpt-consult-20261124/brief_r16.md`, `answer_r16.md`. Its points, checked against the
repo and taken into the ladder below (marked "r16"): the stock baseline shrinks from six runs to one per skill; the
35 falls of Pollen's sit in our read come from a mismatched test (the shipped actor is stage 1, `jngaedcs` at 1250,
and the read ran the stage-2 schedule with seated head jerks and kicks, `sim_inputs/bw-k1-reads-j/commands.json`);
the walking ramp cannot be reused as it is (its ends are the 918 g body and the flight pack, `cmu_asbuilt.py` 179);
the 1.25 times audit rule is cut (a clearance-only cost can reach at most 9.14 / 8.21 = 1.11 against the standing
walker); the forehead cost of version 4 was too small (0.035 to 0.062 per s on the four robot strikes, against the
0.309 per s by which the squat leads the fold).

Version 6 note, 2026-11-24 late evening. Michael Lin's walking policy rcn030_w918 (frozen walk61 with a 6 deg pitch
trim, plus a learned correction capped at 0.30 rad per joint; `michael-compare-20261124/recipe.md`) is on the robot in
the walk and stand slots; on the robot it matches walk61's steadiness where S3 does not
(`michael-compare-20261124/robot_numbers.txt`). Consequences:
- Walking: section 1 (arms T, V, R on our from-scratch line) is on hold. The next walking stage extends his recipe
  (backward, long walks, turns at 0.5 rad/s) on the frozen base; its sheet follows the read of the owner's evening
  test (`michael-compare-20261124/robot_test_evening.txt`).
- Sit and bend: one read is added to K-A and decides the route. Frozen sitstand61 and groundpick61 on the 918 g body
  with a fixed pitch trim swept from 0 to 10 deg (his wrapper with the correction at zero), 32 runs per trim, in a
  read without training disturbances; no training, about 0.3 USD. For walk61 the same sweep took falls from 19 of 32
  to 0 before any training. If a trim carries most cycles through, K-B and K-C are replaced by a capped correction
  trained on the frozen base (needs only the exported actors; `michael-compare-20261124/residual_for_skills.md`); the
  cap keeps the official hip fold, since the squat is 0.7 to 1.1 rad away from it. If no trim helps, the ladder
  stands as written. Known limits: the seat retarget needs -0.357 rad at the ankle, over a 0.30 cap; no capped
  correction on a sit or bend policy is on record anywhere.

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
- Sim: the four forms of the turn term (`walk-measures-20261124/turn_press.py`) on walk61 and b2 turning in place. The
  sim must show b2's larger yaw swing inside a step; if it does not, arm R is judged on the robot only.
- Sit, done from last night's files: the sim does show the rise ending on the forehead (11 of 88 rises, section 2);
  the "15 of 15" came from rehearsals that replay one start. Still to read: the same policy with the trunk-pitch
  reading offset by +4 and -4 deg, to see whether that is why the robot did it 2 of 2.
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
- Short steps: no arm. Measured (`walk-measures-20261124/walk_measures.txt`): the steps are not shorter (walk61 25 to
  32 mm, ours 23 to 33 mm), they are quicker (2.0 to 2.3 swings per second per foot against 1.8). Owner, 2026-11-24:
  "如果只是步子快，没有什么问题，只要不要踉跄就行。如果有稳定性覆盖，步子快一点没什么问题。" The air-time arm proposed
  earlier is withdrawn; staggering is covered by the steadiness lines every arm must hold (below).
- Arm R, stuttering turns: score the turn on the yaw rate alone. As trained, the turn term is one exponential over the
  yaw error and the roll and pitch rates together, per tick, width 0.5. Evaluated on the robot's own turn presses
  (`walk-measures-20261124/turn_press.txt`, medians per press): it pays walk61 0.27 to 0.32 and ours 0.22 to 0.31, so
  it cannot tell his good turn from ours; the rocking of every step (roll and pitch rate 0.8 to 1.1 rad/s rms) drowns
  the yaw part. The yaw part alone pays walk61 0.64 to 0.65 and ours 0.44 to 0.54. What differs on the robot is the
  swing of the yaw rate inside each step: 0.62 to 0.65 rad/s for walk61, 0.79 to 0.97 for ours, around a 0.5 command.
  Arm R takes the roll and pitch rates out of the turn term (they keep their own cost, `body_ang_vel`), nothing else.
  Two forms were measured and dropped: a narrower width (Pollen's own note in the walking config: a tight per-tick
  tolerance on the head made run 5yay13u4 stop walking), and a 0.5 s average with width 0.1, which GPT round 15
  preferred but which does not separate b2 from walk61 press by press (0.77 against 0.78). Stalls of 0.25 s or longer
  do not separate either (walk61 1.5 per 10 s, b2 1.3, S3 1.0).
  Pass on the robot, 6 presses of 5 s each way: yaw-only score per press at 0.60 or more and yaw-rate swing inside a
  press at 0.70 rad/s or less. Extra kill: roll and pitch rate rms in sim above 1.2 times the control's.
Not in this round: moving the HOME pose; the robot's brain requires every policy to share one default pose
(`walk_brain.py` 551).

Kill, at both reads (+500 and +1000): 2 or more falls in 12 in a straight or turn test, or straight speed under 0.8 of
the control's at the same age. Arm T also dies when sim stance toe-out is still above 12 deg at +1000.

## 2. Sit and bend (line K, new attempt)

### The ladder (version 5; replaces the runs described under "Sit" and "Bend" below)

What the two reviews found:
- Pollen reached both skills by iteration, not by one lucky run. Ground pick: 49 commits on the recipe file from 2026-03-04 to 07-28, 13 failures
  recorded from play or the real robot (head on the floor, faceplant, a rise that did not transfer to the robot). Sit:
  three failed runs (hop, back-flop, "head-plank"), then a rebuilt recipe that once "stalled in a head-down forward
  fold". Their playbook says to expect 2 to 5 rounds per skill (`microduck_rl/AGENTS.md` 92 to 241).
- Their final recipe is tuned to their body. In our sim their bend on their body folds at the hips and falls 0 of 20;
  on ours it falls backward 20 of 20 before folding. Their seat holds open loop 18 of 20 on their body, 3 of 20 on
  ours; our re-measured seat still tips 9 of 20 from the training reset (the knee was never swept, which was Pollen's
  own fix).
- We never trained either recipe on Pollen's body with our code (`skill_worker.py` 67 accepts only our body). So it is
  not known whether last night's failures come from the body, from our robot conditions, or from our pipeline.
- The squat was predicted before the run: on our body a scripted squat earned 1.034 of the official fold, standing
  still 0.84 (`k1-launch-20261124/audit-a/gp_pollen.json`; the two terms that pay the bend itself are 1.5 of 9.1 per
  s). The recipe has no term that prefers a fold to a squat; on our body the fold falls backward, so the squat wins.
- Version 4's bend arm H (a pose target) is what Pollen tried on 2026-07-24 and abandoned on 07-27: it pushed the
  head into the floor and struggled to rise. Our own bend4 with pose terms fell 60 of 60. Arm H is withdrawn.
- One gain from last night is on record: the re-measured seat raised rises that end within 30 deg from 6 to 20 of 100
  to 22 to 43 of 100. The forehead rest stayed (peak tilt median 31 to 32 deg in every save).

Steps. Each has one question, and its answer names the next step.
- K-A, reads from files on disk and holds of fixed poses (free to about 0.5 USD, about 3 h):
  - why Pollen's own sit on Pollen's body falls 35 of 100 in our sit read (`k1-launch-20261124/reads.txt` 08:25). Until
    that is explained the read cannot be the exam. r16: replay that actor on Pollen's body from identical starts at
    its own stage-1 schedule and at the stage-2 schedule the read used, falls binned by stand, descent, seated hold,
    rise and after hand-off (one read, about 0.1 USD). Clean stage-1 rises mean the read was the fault and the
    actor is a sound donor; failed ordinary rises mean the read's command, reset or hand-off is fixed first;
  - the seat on our body swept over knee, hip and ankle, held from the training reset, judged by tilt; target 19 of 20
    (Pollen's rule: 95 to 100 %, "verify tilt, not z");
  - fold against squat priced term by term on our body.
- K-B, baseline on Pollen's 737 g body with our code (needs a stock-body option in the sit and bend worker; the
  walking worker has one). r16: one seed per skill under official conditions (sit 1250 + 1000 iterations, bend 2000),
  each save read under both condition sets: 2 runs, about 4.3 USD. A second seed only after a miss, together with a
  configuration comparison. If Pollen's full sit checkpoint can be fetched (wandb run ids in
  `docs/sitstand_policy.md`; needs the owner's word for the download) it replaces the sit run as the donor. A save
  that works only under official conditions is first tested frozen, with the condition groups switched one at a
  time from paired starts, before any retraining. Read: hip fold or squat, forehead clearance, every commanded cycle
  counted as refused, head contact, failed rise, fell or stood.
  - works under both conditions: the body is the cause; go to K-C;
  - works only under official conditions: one of our 8 condition changes is the cause; bisect them (K-B2);
  - fails under official conditions too: our pipeline differs from Pollen's; compare with their runs (wandb ids in
    `docs/sitstand_policy.md`) before anything else.
- K-C, move the body, not the reward: continue K-B's full checkpoints while the body ramps from 737 g to 918 g (mass,
  centre of mass, inertia; the mechanism exists for walking, `mdp.py` `pack_mass_ramp`), with the read at each quarter
  of the ramp. Either the fold and the clean rise survive to our body, or the read says at which body they break.
  r16: bend first (its problem is the entry: on our body the fold tips backward before the trunk is forward); for
  the sit the seat sweep of K-A comes first, since a ramp toward a seat that tips 9 of 20 keeps the fault. The
  walking ramp runs from the 918 g body to the flight pack, so the stock-to-918 g ends are new code, and each end is
  checked against the skill model before use: joint limits (our model stops the ankle at 1.36 rad, the stock fold
  reached 1.40 in sim), contacts, inertia per link, and the donor's own rollout. Budget 500 to 1000 iterations over
  four overlapping body ranges, then 250 to 500 at exactly 918 g; each read also rechecks the previous body. Control:
  the same donor continued directly on 918 g.
- K-D, reward changes on our body, only for what K-B and K-C leave open, one per run against a control, in Pollen's
  style: state-based costs (forehead clearance in every phase), no pose or keyframe targets. Each change is priced
  first on matched cycles of saves we hold (bend 1500, 1999 and the donor): a run starts only when the change turns
  round the lead of the unwanted motion (the squat leads the fold by 0.309 per s) by more than the sampling spread.
  r16: the forehead cost is sized on the summed shortfall over a cycle, calibrated at a pose with known contact;
  a squat that reaches the pick-up position, holds with steady feet, keeps the forehead clear and hands back cleanly
  is accepted. Not in the first round: a slower rise curriculum (stuck rises exist at 1249, before that penalty
  starts at 1500), head-load termination, spawns at the 10 deg state (13 of 14 rises from there succeed).
- Robot: only a save whose sim read, with every commanded cycle in the count (a refusal to sit is a failure), shows
  0 of 100 cycles with head contact (sit) or a bend with the forehead above the official bend's clearance and the
  neck up at hand-back, each followed by a 10 s stand under the real walking policy. Today's two robot trials would both have been stopped by
  this rule (11 of 88 rises on the forehead; the 1999 bend save was already a squat in sim).

Sit. The rise is the main fault. Owner, 2026-11-24: "现在起身会用头顶住地面：前倾以后，先站起来，再前倾用头顶住地面，
然后再回复回坐姿，并且再也起不来了。这比坐下那一次磕头还要更严重。"
What happens, joint by joint (`rise-analysis-20261124/rise1.txt`, `rise2.txt`; both attempts alike):
- 0 to 0.53 s after the stand-up command the knees straighten; the trunk is then 9 to 10 deg nose down.
- 0.57 to 0.71 s: the policy itself drives the neck to its stop (it asks for -2.8 rad; the stop is -1.57) and flexes
  the hips. The robot is not falling against its commands, it is carrying them out.
- 0.74 to 0.87 s: the trunk dives from 16 to 34 deg at up to 5.4 rad/s and stops on the forehead.
- After that the policy holds right knee 0.71, left knee 0.01 and the neck on its stop; every leg joint is within 0.03
  rad of its goal except the right hip (0.29 rad short at 105 mA); the legs draw 0.34 A in total. It rests there and no
  longer tries to get up. No servo stalled and no torque limit was reached (peaks 1.13 to 1.28 A against 1.75 A).
- 4 s after the command the brain declares the rise failed and sits the robot back down (rule of 2026-10-29), then
  swallows every later command. That is the "never gets up again".
The same end is in last night's sim read of this policy (`rise-analysis-20261124/sim_rise_2249.txt`): of 88 seated
rises, 68 stood, 11 ended resting on the forehead with the right knee bent 0.5 to 0.9 rad, 3 fell. The read counted
"69 of 100 cycles hand off" and the 11 were never looked at. So resting on the head is a move the policy learned: the
recipe allows the head as a third support, charges nothing for it and has no fall ending. Not explained: the robot
did it 2 of 2 where the sim did it 1 in 8, and the robot's trunk pitch at 0.55 s (8.7 to 10 deg) is where the sim
stood up 13 of 14 times.
Version 4's run, now step K-D's first candidate for the sit and not started before K-A to K-C: Pollen's recipe from
scratch with last night's re-measured seat (2250 iterations, two seeds) plus one change: a cost of 1 per tick while the forehead is closer than 45 mm to the floor in sim, in every phase, the rise
included (the model read 16 mm high in the one pose with known truth). Control: bw-k1-sit-rt-s1 and -s2 (saves at
750, 1250, 2249).
Reads at 1250 and 2249, 100 cycles under robot conditions, once as is and once with the trunk-pitch reading offset by
+4 and by -4 deg (the robot's untested IMU trim): every rise is counted as stood, on the forehead, or fell.
Kill: more than half of the sit commands ignored, or more than 2 of 100 rises on the forehead in any of the three
reads, or the forehead under 20 mm at any moment in more than 5 of 100 cycles.
Pass on the robot: 5 of 5 sit-and-rise cycles in which the trunk never passes 20 deg, the brain's rise check passes
within 2 s of the command, and the robot stands 10 s and takes the next command.

Bend. Owner, 2026-11-24: "弯腰我不认为会找不到。因为其实官方就行，现在我们在身后背了一个更重的背包，理论上更容易避免
磕头。" He is right, and the earlier version of this section was wrong on two points: it assumed the beak tip must come
within 6 mm of the floor for a 12 mm ball (an assumption, never measured; the official bend holds the closed beak tip
at 33 to 46 mm and the jaw opens downward from there), and it blamed the strike on a fast drop (the official bend
drops as fast).
The official bend on the robot against ours, same code (`bend-compare-20261124/summary.txt`; 10 bends by groundpick61
on 2026-11-02 to 11-17 with the 650 mAh backpack, 4 bends by ours today; medians):
- Official folds at the hips: hips 1.32 rad, knees 0.51, trunk 34 deg nose down, trunk 20 mm lower than standing.
  Ours squats: knees 1.20, hips 0.23 (hardly bent, and lopsided), trunk 18 deg, trunk 35 mm lower, head hung down.
- Lowest forehead by the pose model: official 24.6 mm going down and 18.4 mm in the rise; ours 13.3 and 7.1. The model
  reads high by at least 5 to 8 mm; the 11 mm between the two is the usable number.
- The rise: the official bend straightens the hips first, has the head up by phase 0.65 and stands still until the
  hand-back (neck +0.29 rad). Ours straightens the knees with the head still down, swings the trunk forward a second
  time (2.7 rad/s against 0.69; 4 of 4 against 0 of 10) and hands back with the neck at -1.43 rad; 2 of 4 fell then.
- Speed is not the difference: official is down in 0.50 s, ours in 0.76 s.
The official pose is statically sound on this body: the centre of mass sits 23 mm ahead of the heel on a 50.6 mm foot
at the hold, joint torque 0.186 N m against 0.538 (`k1-launch-20261124/bend_statics.txt`). The official policy itself
cannot be used: on this body it fell backward within 0.9 s in both bends of 2026-11-24 00:01, before the trunk had
come forward. And Pollen's recipe retrained on this body did not find the hip fold, because its reward names only the
beak tip's height and no pose.
Version 4's run. Arm H is withdrawn in version 5 (see the ladder); the forehead cost of arm HF stays as a K-D
candidate on its own. Text kept for the record: Pollen's recipe from scratch (2000 iterations) in two arms against the control bw-k1-bend-p1. Arm H adds one
term: a pose target for the descent and the hold, the official bend as the robot holds it (hips 1.32, knees 0.51,
ankles 1.32, neck -1.25, head pitch -0.21 rad), weight 3.0 (the same as the beak term), tolerance 0.3 rad. Arm HF is H
plus a forehead cost, zero above 20 mm and rising to 3 at the floor, in every phase, so that a dip in the rise is
charged where it happens. The ankle stop of 1.25 rad is not put into the model: the official bend held 1.31 to 1.35
rad in these 10 bends (the 1.25 of 2026-11-01 is being reconciled in CURRENT-STATE.json).
Kill, at 1000 and 2000: more than 5 falls in 20; at 2000 also hips under 0.8 rad at the hold (no hip fold), or a
second forward swing above 1 rad/s in more than half of the cycles, or the forehead under 15 mm in more than 2 of 20.
Pass on the robot, 5 of 5: hips 1.0 rad or more and trunk 30 to 37 deg at the hold, forehead by the model never under
15 mm (official: 16.6 to 20.5), no second swing above 1 rad/s, neck within 0.3 rad of the standing pose at hand-back,
no fall after it. The first robot bends are done over a soft pad.
On record against this arm: an earlier variant with a trunk-pitch band and knee terms at large weights (bend4) fell 60
of 60, and GPT round 14 advised against a pose term at weight 6 built from the sim's held joints (ankles 1.35 to
1.40). This term is half that weight and uses the robot's own held joints.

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

- Walking T: plus stance-foot heading cost. Walking V: speed-tracking width 0.1 to 0.04. Walking R: roll and pitch
  rates taken out of the turn-tracking term.
- Sit and bend, steps K-B and K-C: no reward change. K-B changes the body to Pollen's; K-C ramps it to ours.
- Sit and bend, step K-D (only if needed): forehead clearance cost (sit: 1 per tick under 45 mm in sim; bend: zero
  above 20 mm rising to 3 at the floor), in every phase. The bend pose target of version 4 is withdrawn.
Nothing else moves. Code to write first, about 5 h: worker options for T, V and R; a stock-body option and the body
ramp in the sit and bend worker; the per-rise classification in the sit read; a forehead point on the head shell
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
  mm lower than the beak in the logged poses (`robot-logs-20261124/head_point_check.py`). The official bend on the
  robot is a hip fold that keeps the forehead about 11 mm higher than our squat in 10 of 10 bends
  (`bend-compare-20261124/summary.txt`). Static torque at that pose on this body is 0.186 N m against 0.538.
- Sit rise: the policy commands the head down itself; the same end pose is in 11 of 88 sim rises of the same policy
  (`rise-analysis-20261124/`).
- Turns: the trained turn term cannot tell walk61's turn from ours on robot data; its yaw part can
  (`walk-measures-20261124/turn_press.txt`).

## 6. Expected result

- Walking T: stance toe-out in sim from 19 deg to under 8; on the robot under 8 deg per foot (walk61 on this body: 4.4
  to 4.8). My odds: 7 in 10.
- Walking V: travels backward over floor marks in every backward press, more than b2 in the same session. Odds: 1 in 3.
  If not, the finding is a sim-to-robot gap in backing, not a reward question.
- Walking R: yaw-only score per press from 0.44 (b2) to 0.60 or more and yaw swing inside a press from 0.96 to 0.70
  rad/s or less on the robot (walk61: 0.65 and 0.62). No run of this change is on record. Odds: 1 in 3.
- Every walking arm, "does not stagger": no fall in the fixed routine; action jumps and slow yaw swing not worse than
  b2 (6.6 per s, 17.6 deg/s; walk61 2.8 and 13.0); peak tilt on straight and turn presses not above b2's. Quick steps
  are accepted by the owner and are not a line.
- Sit: 5 of 5 sit-and-rise cycles on the robot at the default stops, trunk never past 20 deg, forehead clear
  throughout, stands 10 s after each rise and takes the next command.
- Bend: 5 of 5 on the robot, no forehead strike on the way down or in the rise, head up at hand-back and no fall
  after it. A hip fold like the official one is the expected shape, not a pass condition by itself.
- Odds for sit and bend, version 5. The 1 in 3 of version 4 was my judgment for one round of untested reward changes,
  taken from last night's record (11 runs, no clean sit or bend); it was not computed. Per step:
  - K-A gives its three answers with near certainty (they are reads, not training).
  - K-B reproduces Pollen's result on Pollen's body under official conditions: about 8 in 10 (their recipe, their
    body; the open risks are the unrecorded iteration count of their bend and the 35 falls in our sit read).
  - Each later step (K-C, K-D) reaching the robot pass line in one round: still about 1 in 3. Pollen's own record is
    13 recorded failures on the way to the bend.
  - Reaching it within three to four rounds, where each round starts from the previous round's read: about 2 in 3 for
    the sit and for the bend separately (if rounds were independent at 1 in 3, three rounds give 0.70 and four 0.80;
    they are judgment numbers). One round is about 40 minutes and 1 USD per run, so four rounds fit in two days.
  - GPT round 16, for 5 of 5 on the robot by 2026-12-05: this ladder 55 % for the sit and 45 % for the bend; the
    one-round plan of version 4 25 % and 15 %. Its numbers are lower than mine; planning uses the lower ones.
  - What stays outside these numbers: a body limit. If K-C shows the fold or the rise breaking at a body between
    Pollen's and ours whatever the reward, the question becomes the backpack's mass and position, and it goes to the
    owner as a design question with that number.
- Brain changes: after an injected failed rise, Fix Stand works and a gripped robot goes quiet. Not dependent on
  training.

Cost and time: walking 6 runs about 5.4 USD; sit and bend K-A 0.5, K-B 4.3 (8.5 with second seeds), K-C 6, K-D up to 8, reads 3; cap 32 USD of
about 100 left. Walking: about 7 h from the go to robot candidates, one round, a miss comes back with its reading.
Sit and bend: K-A and K-B take the first day after the go (K-A's reads run while K-B's code is written); K-C and K-D
the second; no robot time is asked for until a save passes the sim rule above.
