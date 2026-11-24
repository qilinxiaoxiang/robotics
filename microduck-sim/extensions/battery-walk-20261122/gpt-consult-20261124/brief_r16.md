# Round 16: how to raise the odds for sit and bend on our body

You are a second opinion for a small biped (MicroDuck, 14 Dynamixel XL330 servos). Be blunt, cite files or papers
where you can, and say "I would cut this" where a step is waste. You may read the repo you are started in
(`microduck_rl`, Pollen Robotics' training code with our additions; `AGENTS.md` lines 92 to 241 are Pollen's own
playbook for adding a skill) and the effort folder
`/Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122` (called E below).

## Situation

- Pollen's body is 737 g with the centre of mass 18.8 mm ahead of the heel. Ours carries a battery backpack: 918 g,
  centre of mass 6.1 mm ahead of the heel at the standing pose (12.5 mm further back, 11 mm at the seat).
- Pollen's shipped sit policy (sitstand61) and bend policy (groundpick61) work on their body. On ours, in sim under
  our robot conditions: groundpick61 falls backward 20 of 20 before it folds; sitstand61 falls 100 of 100.
- Last night we trained Pollen's recipes from scratch on our body, by our code, under "robot conditions" (friction
  1.0 to 1.5, gyro noise scaled by leg speed, 4 % servo read drops, joint position one tick old, IMU lag 0 to 2
  ticks). Full list of runs: `E/k1-review-20261124/runs.md`.
  - Sit, Pollen's recipe (1250 + 1000 iterations, two seeds, also two seeds with the seat and stand targets
    re-measured on our body): 49 to 70 of 100 cycles complete; peak tilt median 31 to 33 deg in every save. In the
    deployed save 11 of 88 seated rises end resting on the forehead with one knee bent (`E/rise-analysis-20261124/`).
    On the robot: 2 of 2 rises ended that way. The policy commands it: knees straight at 0.53 s, then it drives the
    neck to its stop and flexes the hips, the trunk dives 16 to 34 deg at 5 rad/s, and it holds that pose.
    Pollen's sit cfg says the head may be a third support and has no fall termination.
  - Bend, Pollen's recipe (2000 iterations, one seed): a squat (hip pitch 0.2 to 0.3 rad, knee 1.2, trunk 17 deg)
    where Pollen's policy on their body folds at the hips (hip 1.2 to 1.3, knee 0.5 to 0.7, trunk 30 to 34 deg). At
    iteration 1500 it was in between (knee 0.92, trunk 25 deg); by 1999 it had moved to the squat. On the robot the
    forehead struck the floor 4 of 4 (pose model: forehead 7 to 13 mm, against 18 to 25 mm for the official fold on
    the old body) and it fell 2 of 4 after the hand-back with the neck still down.
  - Our incentive audit before that bend run, on our body (`E/k1-launch-20261124/audit-a/gp_pollen.json`): the
    official fold with mass compensation earns 9.14 per s, a scripted squat 9.45, standing still 7.71. Of the 9.14,
    feet_grounded pays 2.94, the two return-pose terms 4.06, return_upright 1.47; the two terms that pay the bend
    itself (mouth proximity 0.81, mouth perpendicular 0.69) are 1.5.
  - The seat: Pollen's SIT keyframe holds open loop 18 of 20 on their body and 3 of 20 on ours; our re-measured seat
    (ankle -0.357, hip +0.08 offsets) tips 9 of 20 from the env reset and 0 of 20 from a quiet reset. The knee was
    never swept (Pollen's own fix was a knee x hip_pitch sweep to 95 to 100 %).
  - sitstand61 on Pollen's own body in our sit read: 47 hand-offs and 35 falls of 100 under official conditions, peak
    tilt median 11 deg. We have not explained those 35 falls.
- Pollen's history (`E/pollen-recipe-history-20261124/timeline.md`): ground pick took 51 commits with 13 recorded
  failures; they tried pose following by phase with a pose read off the real robot (2026-07-24) and abandoned it three
  days later (it pushed the head into the floor and struggled to rise); the final recipe has no hip-versus-knee term.
  Their sit failed three runs (hop, back-flop, head-plank) until they found the SIT keyframe was not a stable rest,
  and their rebuilt sit once "stalled in a head-down forward fold, a half-finished rise", fixed with a head factor in
  the posture composite and a slower rise-speed curriculum.
- We never trained either recipe on Pollen's 737 g body with our code. The sit and bend worker accepts only our body;
  the walking worker already has a stock-body option and a mass, centre-of-mass and inertia ramp
  (`mdp.py` `pack_mass_ramp`). Our runs save full checkpoints (actor, critic, optimiser, counter) and resume works.
  Pollen's own checkpoints are not on disk (only exported actors); their wandb run ids are in
  `docs/sitstand_policy.md`, download untested.
- Budget: about 1 USD and 40 minutes per 1000 iterations at 4096 envs; about 100 USD left; the owner leaves on
  2026-12-05 and wants sit and bend working on the robot before then. He asked why my stated odds (1 in 3 per skill
  for one round of reward changes) are so low and how to raise them by following what Pollen did.

## The ladder I propose (nothing launched)

1. Free reads from files already on disk: where sitstand61's 35 falls on Pollen's body happen in our read (is the
   read harsher than Pollen's training schedule?); the per-term reward of fold against squat.
2. Baseline on Pollen's body with our code: sit (two seeds) and bend (two seeds), official conditions and robot
   conditions. Question: does our pipeline give a hip fold and a head-free rise on the body the recipe was tuned on?
3. Depending on 2:
   - works under both conditions: continue those full checkpoints while ramping the body from 737 g to our 918 g
     (mass, centre of mass, inertia), reading the fold and the rise at each quarter of the ramp;
   - works only under official conditions: bisect the condition list;
   - fails even under official conditions: compare with Pollen's wandb runs and fix the pipeline.
4. Only then reward changes on our body, one per run against a control, in Pollen's style (state-based costs such as
   forehead clearance, no pose or keyframe targets), each first priced in the audit so that the wanted motion earns
   clearly more than the degenerate ones on our body.
5. Robot trial only for a save whose sim read shows 0 forehead rests in 100 rises (sit) or a hip fold with the
   forehead above the official bend's clearance (bend).

## Questions

1. Is step 2 worth its cost (about 6 to 8 USD, half a day), or would you go straight to a body ramp, or straight to
   reward gates on our body? What would you expect step 2 to show, and how sure are you?
2. Body ramp from a stock-body checkpoint against training from scratch on our body: which has the better odds for a
   pose-landing skill, and what goes wrong with ramps (forgetting, the policy keeping a motion that is no longer
   feasible)? How long should the ramp be relative to the 1250 to 2250 iteration recipes? Published practice?
3. The squat. Given the audit numbers, what is the smallest state-based change in Pollen's style that makes the hip
   fold earn clearly more than the squat on a body whose centre of mass is 12.5 mm further back? Or is the squat an
   acceptable solution if the forehead stays clear and the rise is clean, and should the target be forehead clearance
   plus a clean hand-back only?
4. The forehead rest in the sit rise. Which is the better first change: a forehead-height cost in every phase, a
   fall-style termination when the head carries load, Pollen's rise-speed curriculum stretched, or reverse-curriculum
   spawns at the straight-knee, 10 deg nose-down state where the dive starts?
5. What single check would most change your recommendation, and what would you cut from the ladder?
6. Your own odds, as numbers: sit and bend each working on the robot (5 of 5) by 2026-12-05 under this ladder, and
   under the one-round plan in `E/PLAN-RESTART-20261124.md` section 2.
