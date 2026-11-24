# Round 3: a parallel plan for the next 48 hours (attack it)

Same rules: read-only, no training, simulation or robot commands. Earlier rounds: `brief_r1.md`, `answer_r1.md`, `brief_r2.md`, `answer_r2.md` in this folder. Say which points rest on files you opened.

## What changed since round 2

The owner rejected the 11-day serial schedule. His words (translated): "We have AWS credits as well as Kaggle; use what is needed and get results out as fast as possible. Sit/stand and bend/rise can be trained in parallel, right? ... I do not want to wait long for the flight pack. Do we really need that much serial training? Can we train two branches from S2 at the same time, a flight-pack one and a normal one? Or does the flight pack need a new model from scratch? You decide. ... Walking is not the end goal: after it come picking up the ball and following voice commands, chained together. Best to finish this in one or two days; if that is unrealistic we discuss other options." His standing top priority (2026-11-19) is the flight pack. Corrections to my round-2 brief: the robot travels with him on 2026-12-05, so it stays available; compute is not a constraint.

## Facts gathered tonight

- Compute: AWS about 141 USD of credit, us-east-1, up to four g5.xlarge on demand plus two spot at once, about 1 USD per hour each, measured 0.42 it/s at 4096 envs (1000 iterations in 40 min, 4000 in 2.6 h); launcher `../../flight-20261110/train/aws_train.py` (smoke-tested only). Kaggle 10.7 quota hours left this week, two jobs per session, 0.21 it/s.
- Sim against robot on starts (`../s2-sim-extra2-20261124/summary.txt`, `summary_sm.txt`, `summary_nz.txt`, `state_at_cmd.txt`): with the S2 policy in both slots, the robot's command smoothing and measured sensor noise, b1's right turns still start 12 of 12 (robot 3 of 15), b1 straight starts 0 of 12 (robot 23 of 26), b2 straight 9 of 12 with 3.4 s to the first step (robot about 0.3 s). The sim cannot judge starts. Both policies are reluctant to leave a perfectly settled stand in sim.
- Falls after turn releases: confirmed your loop gaps (`check_r1_logs.txt`): 41 releases, 8 with a gap over 50 ms in the window, the only 2 with a gap of 220 to 240 ms inside 0.5 s after the release are the only 2 falls. Cause of the gaps is being traced in the brain code.
- Fixed stand falls (`../robot-logs-20261123/s2-night/stand_margin.txt`): the robot tips forward when the model centre of mass is 28.5 mm ahead of the heel (tip test of 11-23). At torque-on in fixed stand the loaded knees and ankles sag forward within 0.35 s and the centre of mass slides from 20 to 27 mm; the held pose then rolls over the toes. The phone's Balance stand (walk mode, zero command) avoids that mode.
- Bend and sit (file references in the round-2 answer plus `microduck_rl/cmu/aim_pick/README.md`, `../../flight-20261110/train/BEND-PLAN.md`, `microduck_rl/docs/sitstand_policy.md`): tasks `Mjlab-GroundPick-Flat-MicroDuck` and `Mjlab-SitStand-Flat-MicroDuck` build Pollen's 737 g model on mjlab's `make_velocity_env_cfg`; no current-body variant exists. A current-body wrapper is about 30 lines per task, plus a sibling worker of about 150 lines. Pollen's sit policy: a from-scratch run to 1250 iterations, then a same-task resume to 2250 to fix a seated backward lean. Ground pick: cfg budget 20 000 iterations, lineage unknown. The flight effort's warm-started bend on a heavier body found that Pollen's reward pays a robot that never bends 1.06 to 1.21 times the real bend (two mouth costs fixed it) and the knee sat on the 0.538 N m clamp. A teammate (issue #5, branch pick-and-rise) works on kneel-rise and seeing-pick on retired bodies; nobody is retraining the blind bend or the sit.
- Flight pack (`../../flight-20261110/TRAIN-CONTRACT.json` line B, `train/RUNLOG.md:330-335`, `sim/flight.py`): Pollen's recipe from scratch on a pack body learned to stand but not walk in 7400 iterations. No pack model exists on the corrected 918 g base (the generator still says 953.6 g for a pack weighed at 905 g). No training code models fan thrust; the thrust model is only in the evaluation sim (first-order lag 0.10 s, force along each fan axis fixed to the trunk). `scratch_worker.py` loads full checkpoints and would take a pack variant with about 10 changed lines. Static hip-roll torque at about 1823 g with the fans off is 65 to 70 % of the 0.538 N m limit and sim walkers with a pack hit the clamp. Hardware for a fans-off robot test: sleeves on the fan plugs and fitting the pack. For a thrust test: the lead to the brain, flight-controller setup on the robot, a measured thrust curve, a path for the thrust value to the brain.

## The plan: three lines in parallel, all from tonight's checkpoints

Every arm is two seeds. "One change" means one change per arm against a control arm in the same batch, not one arm at a time.

Line W, walking (continue 1000 iterations from checkpoints, Kaggle, about 6 quota hours):
- W0 control: b2 continued with S2 arm B's settings.
- W1: b2, plus presses that begin only after a settled zero-command stand and reach the actor through the deployed command path (per-tick smoothing 0.2, the brain's turn law with its ramp and its decaying release), for forward, back and both turns.
- W2: W1 plus a share of phone-style head poses (one head joint far from default, the others at default, held through the start).
- W3: W1 from b1 instead of b2 (your preferred parent; its right-turn freeze is the best-characterised defect).
- Robot acceptance in the owner's terms: every press starts within 1 s from a stand in all four directions (10 each), also with the head at the phone's raised and lowered poses; no fall in 10 releases per direction; steadiness numbers not worse than b2's.

Line K, skills on the current body (AWS):
- K-sit: sit/rise from scratch with Pollen's cfg on the 918 g body, 2250 iterations.
- K-bend-s: ground pick from scratch with Pollen's cfg plus the two mouth costs, read at 4000 iterations, extended if the bend is forming.
- K-bend-w: the same task warm-started from Pollen's groundpick61 actor.
- Brain change with them: hand-back to the standing policy gated on joint distance and pitch rate, not on a timer.
- Robot acceptance: 5 of 5 bend-and-rise and 5 of 5 sit-and-rise that end standing under the walking policy, mouth within reach of the floor at the hold.

Line F, flight pack (AWS), all continuing from the b2 checkpoint on a new pack variant built on the 918 g base with the weighed 905 g:
- F-off: fans off, robot conditions, 1500 iterations. First robot test as soon as the pack is fitted.
- F-lift: plus a training-side thrust event (lift fraction drawn per episode from 0 to 0.6 of total weight, lag 0.1 s, force fixed to the trunk, per-fan imbalance), the policy not told.
- F-told: F-lift plus the lift fraction as a 62nd input, zero-initialised weights.
- Robot acceptance: with the pack on and fans off, 3 stands of 10 s and 5 walks without a fall; thrust cells in sim before any fans-on robot test.

Brain work with no GPU: find and remove the loop gaps; make Balance stand the only standing mode used; skill hand-back gate.

Timing: code and smoke tests in the first 4 hours (about 300 lines of new training code across three lines, each with CPU cfg tests and a 64-env smoke run), launches at about hour 4, walking arms back by hour 6, pack fans-off by hour 6, skills first read by hours 7 to 9, robot tests as arms land.

## Questions, most important first

1. What in this plan is most likely to waste the 48 hours, and what would you cut or reorder? Be specific about arms.
2. Line W: is the control arm worth its slot? Is W1 one change or three (settled start, smoothing, turn law)? Would you split it, and which split matters most for the right-turn freeze and the raised-head non-start? Name the exact places in `mdp.py` / `scratch_worker.py` / `heading_hold.py` where each change belongs.
3. Line K: from scratch against warm start for each skill on a body 181 g heavier with the centre of mass further back; robot conditions on or off for a first run (the skill cfgs are not built on the microduck velocity cfg); the iteration read points; and the degenerate-policy audit you would require before launch.
4. Line F: continuing a 918 g walker onto a 1823 g body: what must be randomised or scheduled so it does not collapse in the first iterations (mass curriculum, action std, learning rate)? Is F-off worth an arm given the torque margin, or should thrust arms come first? Blind against told now, with thrust never measured?
5. Which checks are mandatory before each launch so that a few hours of new training code do not produce a week of wrong results (list at most six, each with what it catches)?
6. Anything in the facts above that you read differently.

Answer in at most 900 words, numbered by question, plain language.
