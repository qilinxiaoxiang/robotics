# Round 4: the revised 48-hour plan, and the decisions still open

Same rules: read-only, no training, simulation or robot commands. Earlier rounds are in this folder (`brief_r3.md`, `answer_r3.md` are the last pair). Say which points rest on files you opened.

## What I checked of your round 3

- Confirmed (`../../flight-20261110/train/RUNLOG.md:399-420`): the warm-started bend with the two mouth costs squatted on the knee stop and fell after hand-back (no-fall 4 of 20 without a pack). The bend4 repair (bend guard on task metrics, in-episode hand-back) was audited and smoke-tested but never trained. The bend arms now use bend4, not the mouth costs alone.
- Confirmed (`../s2-sim-extra2-20261124/summary_nz.txt`): none of b1's 12 simulated right turns stepped within 1 s (median 1.18 s). The robot ranks starts.
- Confirmed (`scratch_worker.py:241-262`): a continuation restores the source's curriculum counter, action noise and learning rate.
- Confirmed: ground pick's IMU lag 3 against the adapter's assertion; the wrapper sets the term's lag to the adapter's value before applying robot conditions.
- Loop gaps, corrected count (`../../../FAULTS.json`, entry `brain-loop-stall-220ms`): 20 gaps over 100 ms in the night; 7 over 200 ms, of which 2 fell (242 ms on the release tick, 223 ms 0.49 s after a release) and 5, up to 323 ms, did not. In 18 of 20 the loop body ran normally and the time was lost between ticks. So a gap is dangerous at a release, not everywhere. The cause trace is still running.

## Revised plan

Line W, walking, Kaggle, all from the b2 checkpoint, 1000 added iterations, two seeds per arm, two sessions at a time:
- Wave 1: Wd (presses begin after a quiet stand and reach the actor through the deployed path: smoothing 0.2, the brain's turn law and release decay) and Wh (Wd plus 30 % phone-style head poses).
- Wave 2: W0 (control, S2 arm B settings) and Ws (settled start only, raw command steps). Frozen b1 is kept for diagnosis of ramp against step at equal final input; no b1 training arm.

Line K, skills, AWS, current 918 g body, robot conditions on:
- Sit: warm start from sitstand61's actor and normaliser with a fresh critic, two seeds, read at 1250, 1500, 2000, 2250. A from-scratch sit only if the warm runs stall.
- Bend: bend4 recipe, warm start from groundpick61's actor and normaliser with a fresh critic, two seeds, read at 0, 250, 1000, 4000; one from-scratch bend4 run as the matched comparison.
- Brain: the bend exit gets the same gate the sit exit has (knees, tilt, pitch rate, dwell).

Line F, flight pack, AWS, new pack variant on the 918 g base at the weighed 905 g:
- Before any launch: frozen b2 and the old pack actor b2d_250 on the new body in sim (stand 10 s, walk 5 s, 20 seeds each).
- F-off: b2 continued on the pack body, fans off, robot conditions, 1500 iterations, two seeds, learning rate capped, pack mass, centre of mass and inertia ramped from 0 to full over the first N iterations counted from the fork if the frozen screen falls.
- Wave 2: F-lift (thrust event: 0 to 0.75 of weight, four fan sites, 10 % imbalance, 0.1 s lag, redraws and sudden loss inside episodes, a quarter of environments at zero) and F-told (the same plus a delayed, noisy lift estimate as a 62nd input, zero-padded load). No powered robot test before the thrust curve is measured and the estimate has a path to the brain.

Launch checks: your six, as written. Robot order: first slot F-off with the pack fitted and fans unplugged; then one bare-body batch (walking arms, sit, bend).

## Questions, most important first

1. The owner has one robot and is the only hands. Write the single robot session you would run when the first arms land (target 60 to 90 minutes): the order of tests, the count per test, what he must do by hand, and what you would cut first. Use the capability terms: starts within 1 s per direction, falls, bend-and-rise ending in a stand, sit-and-rise ending in a stand, pack stand and walk.
2. Stop rules per arm at its read points, in training-side numbers that do not depend on the sim judging starts: when do you stop Wd/Wh, sit, bend, F-off early?
3. Fresh critic on a warm actor: how many critic-only iterations, what learning-rate cap, and what step-zero check proves the actor was not damaged? The same for F-off: the ramp length N, the learning-rate cap, and the screen result that would make you skip the ramp.
4. The chain the owner wants next (spoken request, visual approach, bend, grasp, rise, carry, return). Which piece trained in this plan is most likely to break the chain, and is there one cheap addition to tonight's arms that would save a later round (for example hand-back states in the walking arms, a carried-ball mass in the head, the camera's downward head pose in Wh)?
5. Anything in the revised plan you would still cut or reorder.

Answer in at most 800 words, numbered by question, plain language.
