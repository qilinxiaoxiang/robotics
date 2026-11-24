# Round 2: new robot evidence, what I checked of your round 1, and the decisions the owner needs

Same rules as round 1: read-only, no training, simulation or robot commands. Your round-1 answer is `answer_r1.md` in this folder; the round-1 brief is `brief_r1.md`. Say which points rest on files you opened.

## What I checked of your round 1

- Confirmed: S1 was trained on the 1034.76 g model; S2 is the first training on the corrected 918 g model (contract, `model_mass_check` entries).
- Confirmed: the 12/12 sim turn-start screen (`s2-sim-extra-20261123/run_extra.sh`) used the runtime's stand61 in the stand slot, while the robot runs the S2 policy in both the walk and the stand slot. I am rerunning that screen with the S2 policy in the stand slot (b1 and b2, vtheta -0.5, +0.5, -1.0, +1.0, 12 seeds). You also wrote that the sim command path "omitted the robot's input smoothing": give the exact lines in `walk_wired.py` / `walk_brain.py` and in `cmu/mac/brain_sim_check.py` that differ, because I want to change one thing at a time.
- Being verified now from the slices: your 241 ms and 223 ms loop gaps at the two turn-release falls, and the right hip-roll goal/encoder/current trace of the frozen turn. I will take them as true for this round unless the check refutes them.
- Accepted: the release denominators in my brief were mixed; I will count scheduled attempts, non-starts and qualifying windows separately.

## New evidence: the owner's phone session, 00:22 to 00:36 (policy b1, then b2)

Digest files: `../robot-logs-20261123/s2-night/owner_head_episodes.txt`, `owner_bend_sit.txt`, `owner_trace_0p1s.txt`, `standfall_log2.txt`, `standfall_safe_restarts.txt`, `detail_windows.txt`.

- 8 motion commands, all with the head raised (phone sends head_pitch -0.25 to -0.75 rad absolute, default +0.349, head_yaw up to +-0.6, no neck entry). 7 did not start: 4 forward at 0.25, 2 right turns at -0.5. Only a left turn stepped (5 steps, +41 deg).
- Measured head_pitch went from +22 to -38 deg; neck_pitch went from -5 to -31 deg although no neck value was commanded. Trunk pitch stayed +2 to +4 deg.
- Forward walk that did not move (head_pitch -0.75): no steps, tilt 4 deg, the knees held 22 to 24 deg away from their goals at about 150 mA (7 to 12 deg at idle with the default head).
- Right turn with head_pitch -0.25: the head command did not change, but when the turn began the policy's neck action moved from about -0.5 to -0.09 and the neck rose 27 deg. The turn input hit -1.25 and the legs did not step.
- After the left turn the phone sent stand. The brain's fixed stand (mode "stand": an open-loop held pose, ramped from the current pose) ramped the head from 30 deg up to its default in about 1.5 s and the robot fell forward 1.8 s after the stand command.
- Bend (Pollen's groundpick61, 737 g policy): bend started (hips to +-65 deg, pitch +14 deg at 0.4 s), then the hips swung back and the robot fell backward at +0.8 s, twice. Sit (Pollen's sitstand61): the sit pose was reached twice; the first stand-up fell backward after 1.4 s; the second never started and the trunk leaned back from -7 to -18 deg over 76 s.
- After redeploying b2 the fixed stand fell forward twice (00:35:44, 00:36:05) as a rigid held pose (legs within 3 deg of their goals). The same goal pose stood at about 6 deg tilt at two earlier restarts. Observed differences: supply 7.1 V against 7.5 V; left ankle 4.2 deg from its goal at the start against 0.8 deg. Two more forward falls in fixed stand earlier that night (after a forward walk, after the head ramp above). A static margin calculation of the fixed-stand pose on the 918 g model is running.

## What the owner asked, in his words (translated)

1. "Do we keep fine-tuning from one of the S2 seeds, or train another model from scratch? Head controllability has to be trained in, because the approach behaviour needs a better model anyway."
2. "I tried bend and rise, sit and rise: it either falls or does not obey. Should these go into S3 too?"
3. "After I raised the head by hand, it would not walk forward; a left turn fell; in a right turn the head lifted. Why?"
4. "The flight pack is built. Do we train it in parallel, or wait for an S3 and continue from S3? I think the flight pack must stay compatible with walking without the pack, or does that not matter? My understanding is that the lift exactly cancels the pack's weight, so is it equivalent to walking without the pack?"
5. Teammates must be able to continue from his work.

Facts for 4: the owner's 2026-11-20 decision is two policy sets (without the pack: the normal walking set; with the pack: its own set that takes the fans' output as an input). Pack 905 g on top of the 918 g robot; inertia roll 2.1x, pitch 1.3x, yaw 4.9x; fan thrust never measured.

## My position after round 1 (attack it)

- A. Continue from S2; no from-scratch run now. Before any GPU time: (1) the corrected sim turn-start screen; (2) your stock-body control (the two existing stock-body scratch actors against walk61 on the same commands) if those actors exist in the repo; say where they are.
- B. S3 = one continuation with one change, the turn waveform the actor receives (the brain's law: ramp, hold, decaying release), both arms otherwise identical; sim entry gate as you proposed (b1 reproduces at least 6/12 right-ramp freezes, at most 2/12 left).
- C. Head: same actor. I read the evidence as "the actor trades head tracking against balance and its neck is not independently commanded by the phone", plus the head command combination the phone sends (one joint far from default, three at default) being rare under four independent uniform samples. I do not yet know why a raised head stops the legs from starting. Read `mdp.py` (head sampler, head tracking reward, observation of head commands) and `walk_brain.py` (how the phone's head entry becomes the policy's command) and tell me: is there a brain-side conversion error for a pitch-only command (for example the neck command slot left at a stale or wrong value), or is this purely the policy? What is the single smallest training change, and what is the cheapest robot-free check that separates the two?
- D. Bend and sit: not in the walking actor. Options I see: (i) retrain Pollen's task configs on our body if the repo has them (does it? where?); (ii) a scripted keyframe bend with the S2 actor not running, counterbalanced for the backpack; (iii) fold a trunk-pitch/height command into the walking actor. For the approach-and-pick goal within 11 days, which one, and what is the first cheap check?
- E. Fixed stand: treat the open-loop pose as unsafe on this body; stand under the S2 actor at zero command instead, and fix the pose only if the margin calculation shows a cheap shift.
- F. Flight pack: lift that cancels the pack's weight is not equivalent to no pack (mass and inertia stay, thrust tilts with the trunk). Sequential after the battery gait is accepted; measure the fans in parallel; one input, delivered lift over total weight. The pack policy does not need to walk without the pack because the owner already chose two policy sets.

## Questions, most important first

1. C above: the mechanism for "head raised, legs do not start" and the neck moving on its own. Name the files and lines.
2. Given 11 days, about 10 Kaggle GPU hours until 2026-11-28 and 30 after, one robot, and an owner who needs the approach-and-pick demo more than a perfect gait: write the schedule you would run, stage by stage, with what each stage changes, its sim gate, its robot gate, and its GPU hours. Say what you would drop first.
3. D above.
4. Is B still right after the new evidence (7 of 8 starts failed with the head raised; non-starts are the dominant robot defect, falls second)? Would you widen S3's one change to "start from a settled stand under the deployed command path, for every command kind and head pose", and if so how do you keep it one change?
5. E above: what else would you check about the fixed-stand falls?
6. F above: anything wrong, and the minimum unpowered-pack check before any pack training.
7. What must be in the team repository so that a teammate can continue training from the S2 checkpoints without the owner (name the files you find missing or unexplained).

Answer in at most 900 words, numbered by question, plain language.
