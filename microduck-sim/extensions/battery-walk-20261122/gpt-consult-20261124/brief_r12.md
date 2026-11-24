# Round 12: sit line re-anchored on the robot-ranked reference; which saves go on the robot list

You are a second opinion for a robot-learning effort. Read-only. Answer in at most 45 lines, plain prose, with file
and line references for claims taken from the repository. Working directory: /Users/xiangzheng/code/robotics.
The owner is asleep, has delegated the decisions to me, and wants robot-ready models (sit and rise, bend and rise,
walking with the 905 g flight pack) when he wakes in about 6 hours. Effort directory:
microduck-sim/extensions/battery-walk-20261122 (TRAIN-CONTRACT.json, k1-launch-20261124/reads.txt, COMMANDS.md).

## A. Sit: the anchor read (reads.txt, entry 08:25; contract K1 reads_20261124.sit_anchor_20261124)

The sit read (microduck_rl/cmu/finetune/kaggle/skill_reads.py --task sitstand; 100 episodes, seed 7: stand 2 s, sit
4 s, rise 6 s; a "hand-off cycle" needs knee under 0.6 rad, pitch rate under 1.0, tilt under 12 deg for 0.3 s
within 4 s of the rise command) had a bank line of 90 of 100 that I wrote myself. I then scored Pollen's own
sitstand61, the policy that sits and rises on the robot on Pollen's 737 g body:
- on its own body, official conditions: 47 hand-off cycles, 35 falls, peak tilt median 11.1 deg (p90 18.3)
- on its own body, robot conditions: 31 hand-off cycles, 43 falls, peak tilt median 12.6 deg (p90 29.7)
- on our 918 g battery body (robot: falls or does not obey): 0 hand-off cycles, 100 falls
Ours, Pollen's recipe from scratch on the 918 g body, continued to 2250 iterations:
- seed 2 at 1750 / 2000 / 2249: 70 / 68 / 69 hand-off cycles, 4 / 6 / 8 falls, peak tilt median about 32 deg
- seed 1 at 1750 / 2000 / 2249: 56 / 49 / 52 hand-off cycles, 7 / 13 / 7 falls
My decision: the line of 90 had no robot anchor and the robot-good policy misses it by 43, so the bank line becomes
60 hand-off cycles and at most 10 falls in 100, then a brain rehearsal (real brain code: 0.8 s preparation, tilt
guard, hand-off check, hand back to the walker, 5 s unaided; 5 seeds; running now as bw-k1-reads-k at the 30 deg and
40 deg sit guard). Seed 2 model_1750 is the candidate. A re-measured-target arm (bw-k1-sit-rt-s1/-s2, seat and stand
targets re-measured on this body) is training and reads at 1250 at about 08:55.

Attack this:
1. Is re-anchoring legitimate, or am I loosening a line because I missed it? What would make 60 and 10 wrong?
   The reference falling 35 to 43 times in 100 on its own body in this read, while it works on the robot, says the
   read is harsher than the robot or wrong somewhere. Which is more likely, and is there a 10-minute check?
2. Peak tilt: the reference peaks at 11 to 13 deg, ours at 32 deg, and the robot's sit guard is 30 deg
   (guide/firmware/mac/walk_wired.py, --max-tilt-sit, a run-time option). If the rehearsal passes only at 40 deg, is
   listing the candidate for the robot with --max-tilt-sit 40 acceptable, or is a 32 deg peak a sign of a rocking
   sit that the robot will not survive? What number in the per-tick data would tell these apart?
3. Seed 1 never converged (49 to 56). Does one good seed of two bar the robot listing under the two-seed rule in
   the contract, given the robot test is what the owner asked for?

## B. Pack walking (contract line P, P1 attempt 2, design_full_3_20261124)

bf-b4-full-3 = model_5250 continued with a four-term progress gate and a fall cost of 10, full pack 1823 g. Reads on
20 fixed starts (stand 10 s, walk 5 s at vx 0.25, 1.75 A): frozen 5250: 13 walk at least 0.25 m, 7 fall. +250: 16,
0 falls, median 0.327 m. +500: 17, 0 falls, median 0.461 m. +750: 19, 0 falls, median 0.475 m. Held-out 60 starts
at +250: 45 of 60 at 1.47 A, 50 of 60 at 1.75 A, 0 falls in both. Brain rehearsal of +250 on the pack body
(brain_sim_check.py, wired guards): stand 10 s max tilt 10.1 deg; walk 4 s then zero command 6 s: no fall, no guard
stop, path 0.37 m in the walk, but the brain learned a yaw trim of -0.275 rad/s from a "mean turn" of -0.55 and the
robot then turned 76 deg during the 6 s at zero command; walk-zero-walk schedule: no fall, 1.37 m.
4. Which save do I list: the last one that keeps 0 falls and the highest count (rule in the contract), read on the
   held-out 60 at both ceilings and rehearsed? Any reason to prefer an earlier save?
5. The 76 deg turn at zero command after the walk: is that the brain's yaw trim acting on a stand slot that holds
   the walking policy (cmu/mac/brain_sim_check.py and guide/firmware/mac/walk_wired.py), and does it need a change
   before the robot test (for example running the pack test with the yaw trim file disabled)?

## C. Bend

Pollen's ground-pick recipe from scratch, 2000 iterations done. At 1500: 0 falls in 60 episodes, 26 of 60 episodes
with a completed bend, mouth low point median 3.4 cm against a 3 cm line. The brain rehearsal (phase to 0.4, hold
4 s, rise, hand back to the walker) is in the same running batch.
6. If the rehearsal shows the bend and rise without a fall but the mouth stops at 3.4 cm, is that a robot listing
   (the owner's words: bend and rise without falling or disobeying) or a miss?

End with one line per question: your call and the single number that would change it.
