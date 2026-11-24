# Round 11: full-pack walking, audit4 result and the launch decision

You are a second opinion for a robot-learning effort. Read-only. Answer in at most 40 lines, plain prose, with file
and line references for claims taken from the repository. Working directory: /Users/xiangzheng/code/robotics.
The owner is asleep, has delegated the decision to me, and wants a robot-ready model when he wakes (about 7 hours).

## Result (2026-11-24 07:30)

Audit4 (microduck-sim/extensions/battery-walk-20261122/p1-launch-20261124/audit4/ and incentive_audit4.txt when
written; rule in TRAIN-CONTRACT.json, line P, stage P1, attempt 2, design_full_2_20261124). Full pack 1823 g, command
vx 0.25, frozen policies, the measure "value along the first episode" (discount 0.99, start offsets every 0.5 s among
alive ticks, nothing after the first fall), share of the walker model_5250:
- gate off: stander 1.471 (instrument check passes; the 20 s table reproduces audit3, 1.324 against 1.311).
- four-term gate (upright, yaw tracking, joint pose, head pose): stander 0.235, creep 0.148, lunge (the same walker
  fed vx 0.6) 0.960. The line I wrote before the run was 0.85 for all three, so the screen FAILS on the lunge row.
Known from audit3: the walker moves 0.08 m/s under the 0.25 command with 814 falls per 256 envs per 20 s; fed vx 0.6
it moves 0.135 m/s with 1354 falls.

## My reading and decision (attack it)

1. The collapse that killed attempt 1 (standing still) is removed with a wide margin. The lunge row is not a
   collapse: it is the same policy walking faster and falling more, worth 4 % less than the walker. The reward is
   nearly indifferent between careful and aggressive walking.
2. On the robot a fall with a 905 g pack is what must not happen (pass line: 5 walks of 4 s with no fall). So a fall
   cost matches the real objective, and with the stander at 0.235 there is room for it.
3. Decision: launch two continuations of model_5250 now, in parallel, 1500 iterations each, about 1.3 USD each,
   read at +250 and +500 on the 20 fixed starts (frozen model_5250: 13 of 20 walk 0.25 m upright in 5 s, 7 fall):
   A = four-term gate only (bf-b4-full-2); B = four-term gate plus a termination cost sized offline from the audit4
   per-tick data so that the lunge falls to 0.85 or below while stander and creep stay under 0.85 (bf-b4-full-3).
   The failed screen is recorded as failed; arm A runs as a bounded probe (stop at +250 if more than 7 of 20 fall or
   13 or fewer succeed), because the next audit would cost more time and money than A's first read.

## Questions

1. Is running A against its failed screen defensible as a probe, or is it wasted compute given B? If you would run
   only one, which?
2. For B: is a one-off termination penalty the right form, or should the cost be a per-step alive bonus, or a longer
   discount? What size relative to the per-step reward (about 5.5 per alive second for the walker) does practice use
   (legged_gym termination -200 variants, Walk These Ways, Dao et al.)? Any known failure when a termination cost is
   added to a warm-started policy that already falls 3 times per 20 s (collapse into standing or creeping)?
3. With the gate saturating at 0.10 m/s, does B have a cheap optimum of shuffling at 0.10 m/s? Is that acceptable
   for the owner's line ("visible forward travel and no fall", 0.25 m/s command), and would raising v_ref to 0.15
   be better?
4. The knee is at the torque ceiling in 12.8 % of walking ticks at full pack. If both arms stay at 7 or more falls of
   20 at +500, what is the next single change: a lower command speed range, from-scratch training on the pack body
   with payload randomisation, or stopping fans-off walking and using fan lift?
5. One prediction per arm at +250 and at +1500 (successes and falls of 20).
