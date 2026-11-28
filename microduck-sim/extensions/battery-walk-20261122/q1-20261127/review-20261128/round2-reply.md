# Round 2 review: decision is HOLD

Review is completed. Launch is not approved, for either the preflight or the full run. With credits confirmed I would still say HOLD, because the run cannot return a usable lesson as designed.

**Not independently inspected:** I had no tools this round. I did not see the round 1 JSON, the cell files, the reward code, the contract file, AWS state or the state checker output. Everything below rests on the numbers in your text and the session's contract summary.

## 1. Refutation of the intervention

- **The addressable class is too small.** The change can only act on the 4 early lifted losses. The 21 never-pinched cases earn zero under both settings. The 9 losses under frozen S3 happen after hand-back.
- **The screen is out of reach by this mechanism.** 29 completed + 4 early losses + 9 S3 losses + 1 hard strike = 43, below the 44 screen. Passing requires converting never-pinched cases, which this reward does not touch.
- **The effect ceiling equals the noise.** The best case is +4 rows. You already have 4 cross-host class flips on the same model, and same-host repeatability is unmeasured.
- **The "timely credit" mechanism is weak.** The reward already pays every held tick from .44, so holding past .455 is already incentivized. A 0.16 s shift is not a credit-assignment barrier, which your own round 1 disposition concedes. The change is just 8 extra paid ticks.
- **It adds a gaming route.** Lift above .01 m before .44 can be bought by extending the legs right at jaw close, while the 150 mA grip is still settling. That could raise early losses.
- **The prior is against it.** The Q1 commits record 29 of 64 for the trained file against 29 untrained. A small reward-window edit on a training that moved nothing is unlikely to move it.

## 2. Decision value

The run has none as designed. Each plausible outcome is uninterpretable:

- **About 29 ± 4:** inside the noise.
- **Worse:** confounded with the warmup fix and single-seed variance.
- **At or above 44:** not attributable to the change, and not predicted by the hypothesis.

The missing evidence is all free and runs on the Mac mini:

1. **Same-host repeat:** run the comparator and the untrained file twice with the same judge, and report the row flip count. If it is not zero, find the cause first.
2. **Counterfactual reward accounting:** on the stored 64 episodes per file, count predicate-true ticks in .40 to .44 per class, and the return change against total episode return. If completed episodes collect nearly all of it, the gradient only pays existing successes.
3. **Reachability of the 21 never-pinched cases:** measure the beak-to-ball offset at close, and whether a .30 rad leg pitch residual can cover it.
4. **Hand-back state of the 9 S3 losses against the 29 completions:** compare ball seating and body pitch. If they differ, a hand-back-quality term targets 9 rows instead of 4.

## 3. Audit

- **Reward gaming:** no numeric audit exists of what zero residual and a lifted crouch earn under the new window against a full completion. The contract requires one.
- **Matched baseline:** two things change against ca276af3, the warmup fix and the window. If a run is ever justified, the identical-code control at .44 is part of it, not optional.
- **Heldout rule:** cluster by placement seed, giving 32 clusters each scored from -2 to +2 for candidate minus comparator. Go only if all three hold:
  - the net gain is at least +6 rows and at least twice the same-host flip count;
  - a one-sided exact sign test over the non-tied seeds gives p ≤ 0.05;
  - there are zero hard strikes and no more falls than the comparator in each cell.
- **Safety and transfer:** the proposed limits are sound. No objection.
- **Budget:** the arithmetic fits, since 640 iterations at the measured 4.66 s is about 50 minutes. A 60-iteration preflight leaves only 10 iterations after the warmup, which is a thin check that the correction is active.

## 4. Blockers

**Before preflight:**
1. Diagnostics 1 to 4 above are done, and they show an addressable class larger than the measured noise.
2. A written numeric incentive audit exists.
3. The contract has a change stage on line QR with pass and kill numbers, a cloud budget and a launch match. The session summary shows only QR0, a yardstick with no cloud budget, and Q0r still running. Optimizing against 44 of 64 before the yardstick passes needs Shawn's explicit early-training words for this stage.
4. The funding gate is open with remaining credits, expiry and EC2 applicability read from the Credits page. Quota and price do not count.
5. The model manifest is checked against the fitted pack, head and audio parts, and the source and mirror hashes match.

**Before full launch, additionally:**
1. The preflight passes its stated checks.
2. The heldout rule is written into the stage.
3. The control arm is either funded or the run is relabeled as non-comparative, with a stated decision it can still change.

**Recommendation:** run the four diagnostics now under the existing judge on the Mac mini. Then aim the next intervention at the never-pinched and S3-loss classes, which hold 30 of the 35 failures.
