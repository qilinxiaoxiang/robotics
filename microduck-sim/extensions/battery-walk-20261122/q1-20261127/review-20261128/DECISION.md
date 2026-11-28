# Pickup review decision — 28 November 2026

Decision: HOLD both paid preflight and full training. Two authentic Fable 5.2 responses are on record, and the CPU quota passes. Remaining eligible Credits are unverified, and neither the late-only bonus nor the small early-window edit currently has sufficient decision value to launch. No cloud training or robot deployment occurred in this continuation.

Problems advanced: P0 (grounded reward/verifier) and P6 (reliable comparison and deployment).

## Actual review record

Round 1 is the existing successful `../claude-round1.json` (file saved 2026-11-28 04:16 EST), validated in this turn through the original `review-round1.sh`. It was preserved rather than submitted again. It reports `modelUsage.claude-fable-5-2`; its full reply is copied to `round1-reply.md`. Round 2 was newly requested through Claude CLI with exact `--model claude-fable-5-2`, using `round2-prompt.md`; actual successful JSON is `claude-round2.json`, readable reply `round2-reply.md`. Authentication was checked live and loggedIn was true. An unanswered or different-model reply was never counted.

Both rounds used supplied packets with tools disabled. These are actual reviewer opinions, not independent file inspections or executable validation. Source inspections, live API checks and bounded replay are separate evidence below.

## Independent adjudication

Round 1: accept that delayed reward can shape earlier actions and that timing alone does not falsify a .66 bonus. Reject direct jaw-lock as an intervention of this learned arm: the residual corrects six leg pitch joints only; mouth is scripted separately. Reject treating the extra .66 term as shared baseline: the historical comparator did not train with it. Short holds do not establish insufficient jaw closure.

Revised discussion candidate: change the existing weight15 `grasp_held` start from .44 to .40 only, retain bilateral contact + no floor + lift>.01m, add no .66 duplicate. No training source was changed because this candidate was rejected for launch at review. Its exact proposed protocol and budget remain in `round2-prompt.md` for traceability.

Round 2: accept HOLD, the need for matched same-host comparison, incentive accounting and separate physical acceptance. Reject its claimed four-row effect ceiling and 43/64 arithmetic as a causal bound: training can indirectly change approach, lifting and hand-back state. These effects remain unproven. Reject calling four cross-host differences a measured same-host noise floor. Reject its claim that QR has no change stage or early-training authority: the actual TRAIN-CONTRACT.json has Q-retained with $1.95 budget and Shawn's explicit conditional early-training words. The reviewer had only a supplied text packet and stale session summary; no new user permission is needed merely to operate existing scope. Retain the actual funding, incentive and comparator confound blockers.

The historical comparator predates a critic-warmup boundary fix. A new identical-code control is needed for causal reward attribution. A single-seed historical comparison could measure whole-policy utility, but the current proposed reward-window edit lacks a strong enough discriminating rationale for spending this arm's budget.

## Executed checks

The instrumented comparator's 64 episodes divide into29 completed,1 held-through with hard strike,9 held at hand-back then lost under S3,4 lifted then lost before hand-back,21 never held. All episode IDs, intervals and source/model hashes are in `diagnostics.json`. These are frozen-study observations, not fresh robot measurements.

Mac mini reproduction used the original bw-gate-mirror, the existing mini_bw.sh shared lock and eight single-episode calls: four cross-host-discrepant rows, each repeated twice. All four pairs have identical episode records and reproduce their original Mini classifications: m0/1019 head_strike; m4/1007 dropped; m4/1021 fell_side; m4/1025 completed. This resolves the four discrepancies for that host and supports using the Mini as the comparison host. It does not establish zero flips across64 rows, reproduce the four early-loss intervals, or identify which runtime difference caused cross-host divergence. No new physics or policy code was introduced; the canonical read-only interval instrumentation was deployed to the original judge path, preserving its previous version. `diagnostics-repeat.sh`, log and output cells retain the executed evidence.

Counterfactual accounting from the stored held intervals finds160 newly eligible samples in [.40,.44):107 on29 completed episodes and53 on14 of35 failed episodes. Thus66.9% of extra sampled hold ticks accrue to existing successes. This does not demonstrate selective correction of early loss. Raw weight15 sums are1605 and795. These are replay accounting values before training timestep scaling/discount, not total training returns or policy-gradient estimates. See `counterfactual-window.json`.

## Resource and hardware boundary

Live AWS us-east-1 On-Demand G quota32vCPU, current G use0; g5.xlarge requires4vCPU =2 physical cores x2 threads and one A10G. Live Linux price$1.006/hour plus storage/IP; proposed sequential budget remains$.45 preflight +$1.50 full =$1.95. Fresh post-restart instance readback showed only a t4g.small, no active GPU training instance. Quota does not reserve physical capacity.

Credits API GetCredits actually returns AccessDeniedException: IAM user access not activated. Chrome Credits page requires login. Training CLI account ends6665; the browser redirect contained a different account, so same-account verification is mandatory. Remaining amount, expiry and EC2 eligibility remain unknown. Applied historical credits cannot substitute for this evidence. The user was asked to sign into the existing Credits tab; no security permission was changed.

Current robot facts are only `microduck-sim/CURRENT-STATE.json`. Model pointer and manifest hashes match current battery-v2m5-w918-20261123,918g model. Backpack/head/audio source records are consistent with the current pointer's description. No fresh inspection of fitted parts was performed; individual mass distribution and static qualification remain limited. Relevant state entries are stale. Actual read-only probes found no local recent measurement logs; A7Z SSH timed out. No fresh sensor, posture or physical-readiness claim is made. Frozen-condition Mini reproduction is historical diagnosis only.

## Pending work and release conditions

Credits verification requires the user login to account6665, then agent readback of remaining EC2-eligible amount and expiry. Fresh robot condition/stance verification requires the A7Z to be reachable; no robot action was attempted. Neither login nor connectivity alone releases training.

Before paid launch, select a mechanism supported by separating evidence, complete its numeric incentive audit and resolve an interpretable baseline within authorized budget. Retain the existing44/64 screen,16/32 per mount,<=4 backward/forward falls and zero hard strikes. Predeclare heldout before using it; round2's clustered-seed suggestion is a proposal, not accepted statistical validation. No automatic activation on hardware; QR0/Q0r physical baseline, per-model deployment checks and supervised AB/BA tests remain open. Visual pickup/full fetch are not accepted.

## Completion evidence

Independent read-only review in `completion-review.json` accepts this as a partial handoff with Credits, conditional training and physical acceptance explicitly incomplete. Its two small findings were fixed in the written specification and hardware wording. No passing automatic Stop result is claimed; the ledger rejected an evidence-predicate correction as replacing pending obligations. Actual native GetCredits exit254 remains the external-boundary evidence. This mechanism did not release training.
