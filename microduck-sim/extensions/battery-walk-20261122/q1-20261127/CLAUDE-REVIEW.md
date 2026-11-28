# Independent pickup experiment review

Two authentic Fable 5.2 replies are now recorded. The earlier CLI login failure is historical; `claude auth status` returned loggedIn true on 2026-11-28. Round 1 was recovered and validated from `claude-round1.json`; round 2 is `review-20261128/claude-round2.json`. Paid preflight and training remain HOLD after independent adjudication. Read [the current decision](review-20261128/DECISION.md) for accepted/rejected reviewer claims, Mac mini reproducibility and live AWS/Credits boundaries.

Shawn selected Fable 5.2 for every review round. Use the exact CLI argument `--model claude-fable-5-2` and record the responding model ID with each reply. An unanswered request or a different model does not complete the round.

## What the paired replay measures

The trained comparator is `q1_leanimu_s1_639.onnx` (SHA-256 prefix `ca276af3`). The judge now records uninterrupted periods when both sides of the beak contact the object, it clears the floor and its height exceeds spawn by 1 cm. Each interval has the start, last held sample, and first observed loss if it occurs while pickup has control. An interval open at the policy switch is censored. The scheduled return ends at phase 0.66. The frozen walk policy controls the following five seconds.

The instrumented 32 placements at each mount completed 15 and 14 times. Historical and instrumented outcome classes agreed on 60 of 64 placements across machines. At 4°, seeds 1002, 1011 and 1031 all actually lifted the ball and lost it before hand-back. Their contiguous holds lasted 31, 4 and 7 control ticks and ended at loss phases 0.575, 0.435 and 0.455. At 0°, seed 1011 fell and lost the ball at 0.490. Aggregate equality conceals individual differences. Treat ambiguous rows as unresolved pending same-host reproduction. See `out/bw-qret-diagnose-m{0,4}/cells/qleanimut_w918_t0.json`.

## Codex assessment before reviewer input

On the original Mac mini cells, the trained file gained 1 completion and lost 1 versus the frozen file on matched seeds at 0°, and gained 3 and lost 3 at 4°. The total rate stayed flat. The three explicitly timed slips argue against prioritizing the 0.66-only bonus. A pickup policy can change the state at hand-back and indirectly affect later drops, but no matched intervention yet demonstrates that effect. Use the reviewer’s objections as hypotheses. Record agreement or disagreement against paired evidence, and what would change the decision.

## First-round question

Should we retire the phase-0.66 bonus? Among directly observed losses it starts after the ball is already gone. An earlier bonus can affect behavior indirectly, but the current evidence favors testing changes at initial lift and maintaining balance during the bite. Name one change under pickup-policy control, a distinguishing test on the Mac mini, and a result that would falsify the hypothesis. Keep the S3 hand-back failures separate.

## Second-round question

After Codex has revised the proposal, audit the exact reward or intervention, the matched baseline, failure criteria, held-out comparison, the robot transfer conditions, and the resource budget. Leave blockers explicit. Cloud launch awaits both reviews and a live quota and eligible-credit check. Replays use the existing Mac mini mirror and `mini_bw.sh run`.

## Review outcomes — 28 November 2026

- Round 1: actual model ID `claude-fable-5-2`, original response in `claude-round1.json`; readable copy `review-20261128/round1-reply.md`. Suggested jaw-lock is outside this arm's learned control; .66 was never a shared trained baseline.
- Round 2: actual model ID `claude-fable-5-2`, response `review-20261128/claude-round2.json`; exact revised proposal `review-20261128/round2-prompt.md`. The .44→.40 held-reward candidate was reviewed and remains unimplemented/HOLD. Codex rejects a hard four-row causal effect ceiling and the reviewer's stale QR-contract claim.
- Mini-only diagnostic: four cross-host-discrepant rows, each repeated twice, reproduced original Mini outcomes with identical episode records. Evidence `review-20261128/diagnostics.json`; this does not establish whole64 repeatability or physical acceptance.
- AWS: On-Demand G quota32vCPU, G use0; g5.xlarge4vCPU equals2 cores x2 threads. Credits API denied and Chrome login pending; amount/expiry/EC2 applicability unverified. Budget$1.95 remains conditional.
- No independent cloud training launched. Source conditions and live robot gaps remain explicit in `review-20261128/DECISION.md`.
