# Flight training: handover to an executing session (Opus 5.5)

**In force from 2026-11-21 09:30 EST.** Section 0 is the state you take over (stage B2F, the servo friction fit, not yet started); sections 1 to 4 are the standing rules.

## 0. State at handover (2026-11-21 09:30 EST)

**Where things stand.** Stage B2I is closed unanswered after two invalid attempts, both for faults in its sheet (`B2I.route_reviews[0]`, decision `change_route`). Your probe replay is sound. The same question continues as two stages: B2F, the fit, which you run now; B2H, the held-out exam (B2I's seven lines word for word on the 8000s seeds), `proposed`, which the Fable session opens only after B2F has frozen a setting. Nothing is running anywhere.

**What you run.** Stage B2F (`kind` yardstick, `status` approved, no attempt opened): find a servo friction setting with which the simulated replay of the 2026-10-15 probe, on that day's build, meets every robot band. No training, no robot, 0 USD, Mac mini only. Read the contract's B2F block in full: `method.model_and_pose`, `step_fraction`, `replay_is_valid_when`, `families`, `implementation`, `first_look`, `search`, `choice`, `attempt_is`, `left_out_joints`; `pass`; `kill`; `attempt_1_draft`. The fresh-context review is done and worked in (`pre_launch_review`); do not reopen it.

**Why this stage is shaped differently.** Looking is the work here: replays are deterministic and take seconds, and the target is the probe record itself. Inside one attempt you may run as many replays as the 90 minutes allow, read them, and refine the grid; log every replay. What you may not do is change a band, a joint left out, the model, the pose, the fraction or the families' definitions. If the tool cannot do what a definition asks, hand back.

**Your steps, in order.**
1. Write `train/b2f_friction.py` (the importable module of `method.implementation`: wraps `bam.mujoco.MujocoController.update` in the worker, adds the F1 term on every substep, scales sb and sl term by term as `method.families` names them) and `train/b2f_fit.py` with `train/b2f_fit.sh` (subcommands `chain`, `status`, `pull`, `chain --dry`; contract assertions at start; detached on the Mac mini under `train/mini_lock.sh`; heartbeat `train/logs/b2f_fit_heartbeat.txt`; results under `train/out/b2f_fit/`). Reuse `b2i_score.py`'s replay (model, pose, fraction, upright test, lifted variant) unchanged.
2. Open the attempt from `attempt_1_draft` (real start time, verdict `running`), run the contract checker until it prints OK, launch `python3 train/b2f_fit.py chain`, one watcher. The chain's order: (a) validity, `method.replay_is_valid_when`, including that the module at zero reproduces attempt 2's numbers exactly; if it fails, stop, record the attempt invalid, hand back; (b) `method.first_look`, written to `first_look.json`; (c) F0 grid; (d) F1f and F1m grids; (e) refinement around the best cells; (f) the choice by `method.choice`, written to `chosen.json` with the family, the setting, every band's value beside the robot's range, the two left-out joints, and the tilt traces. If nothing meets every band, write `best.json` (best member per family and which bands it misses) and no `chosen.json`.
3. When DONE: pull, record `attempts[0].result` (first look in two lines, the best member of each family with its misses, the chosen setting or none), `verdict` (pass only if `chosen.json` exists and every band and both probe checks hold), `evidence`, and the check against the prediction. Set the stage `passed` only on that. Update `train/overview.json` (this stage's item under `now`: its `status`, and the `decided` answer once it has one) and run `python3 train/overview_build.py`; `train/OVERVIEW.html` is generated, never edit it by hand, and a build that reports a violation is fixed by shortening, not by raising a limit. Append to `train/RUNLOG.md`, run the contract checker, commit locally only your files, delete the cron.
4. Report to Shawn in Chinese in plain words (what was tried, whether the replay now behaves like the robot did, the numbers per joint group against the robot's), then hand back to the Fable session in one message. Do not open a second attempt and do not start B2H: both are the Fable session's call.

**Frozen.** B2F's bands, left-out joints, model, pose, fraction and family definitions; B2H's lines, cells and seeds; every verdict before them.

**Not yours.** B2H, any training sheet or training environment (`microduck_rl` read only, its uncommitted edits stay, the team repository is not pushed), anything on the robot or the A7Z, B0U, B3, the leftover `sim_bisect_*` folders on the mirror.

This file tells a session that runs approved training stages what is fixed, what it may decide, how to run one stage, and when to stop and hand the work back to a Fable session. It holds no numbers of its own: goals, stages, pass and kill lines, budgets and results live in `TRAIN-CONTRACT.json` in this folder, and the status Shawn reads is `train/OVERVIEW.html`.

Handover starts only when Shawn has approved the stage to run. His approval is in the stage's `approval` field with his words. A stage that is `proposed` is not yours to start.

## 1. What is fixed (the owner's goal and decisions)

Read line B of the contract (`goal_zh`, `owner_words`) before anything else. In short, with his words:

- **Two policy sets.** "走路的就不带涵道电机输入和输出 沿用walk61 背包形态自成一套 后面再考虑要不要融合". Without the pack the robot runs the deployed walk61 and stand61 unchanged. Every stage you run is about the pack set.
- **Order.** "先不开 我们要先做一个能用背包走路和起飞的模型起来". The world-model line (line A, stage A0) stays on hold until he says otherwise.
- **Load is told to the model.** "背包自重我们知道 四个涵道电机的出力我们也知道 就能算出一些东西 作为输入给到机器人". Fan output is an input of the policy. The policy's outputs stay the 14 joints; the fans belong to the flight controller.
- **Thrust acceptance.** "站着不摔是肯定要的 而且也不能乱动和挣扎 走路可以不考". Standing holds without flailing; walking is tested up to half thrust. On the highest level he decided on 2026-11-20: "九成只在起降里过". Standing is tested with the fans carrying 0, a quarter, a half and three quarters of the weight; nine tenths is only passed through inside take-off and landing.
- **Retreat on record, his words, for the thrust stage only.** "如果实在站不住 可能可以的降级是说 只要穿着背包 背包就一直穿着提供升力". It applies only after the thrust training has failed twice and a route review says so; it is not yours to invoke.

Two facts measured on 2026-11-20 that every stage builds on: a with-pack policy must be trained with the servo gain varied (fq2 1999: 0 falls at the nominal gain, 53 to 58 of 60 at the doubled gain), and the doubled-gain filter only rejects (a pass on it is the ticket to a robot test, never proof). A third, from the thrust validation: a rigid body with the pack stands at thrust 0 to 0.75 and tips forward at 0.9; that batch ran on a fallback fan geometry and its standing cells are re-run before the thrust yardstick is closed.

## 2. What you decide and what you do not

**Yours (reversible means inside an approved stage):** when to start within the approved window; retrying a job that died for an infrastructure reason with the same command; writing a scoring or fetch helper that implements the stage's written `pass.metric` exactly; watcher cadence; wording of reports.

**Frozen (changing any of these is a hand-back, section 4):**
- The goal text, the stage's one question, its `pass`, `kill`, cells, seeds, selection rule and budget.
- The recipe: start weights, inputs, network, reward terms and weights, randomisation ranges, iteration and hour caps, the arms. One stage changes one thing, and that thing is already written in `changes_vs_previous`.
- The number of attempts. A second attempt needs a new hypothesis, which is design work.
- Scope: no new stage, no extra arm, no "while it runs" experiment, no use of idle quota. Idle compute or an expiring quota never justifies a launch.

**Never, whatever the result:** touch the robot, the A7Z, the deployed runtime models or the team repository; push any repository; spend Modal money (free credit only, hard stop at the metered 50.00 USD) or exceed the stage's Kaggle hours; run training or simulation batches on the MacBook; work around a launch-guard denial; call a missed line "close enough"; change a threshold after seeing a result.

## 3. Running one approved stage

1. **Read.** The stage block in the contract, its `attempt_1_draft` (hypothesis and prediction were written before any run and stay as written), `REQUIREMENTS.json`, and the training-effort skill (`~/.claude/skills/training-effort/SKILL.md`). Robot facts come only from `microduck-sim/CURRENT-STATE.json`.
2. **Open the attempt.** Move the draft into `attempts` with the real start time, set the stage `running`, run `python3 ~/code/claude-config/scripts/train_contract_check.py TRAIN-CONTRACT.json` until it prints OK. One stage per line runs at a time.
3. **Launch exactly the recorded command.** Any pre-launch audit the command needs runs first on the Mac mini under `train/mini_lock.sh`. Jobs that outlive the turn are detached on the machine that runs them, write a heartbeat, and get a watcher sized to the job (`~/code/claude-config/rules/common/long-jobs-detached-and-watched.md`). Stop a run on the task metric the stage names, never on total reward.
4. **Score and record.** Fetch, apply the stage's selection rule and `pass.metric` as written, fill `result`, `verdict` (pass or fail) and `evidence`, and write the check against the prediction line by line, including where the prediction was wrong. Update `train/overview.json` and rebuild the page with `python3 train/overview_build.py` (`train/OVERVIEW.html` is generated: one screen, every current action with its reason, its evidence labelled robot record, robot note, simulation only or guess, and what follows a pass or a fail; history goes to `train/RUNLOG.md`, never onto the page). Append to `train/RUNLOG.md`, commit locally with only the files you changed.

Report to Shawn in Chinese, plain words, no stage codes: what was run, the pass and kill numbers against the lines, whether the prediction held, and the next step. A decision that is his is asked with the `ask-clearly` template inside the message. Helpers you send out run on `opus` with a self-contained brief (`~/code/claude-config/rules/common/delegate-to-cheaper-models.md`).

## 4. When to hand back to Fable

Stop executing, leave running jobs detached and watched, and hand back when any of these is true. The split is by what kind of thing went off the written path.

**The result needs a route decision**
- A stage's verdict is fail, its kill condition is met, or a second attempt would be needed.
- The falls pass and another line misses (speed, action jumps, calm standing), or one arm passes and the stage's main arm does not.
- A result contradicts the written prediction on a point given 70 % or more.

**The measure itself is in doubt**
- The reference policies no longer reproduce in a scoring run: walk61 and stand61 without the pack exceed 6 window falls of 60 at the doubled gain, or walk61's nominal speed is off by more than 30 % from 0.089 m/s.
- The feed check or an assertion in a scoring script fails for a reason that is not a typo or a path.
- The same fault appears twice and its cause is not found by one instrumented rerun.

**The written sheet no longer fits**
- Running the stage as written is impossible (a flag the launcher refuses, an audit that cannot pass for a structural reason, a missing asset) and the fix changes anything in the frozen list.
- The next stage has no approved sheet, or its sheet depends on a result that came out differently from what the sheet assumed.
- You notice a requirement in `REQUIREMENTS.json` that no cell or training term of the running stage covers.

**The owner or the robot is involved**
- Shawn states a new requirement or changes a decision: write his words into the contract in the same turn, then hand back.
- Anything that would put a model on the robot: the first with-pack test, fans on the ground, take-off. The test protocol is written by Fable and approved by Shawn.
- A step needs authority the contract does not give (money, a push, a deletion).

**How to hand back.** Add an entry to the stage's `history` in the contract: what was run, the numbers, which trigger above fired, and the one question that needs deciding. Then tell Shawn in one line: "需要交回 Fable：" plus the reason. He switches the session's model or opens a Fable session; that session starts from the contract and this file. Do not prepare the route decision yourself and do not start "the obvious next thing" while waiting.
