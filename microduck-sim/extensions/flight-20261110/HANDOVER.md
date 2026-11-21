# Flight training: handover to an executing session (Opus 5.5)

**In force from 2026-11-21 08:50 EST.** Section 0 is the state you take over (stage B2I, a simulation yardstick, not yet started); sections 1 to 4 are the standing rules.

## 0. State at handover (2026-11-21 08:50 EST)

**Update 2026-11-21 09:10 EST, read this first.** Attempt 1 of B2I is invalid: it stopped at the check before the grid because the sheet named the current model for a probe taken on the 2026-10-15 build. The contract's B2I block is amended (`method.step_A_model`, `method.step_fraction`, `method.step_A_check_first`, `attempt_2_draft`, `attempt_count_note`); lines, bands, grid and cells are unchanged. What changes for you: (1) step A, and only step A, runs on the 2026-10-15 model (`cmu/whole/dynamics/asbuilt-20261015/asbuilt.config.json` with its own mass manifest) with the STAND pose of commit `8a1f1434`'s `stand_pose.py` as the base; step B stays on the current model as in `b2y_score`; (2) the step fraction is defined in `method.step_fraction` (out-steps, 0.3 s means); the robot logs of that night are gone, do not search again; (3) the check before the grid is `method.step_A_check_first` as now written: upright at P 400, 800 and 1200 at 7.4 V and 7.1 V, and 0.75 to 1.15 at 7.4 V; (4) open the attempt from `attempt_2_draft`; step B seeds are 8000 to 8059 and 8100 to 8159 (walk61's second set). The check runs inside the opened attempt as before. This is the last attempt under the sheet: if the check fails again, record the attempt invalid with the per-joint numbers and the tilt trace and hand back. Steps 3 to 5 below otherwise stand, with `attempts[1]` in place of `attempts[0]`.

**Where things stand.** Stage B2Y is closed with the scorer's PASS, and the designer's reading is in the contract (`B2Y.designer_reading`): the gain400 walk-window count is not adopted as a with-pack pass line, because it does not separate t2b's neck walk from its default-head walk (margin 0.92, under the stage's own smallest resolvable difference of 1.25) and the cell drops walks the robot completed. gain400 stays a filter that rejects. Nothing is running anywhere: no Kaggle kernel, no Mac mini job, no Modal app, no cron.

**What you run.** Stage B2I (`kind` yardstick, `status` approved, no attempt opened yet): fit the runtime simulation's servo friction to the robot's small-step probes of 2026-10-15, then check the fitted simulation at the robot's own gain 200 against robot facts the fit did not use. No training, no robot, 0 USD, 0 Kaggle hours, at most 4 wall hours on the Mac mini, at most 2 attempts. Everything is in the contract's B2I block: `question`, `method` (the tool to write, the check before any grid, step A, the probe checks outside the choice, step B, the rule for a second attempt), `pass` (seven lines and what a pass means), `kill`, `attempt_1_draft`. A fresh-context review was done and all 11 findings are worked into the block (`pre_launch_review`); do not reopen it.

**Your steps, in order.**
1. Write `train/b2i_score.py` and `train/b2i_score.sh` to the block's `method` and `pass` exactly, on the pattern of `train/b2y_score.py` and `.sh` (subcommands `chain`, `status`, `pull`, `chain --dry`; contract assertions at start; detached on the Mac mini under `train/mini_lock.sh`; heartbeat `train/logs/b2i_score_heartbeat.txt`; results `train/out/b2i_score/summary.json`). The new parts, all additive, with every default leaving today's behaviour unchanged:
   - `brain_sim_check.py --bam-load-friction-scale` beside `--bam-friction-scale` (line 1081 block): multiplies only the six `load_friction_*` terms. Applied after the all-terms scale, so the two multiply.
   - The probe replay: `stance_switch.py`'s `run_sim` (line 177, with `stance_poses_small.json`) loads the model directly and ignores the knobs; make the replay apply both friction scales, `--stiction-hard`, the stand gain (400, 800, 1200, 200) and the voltage (7.1 V). Add the lifted variant: trunk fixed in the air, feet off the floor.
   - The step fraction: use the analysis that produced the robot's recorded fractions. Find the 2026-10-15 robot logs (E1 gain sweep, `e2_lifted_kp400.jsonl`, `e2_lifted_kp200.jsonl`; search `guide/firmware/mac/` and its run folders, then `transcript_search.py` for their path); where they are on disk, run the same analysis on them and print robot and simulation per joint side by side. If they cannot be found, use the recorded robot ranges in the block and say so in the result.
   - Step B reuses `b2y_score.py`'s episode, counts, KP_RL reset and assertion, with the chosen friction setting passed to every episode, and the control with both knobs at 1.
2. Checks before the batch, on the Mac mini, at most 15 minutes: (a) three episodes of walk61 at gain400 on seeds 5000 to 5002 through the edited `brain_sim_check.py` with no new option must reproduce `train/out/b2y_score/` episode for episode (the edit changed nothing by default); (b) `method.step_A_check_first`: the replay with both knobs at 1 gives loaded P 400 fractions of 0.75 to 1.15 on the leg joints. If (b) fails, hand back with the per-joint numbers; do not adjust the replay until it matches.
3. Open the attempt from `attempt_1_draft` (real start time, verdict `running`, `launch_match` as drafted), run the contract checker until it prints OK, launch `python3 train/b2i_score.py chain`, start exactly one watcher (session cron sized to the job), one line per tick.
4. When the status reads DONE: pull, record `attempts[0].result` (the grid's fit table, the chosen setting, the probe checks, per cell both jump counts, window falls, falls inside the walk command, speed, the control beside each; then each of lines 1 to 7), `verdict` exactly as `summary.json` gives it, `evidence`, and the check against the prediction line by line. Set the stage `passed` only on the scorer's PASS. If step A finds no fit, that is a failed attempt: record it, step B does not run. Add the B2I result to its card in `train/OVERVIEW.html` and update the "现在在跑什么" entry; append to `train/RUNLOG.md`; run the contract checker; commit locally only the files you changed; delete the cron.
5. Report to Shawn in Chinese, plain words, numbers against each line, then hand back to the Fable session in one message. Every outcome is a hand-back. Do not open a second attempt yourself: `method.attempt_2_rule` binds it, and the Fable session writes its hypothesis.

**Frozen.** B2I's bands, grid, joints left out, cells, seeds, counts and seven lines; every verdict and line of the stages before it. If the tool cannot do what a line asks, hand back; do not substitute.

**Not yours.** The next with-pack training sheet, any training environment (`microduck_rl` is read only here; its uncommitted edits stay as they are and the team repository is not pushed), anything on the robot or the A7Z, B0U, B3, the leftover `sim_bisect_*` folders on the mirror (deletion needs Shawn's word).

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
4. **Score and record.** Fetch, apply the stage's selection rule and `pass.metric` as written, fill `result`, `verdict` (pass or fail) and `evidence`, and write the check against the prediction line by line, including where the prediction was wrong. Update `train/OVERVIEW.html`, append to `train/RUNLOG.md`, commit locally with only the files you changed.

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
