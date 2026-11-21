# Flight training: handover to an executing session (Opus 5.5)

**In force from 2026-11-21 03:02 EST.** Section 0 is the state you take over (stage B2, attempt 2, running); sections 1 to 4 are the standing rules.

## 0. State at handover (2026-11-21 02:30 EST)

**How you take over.** The Opus 5.5 session "Microduck flight extension handover" scored attempt 1 (FAIL) and handed back. The Fable session opened attempt 2 on Shawn's approval ("现在开", 2026-11-21 about 00:22), amended the recipe after the pre-launch audits, pushed it at 02:25 and hands watching and scoring back to you. Start exactly one watcher (session cron, every 15 minutes) in your session; the Fable session runs none.

**What is running.** Stage B2, attempt 2, the last attempt of the stage (contract `attempts[1]`, verdict `running`). Kaggle kernel `shawnxiang9527/microduck-b2c-s04-seed1` **version 2**, two jobs on two T4s, pushed 2026-11-21 03:02, cap 1.7 h each, so it ends by about 04:50. Version 1 (pushed 02:25) stopped both runs at iteration 250 on the worker's reward guard, which a negative reward always trips at `--guard-fraction 0.0`: a tool fault, recorded in `attempts[1].guard_stop`, fixed in the worker, and the identical command was pushed again from iteration 0. Version 1 is not a result and gets no verdict. Before fetching version 2, move version 1's files aside so nothing mixes: `train/kaggle/out/b2c-s04-seed1` to `train/kaggle/out/b2c-s04-seed1_guardstop`, `train/out/b2_score_a2` to `train/out/b2_score_a2_guardstop`, and the four `train/ckpt/b2c_125`, `b2c_250`, `b2d_125`, `b2d_250` folders to names ending `_guardstop` (on the MacBook and on the mirror; `mv` with literal paths, nothing deleted). Both runs start from fq2 iteration 1999 and train delta `universal5_pack_s04f` (universal5_pack with the speed target at 0.4 of the command and a price of 70 on a fall), 1000 iterations, saves every 125: run A1 `b2c-s04-seed1` (seed 1), run A2 `b2d-s04-seed2` (seed 2). Status: from `microduck-sim/microduck_rl`, `python3 cmu/finetune/flight/kaggle_flight.py status b2c-s04-seed1`. Nothing runs on the Mac mini or on Modal.

**What is frozen.** The recipe and command (`attempts[1].one_change`, `command`), the pass line as tightened before the push (`attempts[1].pass_line`: the stage lines per run on the chosen save, at most 6 whole-episode falls of 60 in each of the six nominal-gain cells, and both runs' last saves at most 12 falls of 60 in the screening), the kill reading (`attempts[1].kill_reading`) and the prediction written before the push (`attempts[1].prediction`). The pre-launch audit story (`attempts[1].pre_launch`) is closed; do not rerun or re-judge it.

**Your steps, in order.**
1. While the kernel is RUNNING: one line per watcher tick, nothing else. A run that the worker's own guard stops early (low speed) is a result, not an error: score what was saved.
2. Kernel ERROR or CANCEL: read the kernel log, write what happened into the B2 `history`, tell Shawn. If Kaggle ended the session with no worker error (infrastructure), you may push the identical command from `attempts[1].command` once. A worker error (traceback, refused flag, failed load of the start policy) is a hand-back.
3. Kernel COMPLETE: from this folder run `python3 train/b2_score.py fetch --attempt 2`, then `python3 train/b2_score.py chain --attempt 2` (it pushes the files and starts `train/b2_score.sh chain` detached on the Mac mini under `train/mini_lock.sh`; never start the `.sh` by hand; one-line status with `python3 train/b2_score.py status --attempt 2`), and after the status reads DONE `python3 train/b2_score.py pull --attempt 2`. Expected 10 to 25 minutes. Results: `train/out/b2_score_a2/screen.json` and `summary.json`. The script asserts the contract's cells, seeds, thresholds and commands at start; if it exits 2, do not edit the assertion, hand back.
4. Record: `attempts[1].result` (chosen save per run, window falls in the 12 cells, whole-episode falls in the six nominal cells with the split before and after the stop command at 17.0 s, speed in the six walking cells, jumps in the nominal cells, both last saves' screening falls, each line met or missed), `verdict` exactly as `summary.json` gives it, `evidence`, and a line-by-line check against `attempts[1].prediction`. Set the stage `passed` only on the scorer's stage PASS. Update `train/OVERVIEW.html` (the B2 card and the "现在在跑什么" entry), append to `train/RUNLOG.md`, run the contract checker, commit locally only the files you changed, delete the cron with `CronDelete`.
5. Report to Shawn in Chinese with the numbers against the lines, then hand back to the Fable session. Every outcome ends in a hand-back: a pass leads to the thrust training sheet (B3), which has no attempt draft and no approval yet; a fail is the second failed attempt, the stage stops, and the route review is Fable work. Do not open a third attempt and do not draft the route review.

**Not yours tonight.** The thrust yardstick B0U (its cells must be re-run on the CAD fan geometry; it is `proposed` and cannot launch while B2 runs), the B3 sheet, the full take-off and landing yardstick, the leftover `sim_bisect_*` folders on the mirror (deletion needs Shawn's word), the uncommitted edits in `microduck_rl` (leave them; the team repository is not pushed).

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
