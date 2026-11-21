# Flight training: handover to an executing session (Opus 5.5)

**In force from 2026-11-21 07:55 EST.** Section 0 is the state you take over (stage B2Y, a simulation yardstick, not yet started); sections 1 to 4 are the standing rules.

## 0. State at handover (2026-11-21 07:55 EST)

**Where things stand.** Stage B2 (with-pack walking training) is closed: both attempts failed, the route review is in the contract (`B2.route_reviews[0]`, decision `change_route`). Its finding: the line both attempts missed (walking action jumps at most 3.0 per 10 s in the nominal simulation cell) is not anchored on the robot, where the deployed walk61 reads 14 to 27 per 10 s by the same count. Nothing is running anywhere: no Kaggle kernel, no Mac mini job, no Modal app, no cron.

**What you run.** Stage B2Y (`kind` yardstick, `status` approved, no attempt opened yet): one scoring batch on the Mac mini, no training, 0 USD, 0 Kaggle hours, at most 3 wall hours, at most 2 attempts. Everything about it is in the contract's B2Y block: `question`, `cells` (episode, the cell list, the walk-window jump count, the seeds), `pass` (four lines a to d and what is only reported), `kill`, `attempt_1_draft` (hypothesis, prediction, command, launch_match). A fresh-context review was done and its findings are already worked into the block (`pre_launch_review`); do not reopen it.

**Your steps, in order.**
1. Write `train/b2y_score.py` and `train/b2y_score.sh` to the block's `cells` and `pass` exactly, on the pattern of `train/b2_score.py` and `train/b2_score.sh` (subcommands `chain`, `status`, `pull`, and `chain --dry`; contract assertions at start; detached on the Mac mini under `train/mini_lock.sh`; heartbeat `train/logs/b2y_score_heartbeat.txt`; results `train/out/b2y_score/summary.json`). Policies and the walk episode come from `train/b0_yardstick.py` (deployed set, `ckpt/ref_t2b`, `ckpt/ref_t1`, `runtime-overlay/models-ft3-it999`); the neck command is `brain_sim_check.py --neck-pitch`; the command speed of the t1 neck cell is 0.10 m/s. The new part is the count: jumps only on ticks from 2.0 s to 17.0 s (or to the fall), per 10 s of upright time inside that window, from a per-tick log of the action (the code path `train/ts3_jump_where.py` uses); keep the old whole-episode count beside it. `summary.json` gives per cell and condition: both counts (median, quartiles, number of episodes with a count), window falls, whole-episode falls, speed; then W, L, each of the lines a to d as met or missed, and the stage verdict.
2. Check the scorer before the batch, on the Mac mini, in at most 15 minutes: 3 episodes of walk61 at gain400 on seeds 5000 to 5002. The whole-episode count must equal what `b0_yardstick.py`'s code gives for the same episodes, and the walk-window count must be at most the whole-episode jump total. Then one episode of the t2b neck cell: the logged neck command must read -0.4. If either check fails, fix the scorer; if the fix would change a cell, a seed, the count or a line in the contract block, hand back.
3. Open the attempt from `attempt_1_draft` (real start time, verdict `running`, `launch_match` as drafted), run the contract checker until it prints OK, launch `python3 train/b2y_score.py chain`, start exactly one watcher (session cron sized to the job, about every 10 minutes), one line per tick.
4. When the status reads DONE: pull, record `attempts[0].result` (per cell both counts, falls, speed; W and L; each of a to d), `verdict` exactly as `summary.json` gives it, `evidence`, and the check against the prediction line by line; set the stage `passed` only on the scorer's PASS; add the B2Y card to `train/OVERVIEW.html` and update the "现在在跑什么" entry; append to `train/RUNLOG.md`; run the contract checker; commit locally only the files you changed; delete the cron.
5. Report to Shawn in Chinese with the numbers against the four lines, then hand back to the Fable session in one message. Every outcome is a hand-back: a pass leads to the next sheets (servo identification, then a new with-pack training sheet), a fail on (a), (b) or (c) to a second attempt only if the Fable session writes a new hypothesis. Do not open a second attempt yourself.

**Frozen.** The cells, seeds, the count, the limit form and the four lines of B2Y; B2's verdict (fail) and its saves, which this stage does not read; every line of the stages before it.

**Not yours.** The servo identification from robot logs, the next with-pack training sheet, B0U, B3, anything on the robot, the leftover `sim_bisect_*` folders on the mirror (deletion needs Shawn's word), the uncommitted edits in `microduck_rl` other than what the scorer needs to read (leave them; the team repository is not pushed).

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
