# Flight pack walking model: one sub-task per fresh session

Written 2026-11-21 by the Fable main session at Shawn's request ("我们需要每次开一个新的对话，然后拆成一系列子任务去落实 ... 写一个交接单，我们新开一个会话做").

## The outcome (do not restate it in other words)

Shawn, 2026-11-20 14:41: "先不开，我们要先做一个能用背包走路和起飞的模型起来". Progress is counted only as: a with-pack model that stands and walks on the real robot. Shawn, 2026-11-21: "还没有能用的带包走路模型，就是没进展". The robot goes with him on 2026-12-05; all robot work ends before that.

## How every session starts and ends

1. Read `train/OVERVIEW.html` (generated from `train/overview.json`) and the stage named below in `TRAIN-CONTRACT.json`. Read robot facts only from `../../CURRENT-STATE.json`.
2. Do only the sub-task below that Shawn names. If the work wants to move to a different sub-task, stop and say so in one line; do not follow it.
3. Before ending: update `train/overview.json`, run `python3 train/overview_build.py`, append to `train/RUNLOG.md`, commit locally only your files (no push).
4. The robot is the judge. When simulation cannot decide a question, the next step is a short robot run with Shawn, asked for in the first message, never another simulation round.

## Sub-tasks, in order

### 1. Robot trial of last night's save with the pack (stage B2R)
- Goal: with the pack fitted and the fans unpowered, does `train/ckpt/b2d_250` stand and walk on the robot.
- State 2026-11-21: stage written (proposed), fresh-context review running in the main session, sheet due to Shawn by 13:00. Needs his approval, the pack fitted, and about 40 minutes of him at the robot.
- Done when: the stage has a judged attempt with the robot logs copied to the Mac, the deployed set is restored and read back, and the overview's first gap row says what the robot did.

### 2. Measure the real servos under the pack and make the simulation match (replaces B2F and B2H)
- Goal: a simulation whose leg servos behave like the real ones with the pack's weight on them, checked against logs recorded in sub-task 1's session (the October probe's logs are gone, only a note remains).
- Inputs: `../../guide/firmware/mac/stance_switch.py` (the October probe), `train/b2f_fit.py`, `train/b2f_friction.py`, B2I's route review in the contract.
- Done when: the fitted simulation reproduces the new probe logs within bands written before the fit, and ranks walk61, t2b and T1 the way the robot did on seeds it was not fitted on. If it cannot, say so and stop; calm is then judged on the robot only.

### 3. Next training round: the recipe that was calm on the robot, plus the pack
- Goal: a with-pack walker trained the way t2b was (walk61 start, actions anchored to walk61, 2026-10-30, calm on the robot with the default head), with the pack as the one change. Last night's recipe differed from t2b's in more than ten places (start point, no anchor, rewards, randomisation).
- Inputs: t2b's recipe lives only on branch `cmu/grasp` (`../../microduck_rl-grasp/cmu/finetune/modal/finetune_worker.py`, DELTA_T2B) and has no flight-pack variant; the pack payload lives in `../../microduck_rl/cmu/finetune/flight/flight_worker.py`. Open question to settle in the sheet: what the anchor targets when the body carries the pack.
- Needs: a contract stage with robot anchors on its pass line (the checker now refuses a pass line without them), a fresh-context review, Shawn's approval, then Kaggle (26 free GPU hours left this week on 2026-11-21, about 1.5 h per run).
- Done when: the save is scored and has had its own robot trial (same procedure as sub-task 1).

### 4. Fan thrust and take-off (not started)
- Starts only after a with-pack walker stands and walks on the robot. Thrust as an input, leg load changing with thrust, take-off and landing. Needs the flight controller stack fitted.

## Timeline proposed 2026-11-21 10:30 (sent to Shawn in the planning session; not yet confirmed by him)

Shawn, 2026-11-21, on fitting the pack for the robot trial: "嗯，可以把它拼起来，然后装到真机上看看，这个没问题。" The sheet's hand-copy item still needs his explicit yes.

- 11-21: Shawn builds the pack (`guide/dist/FLIGHT-PACK-BUILD.html`) and fits it. The walk trial needs the pack's weight and shape only; the routed wiring is 66 g of 991 g, so the soldering and wiring steps may follow the trial. Sub-task 1 and the with-pack servo probe run in one robot session. The sub-task 3 training sheet goes to Shawn the same evening, with the day's robot numbers as its anchors; the run goes overnight on Kaggle.
- 11-22 onward: one round a day (overnight run, morning score, about 30 minutes of Shawn at the robot). Sub-task 2 runs beside it on the Mac mini, one day at most; if the simulation does not match the new probe logs it is dropped and calm is judged on the robot only.
- 11-25: checkpoint. A with-pack walker that passes sub-task 1's line on the robot opens sub-task 4.
- 11-27: cut-off. Without such a walker by this date, take-off is out for this trip and Shawn is told that day.
- 12-03: last robot day (proposed); 12-05 flight.
- Hardware for sub-task 4 that needs no walker (fan and ESC wiring, a bench thrust measurement of the four fans on a scale) can be done by Shawn any day; no thrust training before the walker passes.
- The friction fit started 09:36 on the Mac mini (stage B2F) is left to end by its own 90-minute clock. No second attempt and no B2H today; its chosen setting, if any, is a candidate that sub-task 2 checks against the new with-pack probe logs.

Open design points, named for the sessions that meet them:
- Leg torque: `leg_load.json` gives the static single-leg figure (one leg carries everything): hip roll 43 % of the model's 0.96 N m limit with the v7 pack, 20 % without. Walking impact comes on top, and the 0.96 N m limit has not been checked on the real servos at the 7.6 V rail. Read servo current with the pack on in sub-task 1's session (`guide/firmware/pi/current_watch.py`).
- Sub-task 3: at KP 200 the joints sag about twice as far under the pack, so an anchor on walk61's raw actions penalises the offset the pack needs. The sheet must say what the anchor targets.
- Sub-task 4: the load on the legs falls from about 1950 g to zero as thrust rises, so the feet lose grip while the fans gain authority; who holds attitude during that hand-over (leg policy or flight controller) and the fans' thrust lag are not designed yet.

## What went wrong before (so it is not repeated)

- The pass line for "calm" (3 action jumps per 10 s) was a simulation number never checked on robot logs; the deployed walk61 reads 14 to 27 there.
- After that, three sessions went into repairing the simulation's ruler instead of asking for a robot run. The with-pack model was not tried on the robot once.
- The overview page grew to 95 kB of stage cards and hid both facts.
