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
- State 2026-11-21 11:18: approved by Shawn ("嗯，可以把它拼起来，然后装到真机上看看，这个没问题。"); step 0, the deploy script's with-pack simulation gate, passed at 11:13 and 11:18 (b2d_250 stood in 5 of 5 real cases, the deployed set fell in 5 of 5; calm not shown). No robot run yet. 2026-11-21 17:30 the pack was redesigned and released as FlightPack-D2 (outer nacelle halves and clamp screws deleted; mass budget 920.1 g, was 991.0 g) and must be reprinted (H2S plates: Black 2 h 31 min, Orange 3 h 44 min), then built. Shawn, 17:32: "背包都要重新打印了，今天根本不可能上机，明天都不一定。" The trial waits for the built D2 pack and about 40 minutes of him at the robot; Pack mass has three accountings and no part has been weighed: the training environment's full pack is 955.1 g (`train/manifests/flightpack-load100.json`), the manifest the 11:18 gate used is 938.6 g (`flightpack-nominal.json`, an 11-10 snapshot; the contract used to say 955 g for it), and the D2 pack is 921.9 g in `mass_budget.json` and 957.4 g by `sim/manifest.py` (`train/manifests/flightpack-d2-nominal.json`, built by `train/make_d2_manifest.py`; the 35.5 g between them is wiring, connectors, straps and screws, and the generator may count the M3 stack hardware twice, about 12 g). Step 0 was rerun for the D2 pack at 17:44 (`zsh train/b2r_gate.sh flightpack-d2-nominal.json b2d-250-pack-d2` on the Mac mini) and passed: b2d_250 stood in 5 of 5 real cases (0.895 m at command 0.25, only 0.091 m at 0.2), the deployed set fell in 5 of 5 at 0.82 to 1.76 s; stress cases at 6.3 V, with dropped reads plus slow IMU, and on the bare-floor friction fell. The generator had no M3 hardware in its screw table (repaired 17:42, masses from nominal geometry). The robot deploy command names the D2 manifest. The save reaches the robot only through `deploy_policy.py deploy ... --payload-manifest ... --slots walk61,stand61`.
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

Shawn, 2026-11-21, on fitting the pack for the robot trial: "嗯，可以把它拼起来，然后装到真机上看看，这个没问题。" The hand copy was removed from the sheet on his objection the same day; the save goes through the deploy script's payload gate, which passed at 11:18.

- 11-21: Shawn builds the pack (`guide/dist/FLIGHT-PACK-BUILD.html`) and fits it. The trial is at full pack weight only, both batteries in and unplugged (the save was trained at full weight only; B2R review finding 4). The routed wiring is 66 g; without it the pack is about 925 g against 955 g simulated and 991 g in the mass budget, so the planning session's judgment is that the soldering and wiring steps may follow the trial if they would push it past today. Sub-task 1 runs in one robot session (sheet `train/SHEET-B2R.html`). The with-pack servo probe is not in that session: `stance_switch.py` cannot run on the A7Z without a code change, and the probe gets its own sheet under sub-task 2. The sub-task 3 training sheet goes to Shawn the same evening, with the day's robot numbers as its anchors; the run goes overnight on Kaggle.
- Changed 11-21 17:40 (pack reprint, no robot today): sub-task 3 no longer waits for sub-task 1's robot numbers and is the next fresh session. Its sheet goes to Shawn the same evening and the run goes overnight on Kaggle once he approves it. The run must cover the pack as it will be built, not one weight: the D2 pack is 922 to 957 g by the two accountings against the 955.1 g b2d_250 was trained on, nothing is weighed, and the wiring (66 g) may be fitted after the first trial, so the pack mass is varied over a range that holds all of these (the sheet names the range). The D2 manifest exists (`train/manifests/flightpack-d2-nominal.json`); the training environment's payload manifests (`make_payload_manifests.py`, `flightpack-load*.json`) still describe the 11-11 pack and are rebuilt from the D2 CAD in that session. Robot anchors for its pass line come from the robot logs that exist (walk61 without the pack); no with-pack robot log exists yet, and the sheet says so. When the D2 pack is built, one robot session tries b2d_250 (if the D2 gate lets it through) and the overnight save in the same sitting.
- Contract mechanics for that session: B2R is `running` and holds line B's one active stage while it waits for the pack. When Shawn approves the training stage, set B2R back to `proposed` (its approval and open attempt 1 stay; the checker accepts this, tried on a scratch copy 2026-11-21) and to `running` again when the pack is built.
- 11-22 onward: one round a day (overnight run, morning score, about 30 minutes of Shawn at the robot). Sub-task 2 runs beside it on the Mac mini, one day at most; if the simulation does not match the new probe logs it is dropped and calm is judged on the robot only.
- 11-25: checkpoint. A with-pack walker that passes sub-task 1's line on the robot opens sub-task 4.
- 11-27: cut-off. Without such a walker by this date, take-off is out for this trip and Shawn is told that day.
- 12-03: last robot day (proposed); 12-05 flight.
- Hardware for sub-task 4 that needs no walker (fan and ESC wiring, a bench thrust measurement of the four fans on a scale) can be done by Shawn any day; no thrust training before the walker passes.
- The friction fit (stage B2F) ended 10:59 with no setting that fits (790 settings); B2F is closed by a route review in the contract, and B2H does not run. The friction question moves to sub-task 2.

Open design points, named for the sessions that meet them:
- Leg torque is the tightest margin: static single-leg hip-roll torque with the pack is 0.41 N m of the 0.538 N m limit the training environment clamps at, 76 %. The one source is the `leg_torque_limit` fact in `../../CURRENT-STATE.json` (2026-11-21; `leg_load.py` now divides by that limit, the 43 % it used to print came from the MJCF force range, which is not in force). The real servos' own current limit has not been read. In simulation the with-pack walkers reach that clamp while walking (RUNLOG: p99 0.538 N m, 0.6 % to 40 % of steps at 95 % or more, by round). Sub-task 1's step 2 reads servo voltage and load with the deployed model standing under the pack before the new model is loaded.
- Sub-task 3: at KP 200 the joints sag about twice as far under the pack, so an anchor on walk61's raw actions penalises the offset the pack needs. The sheet must say what the anchor targets.
- Sub-task 4: the load on the legs falls from about 1950 g to zero as thrust rises, so the feet lose grip while the fans gain authority; who holds attitude during that hand-over (leg policy or flight controller) and the fans' thrust lag are not designed yet.

## What went wrong before (so it is not repeated)

- The pass line for "calm" (3 action jumps per 10 s) was a simulation number never checked on robot logs; the deployed walk61 reads 14 to 27 there.
- After that, three sessions went into repairing the simulation's ruler instead of asking for a robot run. The with-pack model was not tried on the robot once.
- The overview page grew to 95 kB of stage cards and hid both facts.
