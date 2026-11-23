# Battery walk handover, 2026-11-22 night

**Superseded in part, 2026-11-22 22:45** by the route review under stage C2 of `TRAIN-CONTRACT.json` and the page `OVERVIEW.html` (data `overview.json`, built with `python3 ../flight-20261110/train/overview_build.py --dir .`). C1, C2 and C3 are killed; the warm-start fine-tune route is closed for this backpack. Stage S1 (Pollen's recipe from scratch on the current robot model) is proposed and waits for Shawn's approval. "Next steps" item 1 below (replay fit decides the next training) no longer holds: the replay and fit tools stay as tools, used only if S1 fails on the robot. Item 2 (next power-on: IMU stall guard, T6, the 3D scan) still holds; also remove or rewrite `~/duck-policy` on the A7Z, which names the failed set bw-c2-s2b.

Read first: `TRAIN-CONTRACT.json` (this folder, goal sheet and stages), `/Users/xiangzheng/code/robotics/microduck-sim/CURRENT-STATE.json` (current robot facts, read with `python3 ~/code/claude-config/scripts/state_check.py <file> --get <fact>`), `/Users/xiangzheng/code/robotics/microduck-sim/FAULTS.json` (`python3 /Users/xiangzheng/code/robotics/microduck-sim/faults_check.py`), `GAP-AUDIT.md`, `/Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/docs/SIM-TO-REAL-GAPS.md`. Previous session transcript: `/Users/xiangzheng/.claude/projects/-Users-xiangzheng-code-robotics/803fcd02-eb95-40f6-be2d-6127cf7c4ad1.jsonl`.

## Shawn's goal and current focus

- Goal: the robot with the new 3000 mAh battery backpack stands and walks again, and each round shrinks the sim-to-real gap, shared with the team repo so teammates do not train on a false sim ("我们做这些 ... 也是为了发现仿真和真机之间的gap，并不断缩小它").
- Train only when the sim reproduces the robot (servo trajectories and IMU, not only fall counts).
- Focus now (Shawn, 11-22 22:xx): "现在经历主要是仿真和真机的gap怎么close". He asked whether a model can be trained to make the sim imitate the robot, and whether the gap can be closed by mathematical means.

## Where it stands

- **C2 failed on the robot.** Both seeds stand in balance stand (no falls) but every straight walk fell. Turns are poor, and seed 2 turns look like skating ("跟自己在地上溜冰似的"). The contract C2 attempt 1 has verdict fail with `robot_result`. The sim had said seed 2 walks 8/8, so the sim is still wrong for walking and turning.
- **C3 is drafted as `proposed`, not launch-ready.** It has `blocked_on` items. Changes include:
  - joint-velocity noise tied to leg speed;
  - IMU pitch offset;
  - both robot start ways (direct from open-loop stand, and after a settled balance stand; C2 freezes after a settled stand61 in sim);
  - smoothed (EMA) velocity reward from delta `lowcmd` (under batreal noise standing still earns 1.12x walk61's reward per second, Kaggle audit bw-c2-audit);
  - tracking guard with yaw;
  - supply voltage range;
  - turn-in-place command range ±1.25.

  Do not launch C3 until the replay fit below closes the gap.
- **Robot: A7Z is powered off and the battery is charging.** `~/duck-policy` names `/home/radxa/policies/bw-c2-s2b` (seed 2). Switch back or deploy as needed at next power-on.

## Background work started in the old session (results land in this folder or the repos; check git log and files)

1. **Action replay and parameter fit** (most important).
   - The replay feeds the robot's logged servo goals into the sim from the robot's logged state. It compares joint and IMU divergence per window (stand, straight, left and right turn), C2 against walk61 on the 650 mAh pack.
   - It sweeps floor friction, servo friction, delay and backpack mass.
   - Then a joint CMA-ES or Nelder-Mead fit of friction, servo friction, kp, damping, delay, ankle zero per side and IMU offset, scored on held-out windows.
   - It also exports actuator-network training data (goal minus q, dq, cur_ma, battery history, next q) to an npz.
   - If no commit appears, redo it from this description.
2. **Gap ranking.** Replays Shawn's exact command sequence per attempt for both C2 seeds in sim. It ranks the per-attempt mismatches (fall time and direction, yaw per press, leg speed, foot slip, trunk pitch and roll) and runs the two cheapest confirming tests.
   **Result in (robotics 7d9b2b23, `gap-c2-20261122/SUMMARY.txt`).**
   - 20 C2 walk attempts were replayed in the fitted cell, 6 seeds each. The robot fell in 19 of 20; the sim fell in 11 of 120.
   - **Largest mismatch, agitation:** the robot's legs move much more, and it jumps between actions far more often. Turns: leg rms 2.2 vs 0.6-0.9 rad/s, jumps 18-19 vs 1-4 per s.
   - **Falls after letting go:** 8 of 11 robot straight falls came after the press ended; the sim did this in 1 of 72 runs.
   - **Pause freeze:** after a zero-command pause the sim never steps; the robot steps and falls.
   - **Turns:** the robot's hip yaw moves about 2.5x more per degree turned (slip proxy).
   - **Straight yaw drift:** -5 vs -0.2 deg/s.
   - **Test 1, one extra 20 ms action delay:** turns match the robot (leg rms 2.46/2.04 vs 2.21/2.17), but straight walks overshoot (46/48 falls). So the robot's extra latency is likely 0-20 ms.
   - **Test 2, joint-velocity noise:** ruled out as the main gap.
   - **Next, from the agent:**
     - sub-tick delay sweep at 5/10/15 ms;
     - `--stiction-scale 0.5` on the paused attempts;
     - `--floor-mu 0.3` and `--sole-torsion` on the turns, on top of the delay;
     - a `--yaw-torque` sweep for the drift.

   Fold these into the replay fit as delay and friction parameters.
3. Both may still be running in the old session; their notifications go there, not here. Look for new commits in `/Users/xiangzheng/code/robotics` touching this folder after 98c9e698.

## Next steps

1. Read the replay and fit results. Report to Shawn which channel diverges first, the fitted values, and the held-out error. Then decide: parametric fit enough, or train an actuator network (Hwangbo et al. 2019 style) from the exported data.
2. **At next robot power-on**, about 10 minutes, Shawn present:
   - **Deploy the IMU stall guard**, robotics `06f28ab5`, steps in FAULTS.json `imu-bno085-stall-1p9s`:
     1. `pgrep -af walk_wired` shows nothing.
     2. scp `mac/walk_brain.py`, `mac/walk_wired.py`, `pi/microduck_rt/imu_reader.py` and `pi/pi_imu_uart.py` to `~/rt/microduck-sim/guide/firmware/`.
     3. Check sha256 and run `~/.venvs/duck-policy/bin/python -m py_compile` on all four.
     4. Start with `~/duck-run.sh <tag>`.
   - **Run T6:** brain in monitor mode, torque off, a live IMU-rate view open first (Shawn needs feedback). Shawn flexes the IMU Dupont lead 20 s each at the A7Z header, the neck and the BNO end, then presses the backpack leads as the control.
   - **T5 runs by itself:** the new reader logs the BNO reset cause.
   - **Shawn will do a 3D scan** for the independent ankle and IMU check, via `scan-20261101/floor_truth.py`. The sim fit says ankle about 2.5 deg forward of the encoder plus IMU offset; no trim or zero goes on the robot without the scan.
3. **Team repo `microduck_rl`:** `f4da268c` (gate runs two starts) is committed and deliberately NOT pushed. With it the gate passes C2, which fails on the robot. Push it only once the gate reproduces tonight's robot falls, or reword it as ranking-only. Everything else on main is pushed: SIM-TO-REAL-GAPS.md, robot conditions as the `-CMU-Current` default, stand-still guards, battery guard sync and gate noise.
4. The robotics repo is not pushed (standing rule).

## Facts settled tonight (do not re-derive)

- **Count robot results by attempts.** Shawn presses keys in pieces, so per-segment counts were wrong. Use `c1_robot_vs_sim.attempts()`; IMU tilt decides falls; no hand tags. In C2 stands Shawn touches the robot only before switching to fixed stand; those stands did not fall.
- **walk61 on the new pack fell in every attempt.** It is the known-bad reference; do not ask Shawn to re-run it.
- **Battery guard,** judged on the 10 s median: warn 7.0 V, stop 6.8 V, floor 6.6 V, clear 7.2 V. Deployed, robotics `b40ef08d`, team `1c98f835`. 7.4 V is the 2S nominal, so do not stop walking there.
- **Power path:** no whole-robot power loss after the 20:15 XT30 re-solder (boot list `robot-logs-20261122/a7z-final-1122/boots.txt`). The 21:51 power loss was the robot falling on its back switch.
- **IMU stalls are real BNO085 resets:** kernel NACK, normal brain timing, no IO block, not caused by agents copying data. They predate the pack, at 5x the rate since the 11-22 refit. The top suspect is a marginal Dupont contact on the IMU lead.
- **The brain's walking turn input** is clamped to 1.0, robotics `1cb4dfeb`, deployed. Turns in place stay at 1.25 because C2 only steps in place above about 1.0. Straight-walk falls continued with the clamp, so they are the policy or the plant, not the heading input.
- **Stand forward lean** is not backpack mass; heavier or further-back mass leans the sim the wrong way. Sim match: ankle offset plus IMU offset (`cause_sweep_summary.txt`).
- **The battery is 110 g including its three leads** (listing scale photo 107.5 g). Do not ask Shawn to weigh it or take the backpack apart.
- **Copied off the A7Z before shutdown:** all 11-22 brain logs and stdout, the blackbox flight recorder (`a7z-final-1122/blackbox/`), journal and thermal, all under `robot-logs-20261122/`.

## Mistakes Shawn called out tonight (avoid)

- Proposing an inclined-plane friction test: the duck is articulated and falls. Friction is the sole-on-his-floor pair and comes from log fits only.
- Unclear robot instructions. Give one numbered list of exactly what to do on the robot, and why, in one message.
- A battery stop line at 7.4/7.2 V that blocked tests at 30 % charge.
- Claiming walk61 "walked 4 of 6" from command segments.
- Planning robot items the plan did not need: stands for the clamp test, re-running walk61.

## Late result: action replay and fit (robotics 61b70b34, `action-replay-20261122/summary.txt`)

- 417 one-second windows were replayed (C2, C1, and walk61 on the 650 mAh pack). The self-test error is under 1.3 deg on joints and under 2 deg on pitch at 0.3 s.
- **Standing is fixed by the fit.** A 9-parameter CMA-ES fit took the held-out stand loss from 27.8 to 0.76, and from 30.2 to 0.60 on walk61-650. Fitted values: foot friction 0.79, servo friction x2.05 (at the sweep edge), delay 0.5 ms, kp x0.86, ankle zero R +0.9 / L -3.2 deg, IMU pitch +1.4 / roll -2.3.
- **Walking and turning are untouched by any swept or fitted parameter** (walk loss 88.6 to 87.8):
  - In every walking window, for both C2 and walk61-650, the sim trunk pitches backward against the robot by about 23 deg at 0.3 s.
  - Trunk pitch diverges first, at about 0.07 s, then the knee.
  - The good robot is tracked no better than the bad one, so this is a model or replay-initialisation error common to both.
  - **Correction after the S1 session's review:** this is most likely the replay's walking initialisation, not the model.
    - The self-test is weak in walking: roll 8.6 deg at 0.3 s, and 8 of 10 windows pass 5 deg.
    - Only the initial trunk pitch moves the walking error.
    - walk61 walks closed-loop in this sim.
    - Separating test, not run: sweep the initial trunk forward velocity and pitch on the walk61-650 windows.
    - Use it only if S1 fails on the robot or Shawn asks.
- **Feet-flat IMU offset:** pitch +7.6 deg (C2) and +5.0 deg (650), against the fitted cell's -2. It cannot be separated from ankle zero without Shawn's 3D scan.
- **Actuator-network data:** `actuator_data.npz` (gitignored) holds 1.93 h at 50 Hz per joint, but only 16-29k moving samples per joint.
