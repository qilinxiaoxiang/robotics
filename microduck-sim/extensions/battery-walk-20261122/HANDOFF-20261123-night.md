# Handoff: battery-walk S2 robot trials (state at 2026-11-23 23:35 EST)

For the agent that takes over line W of the battery-walk effort. `R` = `/Users/xiangzheng/code/robotics/microduck-sim`, `E` = `R/extensions/battery-walk-20261122`, `T` = `R/microduck_rl`, `MM` = the Mac mini mirror of `E`: `/Users/shawnxiang/code/flight-train-mirror/robotics/microduck-sim/extensions/battery-walk-20261122`. The earlier handoff `E/HANDOFF-20261123.md` covers S1 and the work before S2; this file covers the S2 robot evening only.

## 1. Summary

- All four S2 policies (bw-s2c-b2, -a1, -a2, -b1) ran on the robot on 2026-11-23 between 22:58 and 23:27, driven by Shawn with the phone remote. None fell.
- Arm B (brain heading hold in training: b2, b1) held direction better than arm A (a1, a2) on the turn input, the measure the heading hold acts on: 0.389 and 0.41 against 0.455 and 0.556. Shawn judged b2 better at holding direction than a1 and a2 by eye. Each policy had 5 to 10 straight presses on one evening, so this is a direction, not a settled result.
- a1 is dead on the robot kill line (median slow yaw sd of its first 3 straight presses 31.6 deg/s, line 30).
- No policy has run the full pass-line routine, so none is judged pass or fail. Closest: b1, then b2.
- b1 froze once on the robot after a settled stand (a 6 s right turn produced no steps). The sim gate had flagged this defect for all four.
- Shared by all four: faster, shorter straight steps than walk61; toe-out (right hip yaw 8 to 11 deg from walk61 while walking); more stop-go in turns than walk61; slow backing at vx -0.4.

## 2. What the robot is doing now

- `~/duck-policy` on the A7Z names `/home/radxa/policies/bw-s2c-b1` (S2 arm B seed 1, two slots: walk61.onnx and stand61.onnx are both the candidate). The brain started 23:22 by `deploy_policy.py --restart` runs it; at 23:30 its command was walk mode, zero command, standing.
- A brain restart keeps servo torque (`R/CURRENT-STATE.json` fact `brain_restart_keeps_torque`). `deploy_policy.py --restart` restarts only when the command mode is monitor, off or stand (the phone app's 停 writes stand; fixed in team repo commit 5aa4226e, pushed).
- Current facts: `R/CURRENT-STATE.json` fact `walking_policy`. Read values there, not from this file.

## 3. Results per policy

All numbers are medians over straight presses at vx 0.25 held at least 1 s (Y3 rules, cut 0.4 s before a fall onset). Pass-line values: jumps over the first 3 s at most 6.5 per s, slow yaw-rate sd (0.6 s windows) at most 19 deg/s, turn-input sd at most 0.40 rad/s with no stretch at the 1.0 clamp, |net heading rate| at most 4.5 deg/s. References: walk61 good days 2.84 / 13.0 / 0.24; S1 seed 2 on the robot 12.3 to 13.3 / 30.6 to 36.4 / 0.47 to 0.56.

- **bw-s2c-b2** (arm B seed 2), 22:58 to 23:02: 2 walks (77.9 s with 14 presses, 17.5 s), 2 zero-command stands held (18.8 s, 56.9 s). 6 straight presses, 1 of 5 s. Jumps 6.59, slow yaw sd 17.6, turn sd 0.389, heading 1.15; presses 2 and 3 spent 21 and 29 % of ticks at the clamp. Kill line: first-3 slow yaw sd median 29.2 (alive by 0.8). Shawn: "看着不错，没有摔倒，走路也比较稳定。"
- **bw-s2c-a1** (arm A seed 1), 23:06 to 23:09: one walk of 113 s with 19 presses. 8 straight presses, 2 of 5 s. Jumps 8.19, slow yaw sd 30.4, turn sd 0.556, heading 6.75, up to 45 % at the clamp. KILLED (first-3 slow yaw sd 31.6, 48.5, 30.6). Shawn: turns stutter ("会转两步，然后停下来再接着转"), short shuffling steps, slow backing, weaker direction holding than b2.
- **bw-s2c-a2** (arm A seed 2), 23:14 to 23:20: log seconds 78 to 103 excluded (robot against a sofa after the first backward walk, until Shawn lifted it). 10 straight presses outside it, 3 of 5 s. Jumps 6.23, slow yaw sd 18.25, turn sd 0.455 (misses 0.40, above walk61's 11-04 to 11-06 level 0.43), heading 2.8, up to 22 % at the clamp. First-3 slow yaw sd 18.8, 17.4, 19.8. Zero-command stands only 4.7 s and 7.2 s. Shawn: turning a little smoother, "最大的问题就是后退退不动", toe-out on all three seeds tested so far.
- **bw-s2c-b1** (arm B seed 1), 23:22 to 23:27: one walk of 114.7 s with 16 presses; then zero-command stands of 18.4 s, 209.3 s and 82.6 s on the walk slot (full log), no fall. 5 straight presses, 3 of 5 s. All: jumps 6.62, slow yaw sd 23.7, turn sd 0.41, heading 0.2. The three 5 s presses: 6.62 / 15.9 / 0.334 / heading 0.1, one 6 % clamp stretch. First-3 slow yaw sd 24.9, 13.2, 15.9. Freeze at 63.4 s (section 4). Steps 3.47 Hz, amplitude 0.18 rad, the closest of the four to walk61.

## 4. Findings on Shawn's observations

Correction 2026-11-24: the Toe-out hip yaw numbers and the freeze description ("legs still", "about 2 s at zero command") in this section used a wrong joint order: the scripts read the log's `q` array in policy order, but `q` is in servo ID order, so the printed L / R were R_ankle and L_hip_yaw. The corrected hip yaw means (all S2 policies toe out more than walk61 on both feet), the corrected freeze reading (1.41 s at zero command, legs still moving until 0.14 s before the press) and the head, neck, backing and start-delay readings are in TRAIN-CONTRACT.json, stage S2, key `joint_reading_correction_20261124`, with the scripts and outputs in `robot-logs-20261123/s2-extra/`.

- **Stuttering turns.** Share of turn time with yaw rate (0.2 s windows) under 25 % of the press mean: walk61 good 0.15, S1 seed 2 0.14, b2 0.17, a1 0.21, a2 0.22, b1 0.22. All four turn faster than commanded (32 to 37 deg/s against 28.6; walk61 29.5). The 0.2 s window also counts the normal pause within each step, so it may not capture the "two steps, pause" rhythm Shawn describes; a measure on step-cycle scale has not been built.
- **Short shuffling steps.** Straight step rate and knee-difference amplitude: walk61 good 3.36 Hz / 0.17 rad, b2 3.93 / 0.12, a1 3.58 / 0.15, a2 3.84 / 0.13, b1 3.47 / 0.18. Confirmed for b2 and a2, mild for a1, absent for b1.
- **Slow backing.** The log has no position, so backward speed is not measured. Training samples lin_vel_x uniformly in (-0.4, 0.4) in the official recipe and in S2 (`--press-speed` changes only forward zero-turn environments), so the app's -0.4 is at the edge of the trained range. track_linear_velocity uses std sqrt(0.1) = 0.32 m/s, which pays 0.41 of the tracking reward for backing at 0.1 m/s when -0.4 is commanded. No gate case and no pass line checks backward. Backward step rate 2.2 to 3.0 Hz. No walk61 backward presses are in the reference logs.
- **Toe-out.** Hip yaw means while walking straight (raw joint angles, L / R): walk61 good -24.0 / -3.3 deg, S1 seed 2 -19.2 / -11.5, b2 -22.5 / -11.2, a1 -21.8 / -11.5, a2 -20.6 / -11.2, b1 -19.8 / -14.3. Every policy from our training holds the right hip yaw 8 to 11 deg from walk61 and the left 1.5 to 4 deg the other way, the same rotation sense on both feet. At zero command they are within a few degrees of walk61 (a1 right -9.6). The recipe's only constraint is the pose reward (weight 1.0), hip_yaw std 0.3 rad while walking and 0.1 at zero command (`T/src/mjlab_microduck/tasks/microduck_velocity_env_cfg.py` lines 198 to 214); walk61 was trained under the same term.
- **Freeze after a settled stand (b1).** At 63.4 s, after about 2 s at zero command with the legs still (leg joint change under 0.002 rad per tick), a 6.0 s right turn (brain turn input at the 1.25 spin clamp) produced 0.3 deg of yaw and no steps; a straight tap at 72.0 s did not start it either; the next right turn at 73.5 s started late and covered 200 deg in 8.5 s. The deploy gate reports "freezes after a settled balance stand in the paused start" for all four candidates; only b1 showed it on the robot this evening. Tick dump: `MM/robot-logs-20261123/s2-b1/freeze.py`.

## 5. Where the data is

Raw brain logs (the originals stay on the robot until deleted there):
- A7Z `~/duck-logs/`: `duck_wired_log_app1123-225839.jsonl` (b2), `duck_wired_log_deploy1123-230623.jsonl` (a1), `duck_wired_log_deploy1123-231414.jsonl` (a2), `duck_wired_log_deploy1123-232253.jsonl` (b1, still growing while the brain runs), each with its `duck_wired_*.out`.
- Full copies taken 23:30, on the Mac mini at `MM/robot-logs-20261123/s2-{b2,a1,a2,b1}/duck_wired_log_*.jsonl` and `.out`, and on the MacBook at the same names under `E/robot-logs-20261123/s2-*/` (not committed; 42 to 51 MB each). Copy script: `MM/robot-logs-20261123/pull_full.sh`.
- `log_trim.jsonl` in each `MM/robot-logs-20261123/s2-*` folder is the slice the analysis ran on (taken right after each trial; it covers every walking press, checked for b1 against the full log).

Analysis (committed in the robotics repo under `E/robot-logs-20261123/s2-*`; run on the Mac mini with `~/.venvs/flight-sim/bin/python` from inside the folder):
- `analyse.py LOG PREFIX`: straight presses with the pass-line measures, all presses by command, attempts(); writes `PREFIX_result.json` (b2_result.json, a1_result.json, a2_result.json, b1_result.json are committed).
- `turns.py LOG RESULT.json`: yaw change and jumps per non-straight press.
- `feel.py`: stop-go share in turns, step rate and amplitude, backward stepping, for walk61, S1 seed 2 and the S2 policies.
- `hipyaw.py`: hip yaw means while walking and at zero command.
- `freeze.py LOG FROM TO`: tick dump of a stretch.
- These import `E/straight-stability-20261123/straight_stability.py` (Y3 measures) and through it `fall-anatomy-20261123` and `c1_robot_vs_sim.py` (attempts()).

Records:
- Contract `E/TRAIN-CONTRACT.json`, stage S2: `robot_trial_b2_20261123`, `robot_trial_a1_20261123`, `robot_trial_a2_20261123` (with the excluded stretch), `robot_trial_b1_20261123`, `robot_comparison_20261123`.
- State: `R/CURRENT-STATE.json` facts `walking_policy` and `brain_restart_keeps_torque`.
- Policies: `T/cmu/finetune/kaggle/out/bw-s2c-b1/runs/{bw-s2c-b1,bw-s2c-b2}/model_4999.onnx` and `T/cmu/finetune/kaggle/out/bw-s2c-a1/runs/{bw-s2c-a1,bw-s2c-a2}/model_4999.onnx`; deployed sets on the A7Z at `/home/radxa/policies/bw-s2c-*` with a MANIFEST.json each.
- Commits (robotics repo, local only, not pushed): 6796a745 through dee4b592 and this handoff's commit. Team repo: 5aa4226e pushed to origin/main.

## 6. Open items

1. **The pass-line routine has not been run on any S2 policy.** It needs 5 straight presses of at least 5 s, 3 zero-command stands of 15 s, and 3 left plus 3 right turns of 6 s. b1 is on the robot now and is the closest; about 5 minutes of robot time. Do this before choosing the next training change.
2. **Next training change (needs Shawn's approval before any launch).** Candidates from this evening: tighten hip_yaw walking std in the pose reward (toe-out); train the start from a settled stand, which the gate already reproduces (freeze); measure backward speed at -0.4 in the sim with `brain_sim_check.py` on all four and on walk61 before deciding whether backing needs work. Estimated cost of a two-run continuation as in S2 arm A: about 1.5 Kaggle quota hours.
3. **Overview page** `E/OVERVIEW.html` is not updated with this evening's results (edit `E/overview.json`, rebuild with `cd R/extensions && python3 flight-20261110/train/overview_build.py --dir battery-walk-20261122`).
4. **Mac mini disk** was full (1 GiB free) at 23:10. A background cleanup agent was deleting caches and regenerable sim output; free space was 26 GiB at 23:30. Its final report had not arrived when this file was written. Raw robot logs (`~/duck-walks/raw`, every `robot-logs-*` folder) were excluded from deletion.
5. Still open from the earlier handoff: the turn line ("at most 1 fall in 6" against "no fall"), the gate's gyro noise level, the IMU stall guard deployment.

## 7. Rules that matter here

Chinese in chat with Shawn, plain and short, no tables. No training launch without his explicit nod for that stage. Robot results by attempts, IMU tilt decides a fall. Never parse a brain log on the A7Z; copy it off with a fixed byte count (`head -c N`) while the brain runs. Heavy analysis runs on the Mac mini.
