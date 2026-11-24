# S3 launch commands (2026-11-24)

Run from `/Users/xiangzheng/code/robotics/microduck-sim/microduck_rl`. Every job continues bw-s2c-b2
(`cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt`, sha256 `9fe68ec09a85caf6...e9f11e`)
on the current body (`--model current`, manifest sha256 `be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a`,
918 g) under the robot condition set with S2 arm B's command flags. Arm W0 adds nothing; arm Wh adds the settled-start
press, the deployed command path and the phone head (`src/mjlab_microduck/tasks/cmu_press_commands.py`).

## 1. Smoke pair (run 2026-11-24 02:52)

```
python3 cmu/finetune/kaggle/kaggle_job.py push scratch --run-name bw-s3-smoke-w0 --pair-run-name bw-s3-smoke-wh -- --seed 1 --model current --conditions robot --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --early-stop-iter 0 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --num-envs 64 --max-iters 6 --save-interval 2 --metric-interval 2 --max-hours 0.25 -- --seed 1 --model current --conditions robot --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --early-stop-iter 0 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --settled-start-share 0.5 --press-path deployed --phone-head-share 0.3 --settled-start-max-wait 4 8 --num-envs 64 --max-iters 6 --save-interval 2 --metric-interval 2 --max-hours 0.25
```

Fix needed before it would push: `kaggle_job.py` checked the scratch preset's flags only against the text of
`scratch_worker.py`, so the four press flags (added by `cmu_press_commands.add_press_arguments`) were refused. It now
also reads the flag modules in `PRESET_FLAG_MODULES` (test `test_kaggle_push_accepts_the_press_flags` in
`cmu/finetune/kaggle/test_press_commands.py`).

State: still QUEUED on Kaggle at 03:40 (pushed 02:52), left queued by the main session's decision. The smoke that
counts ran on AWS instead (below).

### AWS smoke and wave-1 launches (as run, from `extensions/battery-walk-20261122/`, recorded in
`extensions/flight-20261110/train/aws/launches.jsonl`)

The worker command each instance ran (aws_bw.py adds `--root "$OUT/runs" --run-name <run> --gpu --rate-per-hour`,
`--init-sha256` and a `--max-hours` from the dollar cap):

- bw-s3-smoke-wh (g5.xlarge spot, $0.6 / 0.5 h cap, finished 03:16): `scratch_worker.py ... --seed 1 --model current
  --conditions robot --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt
  --early-stop-iter 0 --expect-manifest-sha be3d2984... --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law
  brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --settled-start-share 0.5 --press-path deployed
  --phone-head-share 0.3 --settled-start-max-wait 4 8 --num-envs 256 --max-iters 12 --save-interval 4
  --metric-interval 2 --max-hours 0.25`
- bw-s3-w0-1 and bw-s3-w0-2 (g5.xlarge on-demand, $1.2 / 1.1 h cap each, launched 03:13): W0 flags of section 2, seeds
  1 and 2, `--max-iters 1000 --max-hours 0.844`.

### Smoke pass list (bw-s3-smoke-wh, AWS; outputs `mac-mini:~/code/microduck-train-aws/bw-s3-smoke-wh/out/`)

- rc 0: PASS (`status.json` exit 0, `stop_reason` "max_iters reached", final iteration 5011).
- body: PASS. `[scratch] body: ... sha256 be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a` and
  `body built: total mass 918.00 g`.
- init checkpoint: PASS. `init_checkpoint` sha256 9fe68ec0...e9f11e, source_iter 4999, first_iteration 5000, lr
  restored 3.84e-4; action std after load mean 0.221 (min 0.184, max 0.278); the brief expected about 0.18, which is
  the minimum, not the mean.
- run_record.json: PASS. Has `body`, `command_options` (heading hold brain 3 to 4.5, trim +-0.35, press speed share
  0.5), `commands`, and `press` (settled_start_share 0.5, press_path deployed, phone_head_share 0.3, quiet 0.05 m/s and
  0.10 rad/s, dwell 1 to 4 s, hold 2 to 6 s, max_wait 4 to 8 s).
- press metrics: present. Last row (iteration 5010): settled_share 0.50, settled_pressing 0.16,
  settled_presses_per_episode 0.0078, settled_timeout_share 1.0, settled_mean_wait_s 4.45. Every press in the smoke
  came from the wait limit, none from the quiet rule (the smoke covers 12 x 24 ticks = 5.8 s).
- ONNX: PASS. `model_5011.onnx` input obs [1, 61], output actions [1, 14].
- resume from the smoke's own last save: NOT RUN (Mac mini lock busy; not attempted on AWS).
- the W0 half of the smoke pair: not run on AWS (W0 launched directly; its flags are S2 arm B's, which passed the S2
  smoke).

### Why the quiet rule did not fire in the smoke

The deterministic stand-speed read (section 4) shows frozen b2 at an exactly zero command meets both quiet thresholds
on 85 % of ticks, and 63 of 64 envs have a quiet stretch of at least 1 s. So the thresholds are not the blocker for
the deterministic policy. Not yet tested: training samples actions with std about 0.21 around the mean, which likely
keeps the trunk above 0.10 rad/s, and the 5.8 s smoke is short next to a 1 to 4 s dwell after reset transients.

## 2. Wave 1, arm W0 (control): seeds 1 and 2, one paired session

```
python3 cmu/finetune/kaggle/kaggle_job.py push scratch --run-name bw-s3-w0-1 --pair-run-name bw-s3-w0-2 -- --seed 1 --model current --conditions robot --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --max-iters 1000 --early-stop-iter 0 --max-hours 2 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 -- --seed 2 --model current --conditions robot --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --max-iters 1000 --early-stop-iter 0 --max-hours 2 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35
```

## 3. Wave 1, arm Wh (full package): seeds 1 and 2, one paired session

```
python3 cmu/finetune/kaggle/kaggle_job.py push scratch --run-name bw-s3-wh-1 --pair-run-name bw-s3-wh-2 -- --seed 1 --model current --conditions robot --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --max-iters 1000 --early-stop-iter 0 --max-hours 2 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --settled-start-share 0.5 --press-path deployed --phone-head-share 0.3 --settled-start-max-wait 4 8 -- --seed 2 --model current --conditions robot --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --max-iters 1000 --early-stop-iter 0 --max-hours 2 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --settled-start-share 0.5 --press-path deployed --phone-head-share 0.3 --settled-start-max-wait 4 8
```

## 4. Incentive audit (Wh command distribution)

Run on AWS (Mac mini lock held by another job over 5 minutes), finished 03:32, outputs copied to
`s3-launch-20261124/audit/` (`bw-s3-audit-wh.json`, `bw-s3-audit-wh-stand.json`, `job.log`):

```
python3 aws_bw.py launch --run bw-s3-audit-wh --market spot --dollars 0.6 --hours 0.5 --worker cmu/finetune/kaggle/scratch_audit.py --flags='--conditions robot --model current --device cuda:0 --envs 64 --steps 0 --stand-read --walker cmu/whole/runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx --stand cmu/whole/runtime-overlay/models/stand61.onnx --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --press-speed-share 0.5 --settled-start-share 0.5 --press-path deployed --phone-head-share 0.3 --settled-start-max-wait 4 8 --sway-amp 0.15 0.3 --sway-hz 1.5'
```

### Stand-speed read: frozen bw-s2c-b2, command block 0, 64 envs, 10 s, first 1 s skipped, deterministic

- robot conditions: angular speed p10 0.009, p50 0.029, p90 0.215, p99 1.58 rad/s; planar speed p10 0.0005, p50
  0.002, p90 0.019, p99 0.193 m/s. Both thresholds met on 85.2 % of ticks (angular alone 85.2 %, planar alone 94.2 %).
  Longest quiet stretch per env: min 0.92 s, p50 3.38 s, max 5.42 s; 63 of 64 envs reach 1 s, 20 reach 4 s. No falls.
- robot conditions without the push event: angular p90 0.059, p99 0.208; quiet 97.4 %, longest stretch p50 6.42 s.
- official conditions (pushes on, no robot conditions): quiet 89.3 %, longest stretch p50 4.38 s.
- Which threshold fails, and why: the angular one, in the tail only (p95 0.61 rad/s with pushes, 0.077 without), with
  leg joint speed p99 2.1 rad/s against 0.16 without pushes. The misses are push recoveries (steps after a push), not
  sway or stepping in place: median roll / pitch / yaw rates are 0.004 / 0.022 / 0.010 rad/s.
- Walking presses for margin (same read, command fed to the actor): forward 0.25 m/s angular p10 0.23, planar p10
  0.095, reads quiet on 0.02 % of ticks; turn in place 0.5 rad/s angular p10 0.34 to 0.37, quiet 0.7 to 2.1 %.
- Threshold proposal: none needed for the deterministic stand (85 % already meets the 80 % target). If a wider gate is
  wanted, 0.15 rad/s and 0.05 m/s give a stand quiet share of 88 % (longest stretch p50 4.12 s, all 64 envs reach 1
  s) while walking presses read quiet on at most 2.3 % of ticks.

### Incentive audit: Wh command distribution, 64 envs, one whole episode (1005 ticks), deterministic

Reward per second during presses (settled envs, press phase) / whole-episode return / falls:

- walker (bw-s2c-b2): 6.919 / 134.72 / 7 falls; forward-press speed 0.061 m/s, turn-press yaw rate 0.69 rad/s;
  presses per settled episode 2.0, timeout share 0.59, mean wait 5.2 s.
- zero action (stand still, ignores presses): 3.684 / 2.49 / 1696 falls; ratios 0.53 press, 0.02 return.
- stand61: 3.736 / 20.87 / 264 falls; ratios 0.54, 0.15.
- never quiet, zero action plus a 1.5 Hz sine on neck_pitch and head_pitch (0.15 and 0.3): falls 1798 and 1883, no
  press reached (each env fell first), return ratio 0.02.
- b2 fed a zero twist plus the same sine (stands as b2 stands, ignores presses; quiet on 65 % and 57 % of its waiting
  ticks, so it is not never-quiet): amplitude 0.15: 6.159 / 122.89, ratios 0.890 press, 0.912 return; amplitude 0.3:
  6.038 / 127.37, ratios 0.873, 0.946.

Verdict: FAIL (line 0.9). The zero-action, stand61 and pure never-quiet standers fail far below the line because they
fall; the policy that ignores presses but stands like b2 earns 0.87 to 0.89 of b2 during presses (under the line, by
a small margin) and 0.91 to 0.95 of it on whole-episode return (over the line). b2 itself barely answers a forward
press through the deployed path (0.061 m/s against 0.25 commanded), which is why ignoring presses costs so little.
A true never-quiet stander that does not fall was not found: the sine on the head joints, on top of the zero action,
knocks the default-pose stand over; on top of b2 it does not keep the trunk above the quiet thresholds.

## 5. Quota

Kaggle (`kaggle_job.py quota`): before the smoke push 02:52 GPU 19.29 h used, 10.71 h left of 30 (reset 2026-11-28
00:00); at 03:40 the same (the smoke never left the queue). AWS this session: bw-s3-audit-wh spot, 628 s uptime at
spot $0.79/h (about $0.14, cap $0.58).
