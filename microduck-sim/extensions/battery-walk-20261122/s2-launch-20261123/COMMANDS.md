# S2 push commands (prepared 2026-11-23, not run)

Run from `/Users/xiangzheng/code/robotics/microduck-sim/microduck_rl`. Each command is one paired Kaggle session (two
jobs, one per T4). Push the smoke pair first and fetch it; push the two arms after it completes.

Both arms train on the current body: `--model current` = battery-v2m5-w918-20261123, printed-mesh soles, manifest
`cmu/model/manifests/battery-v2m5-w918-20261123.json`, sha256 `be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a`
(the value in `cmu/model/current.json`). No foot-contact variant (Y2 failed; sole1/box1 stay opt-in and unused). Every
job continues S1 seed 2 (`model_3999.pt`, sha256 `d121cbcd...cf9a59`) for 1000 more iterations under the robot
condition set, with half of the forward straight-walk bucket at the robot's 0.25 m/s press speed.

## 1. Smoke pair (arm A flags / arm B flags, seed 1, S1 smoke sizes: 64 envs, 6 iterations)

```
python3 cmu/finetune/kaggle/kaggle_job.py push scratch --run-name bw-s2c-smoke-a --pair-run-name bw-s2c-smoke-b -- --model current --seed 1 --conditions robot --init-checkpoint cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.pt --early-stop-iter 0 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --num-envs 64 --max-iters 6 --save-interval 2 --metric-interval 2 --max-hours 0.25 -- --model current --seed 1 --conditions robot --init-checkpoint cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.pt --early-stop-iter 0 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --num-envs 64 --max-iters 6 --save-interval 2 --metric-interval 2 --max-hours 0.25
```

Pass: both jobs rc 0; each log shows `[scratch] body: ... sha256 be3d2984...` and `body built: total mass 918.00 g`;
`run_record.json` has `body`, `command_options` and `commands`; the metrics rows carry `press_share` (about 0.1) and,
for smoke-b, `hold_share` (about 0.2), `hold_abs_wz`, `hold_sd_wz`, `hold_clamp_share`; ONNX written.

## 2. Arm A: robot conditions + press speed

```
python3 cmu/finetune/kaggle/kaggle_job.py push scratch --run-name bw-s2c-a1 --pair-run-name bw-s2c-a2 -- --model current --seed 1 --conditions robot --init-checkpoint cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.pt --max-iters 1000 --early-stop-iter 0 --max-hours 2 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 -- --model current --seed 2 --conditions robot --init-checkpoint cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.pt --max-iters 1000 --early-stop-iter 0 --max-hours 2 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5
```

## 3. Arm B: arm A + the brain's heading hold on every forward straight-walk env

```
python3 cmu/finetune/kaggle/kaggle_job.py push scratch --run-name bw-s2c-b1 --pair-run-name bw-s2c-b2 -- --model current --seed 1 --conditions robot --init-checkpoint cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.pt --max-iters 1000 --early-stop-iter 0 --max-hours 2 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 -- --model current --seed 2 --conditions robot --init-checkpoint cmu/finetune/kaggle/out/bw-s1-cur-s1/runs/bw-s1-cur-s2/model_3999.pt --max-iters 1000 --early-stop-iter 0 --max-hours 2 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --press-speed-share 0.5 --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35
```

What the arm B flags do (`src/mjlab_microduck/heading_hold.py`): every env in mjlab's forward zero-turn bucket
(`rel_forward_envs` 0.2, so about 20 % of envs at a time) gets the brain's straight-walk law: PI on the heading error
with KP = K drawn per env per resample in [3, 4.5], KI = K x 2/3, integral capped at 1.5 rad s with the brain's
anti-windup, clamp 1.0, trim uniform in [-0.35, 0.35], heading read 0 to 2 control ticks old. The press-speed draw
(vx 0.25 m/s, probability 0.5) is independent of it.

## Packing and sessions

- `kaggle_job.py pack` (called by every push) tars the working tree as it is on disk: `os.walk` over the repository,
  skipping `.venv`, `logs`, `wandb`, `__pycache__`, `.pytest_cache`, `.git`, `outputs`, `runs`, `out`, `real-logs`,
  `models-ft*` and files ending `.pt`, `.onnx`, `.gz`. Git state is ignored: uncommitted and untracked files ride along
  (this session's changes, another session's flight files, the uncommitted foot-contact layer). The dataset is
  re-uploaded only when that content digest changes; the kernel refuses a dataset whose digest differs.
- Two sessions at once: yes on this account. bw-s1-stock-s1 (04:05 to 09:31 UTC) and bw-s1-cur-s1 (04:47 to 10:15 UTC)
  overlapped on 2026-11-23 (their `job_record.json`). Arms A and B can run side by side after the smoke.
- Quota read 2026-11-23 (`kaggle_job.py quota`): GPU 16.38 h used, 13.62 h remaining of 30, resets 2026-11-28 00:00.
  Each arm is capped at 2 h of session time (1000 iterations at about 0.206 it/s is about 1.35 h); smoke about 0.1 h.
