# P1 launch commands (2026-11-24)

Stage P1 of `../TRAIN-CONTRACT.json` (line P): bw-s2c-b2 continued on the flight-pack body flightpack-v1-w918-20261124, fans off. All commands run from `extensions/battery-walk-20261122/`.

## Pre-launch state

- Frozen screen (`../pack_frozen_screen.py`, run 2026-11-24 03:20 to 03:35 on the Mac mini through `mini_bw.sh run`; results in `frozen_screen.json` and `frozen_screen.txt` beside this file). Falls in 20, stand 10 s / walk 5 s at vx 0.25:
  - bw-s2c-b2: current 0 / 0 (median 0.398 m); pack full 7 / 17 (0.098 m, 1 of 20 upright and at least 0.25 m); pack at ramp 0.5 1 / 4 (0.386 m, 11 of 20).
  - b2d_250: current 3 / 11 (0.051 m); pack full 1 / 2 (0.009 m, stands but does not walk); pack at ramp 0.5 2 / 4 (0.141 m).
  - Ramp rule not met (b2 at full load stood 13 of 20, walked 1 of 20): the ramp stays, `--pack-ramp-iters 500`.
- AWS on-demand smoke: passed (below).

## Smoke as run

    python3 aws_bw.py launch --run bf-b4-smoke --market on-demand --dollars 1 --hours 0.5 --worker cmu/finetune/kaggle/scratch_worker.py --flags='--seed 1 --model flightpack-v1-w918-20261124 --conditions robot --num-envs 64 --max-iters 6 --save-interval 2 --metric-interval 2 --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --press-speed-share 0.5 --expect-manifest-sha 1eca4b94438838577b17c73c0c2b71fa90b24518079b29fa686e1d47069a0d15 --pack-ramp-iters 4 --max-lr 0.00005'

Rate run (same flags, `--num-envs 4096 --max-iters 3 --metric-interval 1 --pack-ramp-iters 2`, run name `bf-b4-smoke-4096`).

## Observed pass list

- On-demand instance came up: PASS (i-095713726696e44eb, us-east-1a; the rate run got InsufficientInstanceCapacity in 1a and 1b and started in 1c).
- uv sync for scratch_worker: PASS (setup 128 s, uv sync 55 s; rate run 125 s / 55 s).
- Init checkpoint loaded from the repo path: PASS. Iterations 5000..5005 continue from 4999, common_step_counter 120000, init sha256 9fe68ec09a85caf6. Action std mean 0.2206 (min 0.1839, max 0.2778), not reset; the brief's "about 0.18" matches the minimum, not the mean.
- Learning rate: PASS. Checkpoint lr 0.000384 capped to 5e-05 from the first update (5e-05 at 5000 and 5002, 1e-05 at 5004 after the adaptive schedule lowered it).
- Body: PASS. Manifest sha256 1eca4b94...0d15, built total 1823.00 g; pack_ramp_fraction 0.24, 0.68, 1.00 at iterations 5000, 5002, 5004 (918 g + fraction x 905 g: about 1135, 1530, 1823 g). The grams are derived from the fraction; the log prints the fraction only.
- Saves and ONNX pulled to the Mac mini: PASS. model_5000/5002/5004/5005 .pt and .onnx plus bf-b4-smoke.onnx in `mac-mini:~/code/microduck-train-aws/bf-b4-smoke/out/runs/bf-b4-smoke/`; ONNX input [1, 61], output [1, 14].
- status.json readable through `aws_bw.py status --run bf-b4-smoke`: PASS (heartbeat DONE, stage done, iter 5005). Bare `aws_bw.py status` and `aws_bw.py list` are denied by the launch guard (no bf-b4- in the command); use `--run <name>`.
- Iteration rate: 64 envs 0.91 s/it (first iteration 2.15 s); 4096 envs 2.57 s/it (first 4.28 s).
- Instances terminated: PASS (both read `terminated` in describe-instances).
- Resume from a smoke save was not tried (the contract's "export, fetch and resume" item); continuation from the 4999 checkpoint is the resume path the real runs use.

## Caps for the real runs

1500 iterations x 2.57 s = 64 min, plus setup about 4 min and saves: about 1.15 h. With 30 % margin: `--hours 1.6` (worker `--max-hours` = 1.35 h, 26 % over the 64 min of training). `--dollars 1.7` = 1.6 h x 1.0192 USD/h all-in, so the dollar cap does not cut the hour cap. Two runs at most 3.4 USD, inside the stage's 10 USD.

## Real launches (not run)

    python3 aws_bw.py launch --run bf-b4-off-1 --market on-demand --dollars 1.7 --hours 1.6 --worker cmu/finetune/kaggle/scratch_worker.py --flags='--seed 1 --model flightpack-v1-w918-20261124 --conditions robot --max-iters 1500 --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --press-speed-share 0.5 --expect-manifest-sha 1eca4b94438838577b17c73c0c2b71fa90b24518079b29fa686e1d47069a0d15 --pack-ramp-iters 500 --max-lr 0.00005'

    python3 aws_bw.py launch --run bf-b4-off-2 --market on-demand --dollars 1.7 --hours 1.6 --worker cmu/finetune/kaggle/scratch_worker.py --flags='--seed 2 --model flightpack-v1-w918-20261124 --conditions robot --max-iters 1500 --init-checkpoint cmu/whole/runtime-overlay/models-bw-s2c/checkpoints/bw-s2c-b2_model_4999.pt --heading-hold 1.0 --heading-hold-law brain --heading-hold-gain 3 4.5 --heading-hold-trim 0.35 --press-speed-share 0.5 --expect-manifest-sha 1eca4b94438838577b17c73c0c2b71fa90b24518079b29fa686e1d47069a0d15 --pack-ramp-iters 500 --max-lr 0.00005'

Both fit the on-demand quota together (8 of 16 G vCPUs). Watch with `python3 aws_bw.py status --run bf-b4-off-1` (and -2).

## Cost

About 0.2 USD for both smoke instances, read from `aws_bw.py status --run <name>` (cost so far from uptime at 1.0192 USD/h all-in, not a billing figure): bf-b4-smoke ~0.09 USD at 5 min up (launched 07:49:47Z, then shutting down); bf-b4-smoke-4096 ~0.09 USD at 5 min up (launched 07:56:10Z, done 08:01:08Z). Both instances read `terminated` in describe-instances.
