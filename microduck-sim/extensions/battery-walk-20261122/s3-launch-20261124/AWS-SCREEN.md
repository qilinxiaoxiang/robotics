# Sim scoring on AWS (sim_batch_worker.py)

Scores any set of ONNX policies with the S2 sim screen (s2c_screens.sh cells A, B+0.3, B-0.3, 12 seeds, noisy_check.py
under robot conditions, policy in both slots). First run: bw-s3-screen-w0b, 2026-11-24, 180 sims, all rc 0.

1. Inputs, inside the team repo (untracked, never committed): `cmu/finetune/kaggle/sim_inputs/<run>/<tag>/walk61.onnx`
   and the same file as `stand61.onnx`. Then write the command list:
   `python3 <scratch>/s3reads/make_cmds.py . cmu/finetune/kaggle/sim_inputs/<run> <tag> ...` (run in microduck_rl/;
   it writes `commands.json` in that folder and prints the worker flags). Copies of make_cmds.py, summ.py and
   analyze.sh are on the Mac mini at ~/code/s3reads-20261124/.
2. Shipping: the source pack walks the repo, so commands.json travels with it. The .onnx files are skipped by the pack
   (SKIP_SUFFIX) and travel as repo assets because each one is named by an `--input <repo path>` flag
   (aws_train.flag_file_specs). Nothing else is needed.
3. Launch from extensions/battery-walk-20261122 (the run name must start with bw-s3-; never reuse a run name):
   `python3 aws_bw.py launch --run bw-s3-screen-w0b --market spot --dollars 1.0 --hours 0.8
    --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--sync-extra cmu --commands
    cmu/finetune/kaggle/sim_inputs/bw-s3-screen-w0/commands.json --subdir ticks --parallel 4 --input <each onnx> ...'`
   `--sync-extra cmu` is required: brain_sim_check.py imports pyserial, which is in the cmu extra, and the boot
   syncs no extras (the first try, bw-s3-screen-w0, failed all 180 sims on that import).
   Add `--types g5.xlarge,g4dn.xlarge --wait-capacity 20` when spot g5 capacity is short (the sims are CPU-bound, so
   the T4 type is fine). On 2026-11-24 the Wh screen waited 20 min for quota: on-demand was 16 of 16 with bw-k1 runs,
   and spot gave MaxSpotInstanceCountExceeded for several minutes after an instance ended. Retry, or use the Mac mini lock.
4. Results: Mac mini `~/code/microduck-train-aws/<run>/out/runs/<run>/` (pulled every minute): logs/<stem>.out|.err,
   ticks/<stem>.jsonl, results.jsonl (rc and wall time per sim), status.json (stage done when every sim has rc 0).
5. Score: `ssh mac-mini 'zsh ~/code/s3reads-20261124/analyze.sh <that run folder> <tag> ...'` runs
   y2_metrics.py and summ.py and writes summary.json (falls of 12, med_j3, med_slow_sd, mean yaw per cell).
Cost of bw-s3-screen-w0b (5 policies): launch at 04:37, sims from 09:40:13 to 09:48:35 UTC (8.4 min; setup with uv
sync about 3 min), instance gone about 14 min after launch, about $0.23 at $0.80/h spot. Each sim takes about 11 s,
4 in parallel. The numbers match a Mac mini rerun to within seed-level noise (median j3 within 0.17, slow sd within 0.4).
