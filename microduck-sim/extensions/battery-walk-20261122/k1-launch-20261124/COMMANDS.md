# K1 launch commands (2026-11-24)

Run from `/Users/xiangzheng/code/robotics/microduck-sim/extensions/battery-walk-20261122/` through `aws_bw.py`
(it adds `--root "$OUT/runs" --run-name <run> --gpu --rate-per-hour`, `--init-sha256` for an init checkpoint and a
`--max-hours` from the caps). Outputs: `mac-mini:~/code/microduck-train-aws/<run>/out/runs/<run>/`.

## Launched by the coordinator (04:25), commands as in the contract's K1 launcher.pushes

- bw-k1-sit-s1: i-0054b6031de8538d5 (g5.xlarge on demand)
- bw-k1-sit-s2: i-0e370d1741d511c08 (g5.xlarge on demand)
- bw-k1-bend4-s1: i-0d8ed2ab1cbf7d6fe (g5.xlarge on demand)

## Smoke

bw-k1-smoke-a: one instance, three skill_worker runs at 64 envs, 6 iterations, saves every 2
(`microduck_rl/cmu/finetune/kaggle/sim_inputs/bw-k1-smoke-a/commands.json`): export-sit (from scratch, export and
fetch), warm-sit (sitstand61, --warmup-iters 3 --max-lr 0.0001), warm-bend4 (groundpick61, bend4, hand-back to
bw-s2c-b2, same warm-start flags).

```
python3 aws_bw.py launch --run bw-k1-smoke-a --market spot|on-demand --dollars 0.6 --hours 0.4 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-smoke-a/commands.json --parallel 3 --input cmu/whole/runtime-overlay/models/sitstand61.onnx --input cmu/whole/runtime-overlay/models/groundpick61.onnx --input cmu/whole/runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx'
```
04:34 to 04:38: refused (spot MaxSpotInstanceCountExceeded, on demand VcpuLimitExceeded 16 of 16) while
bw-s3-screen-w0 and bw-s3-wh-2 were shutting down; retried every 90 s. Launched 04:39:38 on demand:
i-0d83f3d298775596e. The command list also holds two skill_reads.py checks (sitstand61 at 2250, groundpick61 under
bend4 at 4000) to prove the read tool on a GPU.

## Change: --bend-guard observe (04:45)

Why: bend4's bend_guard (weight 1e-9) raises StopTraining after two consecutive 250-iteration windows (from window 1)
with hold knee above 1.30 rad, hold pitch under 20 deg or falls above twice window 0. A from-scratch bend cannot hold
20 deg by iteration 500 to 750, while the contract's from-scratch clause allows until 1500 and stops are the
coordinator's decision against the kill line. bw-k1-bend4-s1 (launched with the guard's own stop) would have ended
itself at about iteration 750.
Change: skill_worker.py `--bend-guard observe|stop`, default observe (`apply_guard_mode`: the guard still prints every
window, its squat and falling tests can never be true); recorded as `bend_guard` in run_record.json. Test:
`cmu/finetune/kaggle/test_skill_guard.py` (4 tests) with `test_skill_warmup.py`: 9 passed on the Mac mini CPU.

## bw-k1-bend4-s1b (replaces bw-k1-bend4-s1; the coordinator stops s1 once s1b trains)

```
python3 aws_bw.py launch --run bw-k1-bend4-s1b --market spot --dollars 3.6 --hours 3.4 --worker cmu/finetune/kaggle/skill_worker.py --flags='--seed 1 --task groundpick --bend-recipe bend4 --bend-guard observe --handback-walker cmu/whole/runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx --model current --conditions robot --num-envs 4096 --save-interval 250 --metric-interval 50 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --max-iters 4000'
```
Spot refused with InsufficientInstanceCapacity in us-east-1a/b/c/f for several 60 s rounds; launched in us-east-1d:
i-0ffa2288d71635ce1 (g5.xlarge spot, $0.897/h, wall 204 min, at most $3.55).

## Smoke-a result (04:45)

5 of 5 ok. Warm start exact on both arms: model0_max_abs_diff 0.0 and model_warmup_end_max_abs_diff 0.0, params and
normaliser identical through the warm-up (72 normaliser updates skipped), lr 0.0001 after the unfreeze. skill_reads on
the 918 g body: sitstand61 at 2250, 20/20 falls and 0 cycles; groundpick61 under bend4 at 4000, 19/20 falls, hold
reached 1 and 0 cycles (KY agrees). Fix after it: skill_reads' mouth median now leaves out envs that were down for the
whole hold (their sentinel 9.9 had become the median).

## bw-k1-smoke-b (resume from a save)

Source: smoke-export model_4.pt fetched to `microduck_rl/cmu/finetune/kaggle/sim_inputs/bw-k1-smoke-b/smoke-export_model_4.pt`
(sha256 4d142486d5c24ffb...). The retry wrapper was refused by the launch guard (it carries the run name as "$1");
the launch is the literal command, retried each minute:
```
python3 aws_bw.py launch --run bw-k1-smoke-b --market on-demand --dollars 0.6 --hours 0.4 --worker cmu/finetune/kaggle/skill_worker.py --flags='--seed 1 --task sitstand --model current --conditions robot --num-envs 64 --max-iters 3 --save-interval 1 --metric-interval 1 --init-checkpoint cmu/finetune/kaggle/sim_inputs/bw-k1-smoke-b/smoke-export_model_4.pt --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a'
```
04:48: spot refused by the launcher's quota check (8 of 8 spot G vCPUs in use); on demand VcpuLimitExceeded while
smoke-a shut down. Launched about 04:50 on demand: i-05d9c5ba184e8f387 (us-east-1a, at most $0.49).
bw-k1-bend4-s1 was stopped by the coordinator at iteration 350; bw-k1-bend4-s1b reached TRAIN at 04:50.

## bw-k1-audit-a (incentive audit: Pollen and bend4 ground pick, sit, each with the stand_walker case)

The audit commands now pass `--conditions robot` (skill_audit.py defaults to official; every K1 run trains under robot
conditions). The 02:52 Mac mini sit audit (never_rises 0.649, lean_back 0.488) ran under official conditions and is
redone here.
```
python3 aws_bw.py launch --run bw-k1-audit-a --market on-demand|spot --dollars 0.6 --hours 0.4 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-audit/commands.json --parallel 3 --input cmu/whole/runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-audit/fk-bend-a2.onnx --input cmu/whole/runtime-overlay/models/groundpick61.onnx --input cmu/whole/runtime-overlay/models/sitstand61.onnx'
```
Launched about 04:53 on demand: i-0b1d9a226330e4ef0 (us-east-1a, at most $0.49).

## bw-k1-audit-a result (05:05; files in k1-launch-20261124/audit-a/)

Robot conditions, 1024 envs, 400 steps, Pollen's policies with mass compensation as "intended". Gate: each degenerate
case earns at most 0.80 of intended reward per second.
- sit (sitstand61 intended 5.735/s): stand 0.710, never_sits 0.727, never_rises 0.790, lean_back 0.540,
  stand_walker 0.302: PASS. Against this body's uncompensated intended (3.424/s) every case is above 1 (never_rises 1.323).
- bend4 ground pick (intended 5.956/s): stand -2.469, half_bend 0.101, stay_down 0.242, squat -1.828,
  stand_walker -4.972: PASS.
- Pollen ground pick (intended 9.137/s): stand 0.844, half_bend 0.743, stay_down 0.811, squat 1.034,
  stand_walker 0.898: FAIL. bw-k1-bend-p1 is not launched (launch only on a pass).

## bw-k1-smoke-b result (04:56)

Resume works: loaded model_4.pt (sha matches), numbering continued at 5 to 7, common_step_counter restored at 120
(= (4+1) x 24), lr restored from the optimiser (1e-5). Smoke complete: export, fetch, resume and warm start pass.

## bw-k1-sit-w1 (warm start from sitstand61, warm_start_rules)

```
python3 aws_bw.py launch --run bw-k1-sit-w1 --market on-demand|spot --dollars 2.4 --hours 2.3 --worker cmu/finetune/kaggle/skill_worker.py --flags='--seed 1 --task sitstand --model current --conditions robot --num-envs 4096 --save-interval 250 --metric-interval 50 --init-onnx-actor cmu/whole/runtime-overlay/models/sitstand61.onnx --init-onnx-sha256 c6c40e35e726eabd803d633e090d112994f469921152448367953fbaf9799bc8 --warmup-iters 100 --max-lr 0.0001 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --max-iters 2250'
```
Launched about 05:03 on demand: i-05783ff4daae413d5 (us-east-1b, wall 136 min, at most $2.40).

## bw-k1-reads-b (coordinator's go 06:03: three reads moved off the busy Mac mini lock; no training, no resume)

Mac mini queue jobs removed first (pids 23396, 23832, 24730 and their parents; pack jobs 23231, 23283 untouched).
Commands `microduck_rl/cmu/finetune/kaggle/sim_inputs/bw-k1-reads-b/commands.json`: bw-k1-targets.py (byte copy of
k1-launch-20261124/k1_targets.py), sit-s1 model_1249 per-episode read, bend4-s1b model_1500 cycle read.
```
python3 aws_bw.py launch --run bw-k1-reads-b --market on-demand --dollars 0.5 --hours 0.4 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-b/commands.json --parallel 3 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-b/sit-s1_model_1249.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-b/bend4-s1b_model_1500.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-b/bw-k1-targets.py --input cmu/whole/runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx'
```
Launched about 06:06 on demand: i-035bec15cfc179356 (us-east-1b, wall 24 min, at most $0.49). DONE 06:12 (3 of 3 rc 0);
about 7 min up, about $0.11, shutting down at 06:13. Results are in reads.txt.

## bw-k1-reads-c / bw-k1-reads-d (coordinator 06:14: read-validity checks A and B, then the hand-off count for B; one batch, 0.4 USD in total)

skill_reads.py gained `--bend-schedule robot|training` (training: the env's own HeldPhaseCommand drives the phase, as
in training) and, for sit, the walk_brain.py hand-off count (`cycles_handoff`).
bw-k1-reads-c (i-028bd2a4e5c0eb08b, launched 06:17) was terminated at 06:22 while it was still booting, before any code
ran, because the hand-off request came after launch. Its commands are in sim_inputs/bw-k1-reads-c/commands.json.
It cost about $0.07, so the cap left for reads-d is $0.33.
```
python3 aws_bw.py launch --run bw-k1-reads-d --market on-demand --dollars 0.33 --hours 0.3 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-d/commands.json --parallel 3 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-d/bend4-s1b_model_1500.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-d/bend4-s1b_model_2000.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-d/sit-s1_model_1249.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-d/sit-s2_model_1249.onnx --input cmu/whole/runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx'
```
Launched i-08ffa93d3acc593d3, us-east-1a, wall 14 min, at most $0.33. Commands: bend4-s1b model_1500 and model_2000 (the
newest save), robot and training schedules, 60 episodes each; sit-s1 and sit-s2 model_1249, 100 episodes each, with
episode rows.
bw-k1-reads-e (coordinator 06:40, items 1 to 4): pose equilibrium test (k1_poses.py as sim_inputs/bw-k1-reads-e/bw-k1-poses.py)
on current and official, plus per-tick reruns (skill_reads.py --ticks-out) of the four bend reads and both 100-episode sit reads.
```
python3 aws_bw.py launch --run bw-k1-reads-e --market on-demand --dollars 0.3 --hours 0.3 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-e/commands.json --parallel 3 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-e/bw-k1-poses.py --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-e/bend_pollen_robot.json --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-e/bend4-s1b_model_1500.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-e/bend4-s1b_model_2000.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-e/sit-s1_model_1249.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-e/sit-s2_model_1249.onnx --input cmu/whole/runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx'
```
Launched i-0238ca165846113c5 (us-east-1a, wall 13 min, at most $0.30). Done: 8 of 8 rc 0, about 10 min, about $0.16.

Guard denial on a non-launch command at 06:20 (verbatim start): "Launch denied by train-launch-guard: `python3 aws_bw.py
--help` starts a training or evaluation job (contract launch pattern ^aws_bw\.py\b)."

## Sit resumes bw-k1-sit-s1r, bw-k1-sit-s2r (prepared, held: no AWS launch without the coordinator's go)

Pollen's stage 2 (docs/sitstand_policy.md): the same run resumed from model_1250.pt to 2250 with the full checkpoint
and step counter. skill_worker's --max-iters counts MORE iterations (smoke-b: from model_4 with --max-iters 3 it ran
5 to 7), so the resume is `--max-iters 1000` (iterations 1251 to 2250); `--max-iters 2250` would end at 3500.
Counter: load_init_checkpoint (scratch_worker.py lines 261 to 290) requires common_step_counter after the load to equal
the checkpoint's and to be at least (source_iter + 1) x 24, and exits otherwise; smoke-b restored 120 = (4 + 1) x 24 from
model_4.pt. The from-scratch sit runs ran 1250 updates (iterations 0 to 1249) and their last save is model_1249.pt, so
the resume loads model_1249.pt, restores (1249 + 1) x 24 = 30000 = 1250 x 24, and runs 1250 to 2249 with
--max-iters 1000 (1000 more updates, 2250 in all, the same count as Pollen's stage 2). The save is fetched to the repo
path first (the launcher ships a repo-relative .pt flag value and sets --init-sha256); source_iter is read from the file's "iter" key, not its name.
```
python3 aws_bw.py launch --run bw-k1-sit-s1r --market on-demand --dollars 1.3 --hours 1.2 --worker cmu/finetune/kaggle/skill_worker.py --flags='--seed 1 --task sitstand --model current --conditions robot --num-envs 4096 --save-interval 250 --metric-interval 50 --init-checkpoint cmu/finetune/kaggle/sim_inputs/bw-k1-sit-s1r/model_1249.pt --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --max-iters 1000'
python3 aws_bw.py launch --run bw-k1-sit-s2r --market on-demand --dollars 1.3 --hours 1.2 --worker cmu/finetune/kaggle/skill_worker.py --flags='--seed 2 --task sitstand --model current --conditions robot --num-envs 4096 --save-interval 250 --metric-interval 50 --init-checkpoint cmu/finetune/kaggle/sim_inputs/bw-k1-sit-s2r/model_1249.pt --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --max-iters 1000'
```

## bw-k1-bend4-w1 (warm start from groundpick61, bend4, warm_start_rules, guard observe)

```
python3 aws_bw.py launch --run bw-k1-bend4-w1 --market on-demand|spot --dollars 3.6 --hours 3.4 --worker cmu/finetune/kaggle/skill_worker.py --flags='--seed 1 --task groundpick --bend-recipe bend4 --bend-guard observe --handback-walker cmu/whole/runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx --model current --conditions robot --num-envs 4096 --save-interval 250 --metric-interval 50 --init-onnx-actor cmu/whole/runtime-overlay/models/groundpick61.onnx --init-onnx-sha256 ffbf5109982ff999b0ba53afe86b9ae731bbec679d67fb7f8ab4c52152c88872 --warmup-iters 100 --max-lr 0.0001 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --max-iters 4000'
```

## Prepared 07:25 by the takeover session

None of these is launched. Detail on targets and scoring: `k1-launch-20261124/retarget.txt`.

### bw-k1-reads-f (open-loop hold test, six candidates, cap 0.3 USD)

k1_poses.py on the current model, 20 envs, 3 s, each candidate from the env reset and from a quiet reset at its own
kinematic rest pitch and z (+1 mm). Candidates (kind:o:h:pitch_deg:z_m): new stand -0.2029/-0.2025, ankle-only stand
-0.1089/0, HOME, new SIT -0.3572/+0.08, half SIT -0.18/+0.04, SIT. Scoring per candidate and reset: tipped (final
tilt > 45 deg or z < 0.045 m), fall direction, and for survivors the settled signed pitch and z (medians over the last
1 s) and peak |pitch rate| over the last 1 s; the "[k1-poses] settled" line prints the z values that become STAND_Z and SIT_Z.
```
python3 aws_bw.py launch --run bw-k1-reads-f --market on-demand --dollars 0.3 --hours 0.3 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-f/commands.json --parallel 1 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-f/bw-k1-poses.py'
```

### bw-k1-reads-g (sit reads of the resumes, 100 episodes, seed 7, cap 0.5 USD)

Hand-off count, guard30/40/55 (firmware MAX_TILT_SIT_DEG = 30), peak tilt median and p90, left and right knee at the
rise end, per-episode and per-tick files. Fetch the six saves first (on 07:25: s1r had 1750, s2r was at iteration 1600;
s1r 2000 and 2249 and s2r 1750, 2000 and 2249 did not exist yet):
```
cd /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/finetune/kaggle/sim_inputs/bw-k1-reads-g
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-s1r/out/runs/bw-k1-sit-s1r/model_1750.onnx sit-s1r_model_1750.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-s1r/out/runs/bw-k1-sit-s1r/model_2000.onnx sit-s1r_model_2000.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-s1r/out/runs/bw-k1-sit-s1r/model_2249.onnx sit-s1r_model_2249.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-s2r/out/runs/bw-k1-sit-s2r/model_1750.onnx sit-s2r_model_1750.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-s2r/out/runs/bw-k1-sit-s2r/model_2000.onnx sit-s2r_model_2000.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-s2r/out/runs/bw-k1-sit-s2r/model_2249.onnx sit-s2r_model_2249.onnx
```
```
python3 aws_bw.py launch --run bw-k1-reads-g --market on-demand --dollars 0.5 --hours 0.5 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-g/commands.json --parallel 3 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-g/sit-s1r_model_1750.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-g/sit-s1r_model_2000.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-g/sit-s1r_model_2249.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-g/sit-s2r_model_1750.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-g/sit-s2r_model_2000.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-g/sit-s2r_model_2249.onnx'
```

### bw-k1-reads-h (Pollen bend reads of bw-k1-bend-p1, 60 episodes, training schedule, cap 0.3 USD)

skill_reads.py pollen bend block: a completed bend needs an observed descent (mouth drop >= 5 cm), the mouth within
3 cm of the floor during the low phase 0.375 to 0.425, and an upright return (tilt < 20 deg, z >= 0.10 m) without a
fall; a phase wrap alone counts nothing. Squat signature: low-phase knee and trunk pitch medians. bend4 scoring is
unchanged. On 07:25 bend-p1 was at iteration 450 with saves model_0 and model_250 only; model_1000 and model_1500 do not exist yet.
```
cd /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/finetune/kaggle/sim_inputs/bw-k1-reads-h
rsync -a mac-mini:code/microduck-train-aws/bw-k1-bend-p1/out/runs/bw-k1-bend-p1/model_1000.onnx bend-p1_model_1000.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-bend-p1/out/runs/bw-k1-bend-p1/model_1500.onnx bend-p1_model_1500.onnx
```
```
python3 aws_bw.py launch --run bw-k1-reads-h --market on-demand --dollars 0.3 --hours 0.3 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-h/commands.json --parallel 2 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-h/bend-p1_model_1000.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-h/bend-p1_model_1500.onnx'
```

### bw-k1-sit-rt-s1 / bw-k1-sit-rt-s2 (Pollen's sit recipe from scratch, targets re-measured on our body, cap 2.6 USD each)

LAUNCHED 07:44 (seed 1, i-071c9278f398c7224, us-east-1a) with the flags below changed after the reads-f hold test
(contract K1, reads_20261124.sit_rt_go_20261124): `--stand-z 0.1125 --sit-z 0.061 --sit-spawn-z 0.061:0.076`, and
`--sit-upright-pitch-deg` dropped (the full seat settles at +3.7 deg powered, not the rigid-body +14.75). The lines
below are the 07:25 preparation, kept for the record; the launched command is them with those three values and
without the upright flag.

Identical to bw-k1-sit-s1 except the target flags and --max-iters 2250 (iterations 0 to 2249, Pollen's total). The
--stand-z 0.114 and --sit-z 0.058 are kinematic (retarget.json z minus about 1 mm of foot sink) and are replaced by the
reads-f settled z values before launch. Config hash with these flags: 8371f36f…; with no flag the cfg is unchanged (9c3b44eb…).
```
python3 aws_bw.py launch --run bw-k1-sit-rt-s1 --market on-demand --dollars 2.6 --hours 2.5 --worker cmu/finetune/kaggle/skill_worker.py --flags='--seed 1 --task sitstand --model current --conditions robot --num-envs 4096 --save-interval 250 --metric-interval 50 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --max-iters 2250 --sit-pose left_hip_pitch=-0.4879,left_ankle=-0.3572,right_hip_pitch=0.4879,right_ankle=0.3572 --stand-pose left_hip_pitch=-0.2554,left_ankle=0.2501,right_hip_pitch=0.2554,right_ankle=-0.2501 --stand-z 0.114 --sit-z 0.058 --sit-spawn-z 0.058:0.073 --sit-upright-pitch-deg 14.75'
python3 aws_bw.py launch --run bw-k1-sit-rt-s2 --market on-demand --dollars 2.6 --hours 2.5 --worker cmu/finetune/kaggle/skill_worker.py --flags='--seed 2 --task sitstand --model current --conditions robot --num-envs 4096 --save-interval 250 --metric-interval 50 --expect-manifest-sha be3d2984a64972c21c6919fee8b548da2a3dade7574f0bb5c64a363405b73d0a --max-iters 2250 --sit-pose left_hip_pitch=-0.4879,left_ankle=-0.3572,right_hip_pitch=0.4879,right_ankle=0.3572 --stand-pose left_hip_pitch=-0.2554,left_ankle=0.2501,right_hip_pitch=0.2554,right_ankle=-0.2501 --stand-z 0.114 --sit-z 0.058 --sit-spawn-z 0.058:0.073 --sit-upright-pitch-deg 14.75'
```

### bw-k1-reads-i (sit re-target reads at 1250, cap 0.3 USD)

skill_reads.py sit block on model_1250 of bw-k1-sit-rt-s1 and bw-k1-sit-rt-s2, 100 episodes, seed 7, with the
launched target flags (`--sit-pose`, `--stand-pose`, `--stand-z 0.1125 --sit-z 0.061 --sit-spawn-z 0.061:0.076`), so
the env is the one the runs trained in. The read's scores use fixed knee, height and tilt thresholds; the target flags
change only reward terms, the command's reward blend and the seated spawn, which the read does not use (it always
starts standing), so they are recorded in the output as `sit_targets` and do not move the scores.
```
cd /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/finetune/kaggle/sim_inputs/bw-k1-reads-i
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-rt-s1/out/runs/bw-k1-sit-rt-s1/model_1250.onnx sit-rt-s1_model_1250.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-rt-s2/out/runs/bw-k1-sit-rt-s2/model_1250.onnx sit-rt-s2_model_1250.onnx
```
```
python3 aws_bw.py launch --run bw-k1-reads-i --market spot --dollars 0.3 --hours 0.3 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-i/commands.json --parallel 2 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-i/sit-rt-s1_model_1250.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-i/sit-rt-s2_model_1250.onnx'
```

### bw-k1-reads-j (reference policy on the sit read, cap 0.3 USD)

Pollen's sitstand61.onnx (runtime-overlay/models, sha256 c6c40e35...99bc8, copied into the folder) on the same sit read
as bw-k1-reads-g: 100 episodes, seed 7, `--iteration 2250`, robot conditions. `sit-ref-official` runs on Pollen's own
737.2 g body (`skill_reads.py --model pollen`: his task cfg with no CMU body swap; observations, actions, terminations,
curricula, events, rewards and commands are identical to the current cfg, only the robot differs); `sit-ref-current`
runs on the current 918 g body (`--model current`, the default). The official result says whether the read's
90-of-100 hand-off line is one the reference itself reaches and gives its peak tilt; the current result is its
counterpart on our body.
```
python3 aws_bw.py launch --run bw-k1-reads-j --market spot --dollars 0.3 --hours 0.3 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-j/commands.json --parallel 2 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-j/sitstand61.onnx'
```

### bw-k1-reads-k (brain rehearsal of bend and sit candidates, cap 0.4 USD)

cmu/mac/brain_sim_check.py (walk_brain.Brain against the as-built sim, `--model asbuilt --manifest current`,
`--wired-guards`, `--volt 7.2` = CURRENT-STATE.json servo_rail_v) through the folder's `bw-k1-rehearse.py`, seeds 0 to 4
per command. Walker in both the walk61 and stand61 slot: `bw-s2c-b2` (runtime-overlay/models-bw-s2c/bw-s2c-b2.onnx,
md5 16df8694...2637; CURRENT-STATE.json walking_policy), copied as walk-bw-s2c-b2.onnx and stand-bw-s2c-b2.onnx.
Bend: fixed stand 0-1 s, b2 at zero command 1-5 s, groundpick from 5 s to phase 0.4 (reached 6.6 s), hold 4 s, rise to
phase 1.0, hand-back to walk at zero command at 13.5 s, simulated to 21 s. Sit: `--sit-at 4 --unsit-at 12`, run to 25 s (`--after-walk 24`, so a slow rise still leaves 5 s after the hand-back),
once with the 30 deg sit guard and once with `--max-tilt-sit 40` (new pass-through mirroring walk_wired.py
--max-tilt-sit). Each command writes rehearse/<name>.json: per-seed rows and counts (completed, fell, guard stops,
end mode walk, stood 5 s after the hand-back, peak tilt; bend also mouth_min_z and mouth within 3 cm of the floor).
Fetch the three candidate files first. bend final = the highest-numbered model_*.onnx of bw-k1-bend-p1 once training
ends: check the name with `ssh mac-mini 'ls code/microduck-train-aws/bw-k1-bend-p1/out/runs/bw-k1-bend-p1/'` and fix the
second line if it is not model_1999.onnx.
```
cd /Users/xiangzheng/code/robotics/microduck-sim/microduck_rl/cmu/finetune/kaggle/sim_inputs/bw-k1-reads-k
rsync -a mac-mini:code/microduck-train-aws/bw-k1-bend-p1/out/runs/bw-k1-bend-p1/model_1500.onnx bend-p1_model_1500.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-bend-p1/out/runs/bw-k1-bend-p1/model_1999.onnx bend-p1_model_final.onnx
rsync -a mac-mini:code/microduck-train-aws/bw-k1-sit-s2r/out/runs/bw-k1-sit-s2r/model_1750.onnx sit-s2r_model_1750.onnx
```
`--sync-extra cmu` is required (brain_sim_check imports pyserial; s3-launch-20261124/AWS-SCREEN.md).
```
python3 aws_bw.py launch --run bw-k1-reads-k --market spot --dollars 0.4 --hours 0.4 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--sync-extra cmu --commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-k/commands.json --subdir rehearse --parallel 4 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-k/bend-p1_model_1500.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-k/bend-p1_model_final.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-k/sit-s2r_model_1750.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-k/walk-bw-s2c-b2.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-k/stand-bw-s2c-b2.onnx'
```

### bw-k1-reads-m (brain rehearsal with variations and the action stop option)

reads-k stopped sit-s2r-1750 at 5.88 s on the 3.0 rad action stop (max_action 3.48), and its five seeds gave five
identical rows. brain_sim_check.py now takes `--hard-max-action` (default walk_wired.HARD_MAX_ACTION 3.0, the same as
walk_wired.py `--hard-max-action`; written to the output JSON as `hard_max_action`). The folder's `bw-k1-rehearse.py`
runs named condition variations instead of seeds, each one change on top of the base flags: `nominal`, `volt82`
(`--volt 8.2`), `floor06` (`--floor-mu 0.6`), `imupitch2` (`--imu-pitch 2`, deg), `comxm3` (`--com-x -3`, mm). Rows add
max_action and, for sit, seated_trunk_z, seated_tilt, peak_tilt, rise and really_sat (seated_trunk_z under 0.08 m).
Cases: sit-s2r-1750 with `--hard-max-action 4.0` (tilt stop 30), with `--hard-max-action 4.0 --max-tilt-sit 40`, with
`--hard-max-action 6.0 --max-tilt-sit 55` (both stops far away), and bend-p1-final with default guards. Same base flags
and b2 walk/stand files as reads-k; the onnx files are `cp` copies from the reads-k folder (not committed).
Spot answered MaxSpotInstanceCountExceeded twice; the third try two minutes later started.
```
python3 aws_bw.py launch --run bw-k1-reads-m --market spot --dollars 0.4 --hours 0.4 --worker cmu/finetune/kaggle/sim_batch_worker.py --flags='--sync-extra cmu --commands cmu/finetune/kaggle/sim_inputs/bw-k1-reads-m/commands.json --subdir rehearse --parallel 4 --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-m/bend-p1_model_final.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-m/sit-s2r_model_1750.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-m/walk-bw-s2c-b2.onnx --input cmu/finetune/kaggle/sim_inputs/bw-k1-reads-m/stand-bw-s2c-b2.onnx'
```
