#!/bin/zsh
# Action replay chain on the Mac mini (detached): cut -> imu -> cell + one-at-a-time sweeps (pool of 4 sims) ->
# joint CMA-ES fit (4 workers) -> fit / cell on held-out windows and on the 650 mAh windows -> summary; the actuator
# data export runs beside the sweeps (log parsing only, no sim). Heartbeat: heartbeat.txt (stage, time, DONE/FAILED).
#   nohup zsh run_replay.sh [--skip-cut] [--skip-fit] < /dev/null > run_replay.log 2>&1 &
H=$HOME/code/robotics/microduck-sim/extensions/battery-walk-20261122/action-replay-20261122
PY=$HOME/.venvs/microduck-dyn/bin/python
HB=$H/heartbeat.txt
stamp() { echo "$(date +%Y-%m-%dT%H:%M:%S) $*" >> $HB; }
SKIP_CUT=0; SKIP_FIT=0
for a in "$@"; do
  case $a in
    --skip-cut) SKIP_CUT=1;;
    --skip-fit) SKIP_FIT=1;;
    *) echo "unknown argument $a" >&2; exit 2;;
  esac
done
cd $H || exit 2
mkdir -p results logs
zmodload zsh/parameter
stamp "START skip_cut=$SKIP_CUT skip_fit=$SKIP_FIT"
if (( ! SKIP_CUT )); then
  $PY action_replay.py cut > logs/cut.log 2>&1 || { stamp "FAILED cut"; exit 1; }
  stamp "cut done"
fi
if [[ ! -f imu_offset.json ]] || (( SKIP_CUT == 0 )); then
  $PY action_replay.py imu > logs/imu.log 2>&1 || { stamp "FAILED imu"; exit 1; }
  stamp "imu done $(tr -d '\n ' < imu_offset.json | head -c 400)"
fi
$PY action_replay.py export > logs/export.log 2>&1 &
EXPORT_PID=$!
G=(--groups C2 C1 ref650)
typeset -a RUNS
RUNS=("cell|" "flatimu|--imu-flat")
for v in 0.3 0.4 0.6 0.8 1.0; do RUNS+=("sw_mu_$v|mu=$v"); done
for v in 1.0 1.25 1.5 2.0; do RUNS+=("sw_fric_$v|fric=$v"); done
for v in 0 10 20 30; do RUNS+=("sw_delay_$v|delay_ms=$v"); done
for v in 1.0 1.2; do RUNS+=("sw_mass_$v|trunk_mass=$v"); done
typeset -a SIMS
running() { local n=0 p; for p in $SIMS; do kill -0 $p 2>/dev/null && (( n++ )); done; echo $n; }
for r in $RUNS; do
  tag=${r%%|*}; prm=${r#*|}
  while (( $(running) >= 4 )); do sleep 1; done
  if [[ $prm == --* ]]; then X=($prm); else X=(--params "$prm"); fi
  $PY action_replay.py sim $G --tag $tag "${X[@]}" > logs/$tag.log 2>&1 &
  SIMS+=($!)
  stamp "sim $tag started"
done
for p in $SIMS; do wait $p; done
for r in $RUNS; do
  tag=${r%%|*}
  [[ -f results/$tag.jsonl ]] || { stamp "FAILED sim $tag (see logs/$tag.log)"; exit 1; }
done
stamp "sweeps done"
if (( ! SKIP_FIT )); then
  $PY action_replay.py fit --groups C2 C1 --popsize 8 --gens 25 --workers 4 > logs/fit.log 2>&1 || { stamp "FAILED fit"; exit 1; }
  stamp "fit done"
  $PY action_replay.py sim --groups C2 C1 --split test --tag fit_test --params-file results/fit_best.json > logs/fit_test.log 2>&1 &
  $PY action_replay.py sim --groups C2 C1 --split train --tag fit_train --params-file results/fit_best.json > logs/fit_train.log 2>&1 &
  $PY action_replay.py sim --groups ref650 --tag fit_ref650 --params-file results/fit_best.json > logs/fit_ref650.log 2>&1 &
  $PY action_replay.py sim --groups C2 C1 --split test --tag cell_test > logs/cell_test.log 2>&1 &
  wait
  for t in fit_test fit_train fit_ref650 cell_test; do
    [[ -f results/$t.jsonl ]] || { stamp "FAILED sim $t"; exit 1; }
  done
  stamp "fit evaluation done"
fi
wait $EXPORT_PID || stamp "export FAILED (logs/export.log)"
$PY action_replay.py summary > logs/summary.log 2>&1 || { stamp "FAILED summary"; exit 1; }
stamp "DONE"
