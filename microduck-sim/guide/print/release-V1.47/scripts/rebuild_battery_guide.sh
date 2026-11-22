#!/bin/zsh
# Rebuild the standalone battery backpack guide page (BATTERY-PACK-BUILD.html, backpack V2 M5, print V1.47) and rerun
# its two guide-kit audits (path, pair) under the bounded runner. Run after the main guide-data.json is rebuilt.
#   zsh scripts/rebuild_battery_guide.sh
set -e
ROOT=${0:A:h:h:h:h:h:h}            # ~/code/robotics
G=microduck-sim/guide/print/battery-v2-cad-20261120/guide
RUNNER=$ROOT/microduck-sim/build-pack-20260913/redesign-20260913/head-redesign-20261008/run_bounded_cad.py
PY=~/.venvs/microduck-cad/bin/python
SCR=${TMPDIR:-/tmp}
cd $ROOT
/tmp/microduck-cad-venv/bin/python $G/build_backpack_guide.py
python3 guide-kit/build_guide.py --data $G/guide-data.json --out $G/dist/BATTERY-PACK-BUILD.html | cut -c1-200
rc=0
for A in path pair; do
  $PY $RUNNER --max-mib 2500 --seconds 600 --wait-lock-seconds 60 --report $SCR/bp-$A-audit-resource.json -- \
    /tmp/microduck-cad-venv/bin/python guide-kit/audit/${A}_audit.py --guide $G/dist/BATTERY-PACK-BUILD.html \
    --adapter $G/adapter.json --out $G/$A-audit.json > $SCR/bp-$A-audit.log 2>&1 && e=0 || e=$?
  echo "$A audit exit $e"; [ $e -eq 0 ] || rc=1
  python3 -c "import json,sys; d=json.load(open(sys.argv[1])); print({k: d[k] for k in d if k in ('passed','status','collisions','failures','summary')})" $G/$A-audit.json
done
exit $rc
