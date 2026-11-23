#!/bin/zsh
# ThighPlate-L: left thigh reinforcing plate B (community-22) reprinted unchanged, one Black plate, X1C Textured PEI + X1C Cool Plate + Elegoo + H2S.
# From release-V1.27/scripts/run_v127.sh and release-V1.47/scripts/run_v147.sh. Every slicing job under the bounded runner.
#   zsh scripts/run_thighplate.sh
set -e
REL=${0:A:h:h}; PRINT=${REL:h}; SIM=${PRINT:h:h}
PIPE=$SIM/build-pack-20260913/redesign-20260913/printing/13-RELEASE-PIPELINE-20261009
RUNNER=$SIM/build-pack-20260913/redesign-20260913/head-redesign-20261008/run_bounded_cad.py
PY=$HOME/.venvs/microduck-cad/bin/python
VER=ThighPlate-L
export MICRODUCK_CAD_RESERVE_MIB=1024
job() {  # name max-mib cwd command...
  local name=$1 mib=$2 dir=$3; shift 3
  local rc=75 tries=0
  while [ $rc -eq 75 ] && [ $tries -lt 20 ]; do
    (cd $dir && /opt/homebrew/bin/python3 $RUNNER --max-mib $mib --seconds 600 --wait-lock-seconds 60 --report $REL/logs/$name-resource.json -- "$@") > $REL/logs/$name.log 2>&1 && rc=0 || rc=$?; tries=$((tries+1))
  done
  echo "$name exit $rc"; grep -v 'lock holder' $REL/logs/$name.log | tail -3 | cut -c1-300
  [ $rc -eq 0 ]
}
[ -x /Volumes/OrcaSlicer/OrcaSlicer.app/Contents/MacOS/OrcaSlicer ] || \
  hdiutil attach -readonly -nobrowse -mountpoint /Volumes/OrcaSlicer ~/Library/Caches/microduck/OrcaSlicer-2.4.2.dmg
mkdir -p $REL/logs
$PY -c "import shutil,sys,pathlib; [shutil.rmtree(pathlib.Path(sys.argv[1])/d, ignore_errors=True) for d in ('run','review','run-x1c-cool','delivery-x1c-cool','run-h2s','delivery-h2s')]" $REL
$PY $REL/scripts/make_manifest.py > $REL/logs/manifest.log 2>&1; echo "manifest exit $?"; tail -2 $REL/logs/manifest.log
job prepare 1600 $REL $PY $PIPE/release_pipeline_v2.py prepare $REL/manifest-$VER.json $REL/run
for M in Bambu Elegoo; do
  job slice-Black-$M 1600 $REL $PY $PIPE/release_pipeline_v2.py slice $REL/run/preparation.json Black $M
  job review-Black-$M 600 $REL $PY scripts/review_plate.py $REL/run Black $M
  job brim-Black-$M 600 $PIPE $PY review_brim.py $REL/run Black $M --output $REL/review/Black_${M}-brim.json
done
job native-review 600 $REL $PY scripts/make_native_review.py
job package 1600 $REL $PY $PIPE/release_pipeline_v2.py package $REL/run/preparation.json --native-review $REL/run/native-review.json
job verify 1600 $PIPE $PY verify_release_v2.py $REL/run --output $REL/run/final-binding-check.json
job x1c-coolplate 1600 $PRINT $PY make_x1c_coolplate.py $REL Black   # shared copy; the pipeline's X1C file is the Textured PEI one
job h2s 1600 $PRINT $PY make_h2s.py $REL Black
job delivery-downloads 1200 $PRINT $PY make_delivery_folder.py $REL    # ~/Downloads/zhengxia_MicroDuck_ThighPlate-L; exits 2 if an X1C plate variant is missing
