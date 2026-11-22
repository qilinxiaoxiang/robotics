#!/bin/zsh
# V1.45 slices: everything still unprinted on one Orange plate, for the H2S only: battery backpack V2 rev M5 frame and cap
# (Swann 39 switch, re-soldered joints, Shawn 2026-11-21 "R 重焊"), the A7Z roof saddle V5 body (USB adapter shelf) and the
# roof plate, and the PRINT-FIT pilot coupon. Replaces the unprinted V1.44. The backpack pilots are sized for the H2S (PRINT-FIT 2026-11-21:
# X1C/Elegoo M2 pilots 1.65, H2S 1.95), so the Downloads folder holds the H2S file only; the pipeline still slices X1C and
# Elegoo internally for its reviews, package and verify. The H2S file uses Bambu PLA Silk+ (the only filament in stock) and
# 100 % sparse infill (Silk+ is weaker across layers; solid bosses carry the M2 screws). No X1C Cool Plate file.
# From release-V1.44/scripts/run_v144.sh. Every job runs under the bounded runner (10 minute cap); logs in logs/. The slicers
# exist only on the MacBook, so this runs here with per-job memory caps, one job at a time.
#   zsh scripts/run_v145.sh
set -e
REL=${0:A:h:h}; PRINT=${REL:h}; SIM=${PRINT:h:h}
PIPE=$SIM/build-pack-20260913/redesign-20260913/printing/13-RELEASE-PIPELINE-20261009
RUNNER=$SIM/build-pack-20260913/redesign-20260913/head-redesign-20261008/run_bounded_cad.py
PY=$HOME/.venvs/microduck-cad/bin/python
VER=V1.45
H2S_FILAMENT='Bambu PLA Silk+ @BBL H2S'
H2S_INFILL='100%'
export MICRODUCK_CAD_RESERVE_MIB=1024
job() {  # name max-mib cwd command...
  local name=$1 mib=$2 dir=$3; shift 3
  local rc=75 tries=0   # exit 75 = another bounded job holds the lock: wait and retry, up to 20 minutes
  while [ $rc -eq 75 ] && [ $tries -lt 20 ]; do
    (cd $dir && /opt/homebrew/bin/python3 $RUNNER --max-mib $mib --seconds 600 --wait-lock-seconds 60 --report $REL/logs/$name-resource.json -- "$@") > $REL/logs/$name.log 2>&1 && rc=0 || rc=$?; tries=$((tries+1))
  done
  echo "$name exit $rc"; grep -v 'lock holder' $REL/logs/$name.log | tail -3 | cut -c1-300
  [ $rc -eq 0 ]
}
[ -x /Volumes/OrcaSlicer/OrcaSlicer.app/Contents/MacOS/OrcaSlicer ] || \
  hdiutil attach -readonly -nobrowse -mountpoint /Volumes/OrcaSlicer ~/Library/Caches/microduck/OrcaSlicer-2.4.2.dmg
mkdir -p $REL/logs
$PY -c "import shutil,sys,pathlib; [shutil.rmtree(pathlib.Path(sys.argv[1])/d, ignore_errors=True) for d in ('run','review','run-h2s','delivery-h2s','run-x1c-cool','delivery-x1c-cool')]" $REL
$PY $REL/scripts/make_slice_manifest.py > $REL/logs/manifest.log 2>&1; echo "manifest exit $?"; tail -2 $REL/logs/manifest.log
$PY $REL/scripts/fetch_retired.py > $REL/logs/retired.log 2>&1; echo "retired exit $?"
job orientation 1600 $PRINT/orientation-study $PY orientation_check.py $REL/manifest-$VER.json --out $REL/review/orientation.json
job prepare 1600 $REL $PY $PIPE/release_pipeline_v2.py prepare $REL/manifest-$VER.json $REL/run
for M in Bambu Elegoo; do
  job slice-Orange-$M 1600 $REL $PY $PIPE/release_pipeline_v2.py slice $REL/run/preparation.json Orange $M
  job review-Orange-$M 600 $REL $PY scripts/review_v145.py $REL/run Orange $M
  job brim-Orange-$M 600 $PIPE $PY review_brim.py $REL/run Orange $M --output $REL/review/Orange_${M}-brim.json
done
job h2s-Orange 1600 $PRINT $PY make_h2s.py $REL Orange --filament "$H2S_FILAMENT" --infill "$H2S_INFILL"
job native-review 600 $REL $PY scripts/make_native_review.py
job package 1600 $REL $PY $PIPE/release_pipeline_v2.py package $REL/run/preparation.json --native-review $REL/run/native-review.json
job verify 1600 $PIPE $PY verify_release_v2.py $REL/run --output $REL/run/final-binding-check.json
job parts-sheet 900 $PRINT $PY make_parts_sheet.py --incremental $REL/manifest-$VER.json --out $REL/PARTS-SHEET-$VER.html
job delivery-folder 1200 $PRINT $PY make_delivery_folder.py $REL --out-root $REL/run/delivery-folder
job delivery-record-h2s 1200 $PRINT $PY make_delivery_folder.py $REL --machines H2S --out-root $REL/run/delivery-folder-H2S   # deliveryRecord for verify_current_design
job delivery-downloads 1200 $PRINT $PY make_delivery_folder.py $REL --machines H2S    # ~/Downloads/zhengxia_MicroDuck_V1.45, H2S only
find ~/Downloads/zhengxia_MicroDuck_$VER -type f | sort
