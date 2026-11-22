#!/bin/zsh
# V1.47 slices: the battery backpack V2 rev M5 frame and cap with the X1C/Elegoo hole sizes and the PRINT-FIT pilot coupon,
# one Orange plate, for the X1C (Textured PEI and Cool Plate) and the Elegoo Centauri Carbon, 100 % infill (Shawn 2026-11-21:
# "你把三种打印机的打印切片都做出来好了。然后X one C的那个光盘和粗糙盘都做一个，一共四种"). V1.46 is the H2S file of the same parts
# with the H2S holes; its file is copied into the V1.47 Downloads folder, which then holds four files:
# H2S/, X1C-TexturedPEI/, X1C-CoolPlate/, Elegoo/. From release-V1.46/scripts/run_v146.sh. Every job runs under the bounded
# runner (10 minute cap); logs in logs/. The slicers exist only on the MacBook.
#   zsh scripts/run_v147.sh
set -e
REL=${0:A:h:h}; PRINT=${REL:h}; SIM=${PRINT:h:h}
PIPE=$SIM/build-pack-20260913/redesign-20260913/printing/13-RELEASE-PIPELINE-20261009
RUNNER=$SIM/build-pack-20260913/redesign-20260913/head-redesign-20261008/run_bounded_cad.py
PY=$HOME/.venvs/microduck-cad/bin/python
VER=V1.47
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
$PY -c "import shutil,sys,pathlib; [shutil.rmtree(pathlib.Path(sys.argv[1])/d, ignore_errors=True) for d in ('run','review','run-x1c-cool','delivery-x1c-cool','run-fit')]" $REL
(cd $PRINT/battery-v2-cad-20261120 && MICRODUCK_BV2_PRINTER=X1C /tmp/microduck-cad-venv/bin/python build_v2.py > $REL/logs/build-x1c.log 2>&1); echo "build-x1c exit $?"
$PY $REL/scripts/fit_check_x1c.py > $REL/logs/fit-x1c.log 2>&1; echo "fit-x1c exit $?"; tail -1 $REL/logs/fit-x1c.log
$PY $REL/scripts/make_slice_manifest.py > $REL/logs/manifest.log 2>&1; echo "manifest exit $?"; tail -2 $REL/logs/manifest.log
$PY $REL/scripts/fetch_retired.py > $REL/logs/retired.log 2>&1; echo "retired exit $?"
job orientation 1600 $PRINT/orientation-study $PY orientation_check.py $REL/manifest-$VER.json --out $REL/review/orientation.json
job prepare 1600 $REL $PY $PIPE/release_pipeline_v2.py prepare $REL/manifest-$VER.json $REL/run
for M in Bambu Elegoo; do
  job slice-Orange-$M 1600 $REL $PY $PIPE/release_pipeline_v2.py slice $REL/run/preparation.json Orange $M
  job review-Orange-$M 600 $REL $PY scripts/review_v147.py $REL/run Orange $M
  job brim-Orange-$M 600 $PIPE $PY review_brim.py $REL/run Orange $M --output $REL/review/Orange_${M}-brim.json
done
job native-review 600 $REL $PY scripts/make_native_review.py
job package 1600 $REL $PY $PIPE/release_pipeline_v2.py package $REL/run/preparation.json --native-review $REL/run/native-review.json
job verify 1600 $PIPE $PY verify_release_v2.py $REL/run --output $REL/run/final-binding-check.json
job parts-sheet 900 $PRINT $PY make_parts_sheet.py --incremental $REL/manifest-$VER.json --out $REL/PARTS-SHEET-$VER.html
job delivery-folder 1200 $PRINT $PY make_delivery_folder.py $REL --machines X1C,Elegoo --out-root $REL/run/delivery-folder
job delivery-downloads 1200 $PRINT $PY make_delivery_folder.py $REL --machines X1C,Elegoo    # ~/Downloads/zhengxia_MicroDuck_V1.47
# the Cool Plate slice comes after the delivery folders: make_delivery_folder.py swaps it in for the Textured PEI file when present
job x1c-coolplate 1600 $REL $PY scripts/make_x1c_coolplate.py $REL Orange
$PY $REL/scripts/add_h2s_and_coolplate.py > $REL/logs/four-files.log 2>&1; echo "four-files exit $?"; cat $REL/logs/four-files.log
