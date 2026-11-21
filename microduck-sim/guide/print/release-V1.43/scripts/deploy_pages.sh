#!/bin/zsh
# Deploy the V1.43 pages to the Mac mini guide server (hosting/README.md): copy the built main guide, the battery backpack
# guide and PARTS-SHEET-V1.43.html into the canonical hosting folder, rsync them and serve_guide.py (new allowlist route) to
# mac-mini:~/code/microduck-guide, restart the launch agent, then compare each live response's sha256 with the source.
#   zsh scripts/deploy_pages.sh
set -e
REL=${0:A:h:h}; SIM=${REL:h:h:h}
HOST=$SIM/build-pack-20260913/redesign-20260913/leg-guide-20261006
BASE=http://today.tailfc7c94.ts.net:8766
cp $SIM/guide/dist/MICRODUCK-BUILD.html $HOST/MICRODUCK-BUILD.html
cp $SIM/guide/print/battery-v2-cad-20261120/guide/dist/BATTERY-PACK-BUILD.html $HOST/BATTERY-PACK-BUILD.html
cp $REL/PARTS-SHEET-V1.43.html $HOST/PARTS-SHEET-V1.43.html
cd $HOST
rsync -a serve_guide.py MICRODUCK-BUILD.html BATTERY-PACK-BUILD.html PARTS-SHEET-V1.43.html mac-mini:code/microduck-guide/
ssh mac-mini 'launchctl kickstart -k gui/$(id -u)/com.shawnxiang.microduck-guide'
for i in 1 2 3 4 5 6 7 8 9 10; do curl -sf -o /dev/null $BASE/ && break; /bin/sleep 2; done
fail=0
for f in MICRODUCK-BUILD.html BATTERY-PACK-BUILD.html PARTS-SHEET-V1.43.html; do
  want=$(shasum -a 256 $HOST/$f | cut -c1-64)
  got=$(curl -sf -H 'Accept-Encoding: identity' $BASE/$f | shasum -a 256 | cut -c1-64)
  echo "$f local $want live $got $([ "$want" = "$got" ] && echo MATCH || echo DIFFER)"
  [ "$want" = "$got" ] || fail=1
done
exit $fail
