#!/bin/bash
# MicroDuck robot checkup for one walking policy (stage T1, ../TRAIN-CONTRACT.json). Runs on the Mac.
#   ./checkup.sh POLICY_NAME [--bank "where the power bank lies"] [--no-pause]
#                                       at the robot: 3 walks, 3 right, 3 left; about 4 minutes with put-backs, 2 without
#   ./checkup.sh --replay LOGFILE [--min-s S]                      same numbers from a brain log on this Mac
#   ./checkup.sh --test                                            offline tests (no robot)
# The robot side is only: write /tmp/duck_cmd.json on the A7Z, ps, and tail -n of the brain log. Details: checkup.py.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
case "${1:-}" in
  ""|-h|--help) sed -n '2,7p' "$0"; exit 0 ;;
  --replay) shift; exec python3 "$here/checkup.py" replay "$@" ;;
  --test) exec python3 "$here/test_checkup.py" ;;
  *) policy="$1"; shift; exec python3 "$here/checkup.py" run "$policy" "$@" ;;
esac
