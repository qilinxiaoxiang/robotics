#!/bin/bash
# MicroDuck robot checkup for one walking policy (stage T1, ../TRAIN-CONTRACT.json). Runs on the Mac.
#   ./checkup.sh POLICY_NAME [--bank "where the power bank lies"]   at the robot, about 2 minutes
#   ./checkup.sh --replay LOGFILE [--min-s S]                      same numbers from a brain log on this Mac
#   ./checkup.sh --test                                            offline tests (no robot)
# The robot side is only: write /tmp/duck_cmd.json on the A7Z, ps, and tail -n of the brain log. Details: checkup.py.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
case "${1:-}" in
  ""|-h|--help) sed -n '2,6p' "$0"; exit 0 ;;
  --replay) shift; exec python3 "$here/checkup.py" replay "$@" ;;
  --test) exec python3 "$here/test_checkup.py" ;;
  *) policy="$1"; shift; exec python3 "$here/checkup.py" run "$policy" "$@" ;;
esac
