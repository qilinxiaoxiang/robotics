#!/usr/bin/env python3
"""Battery-walk entry to the AWS launcher: the same commands as extensions/flight-20261110/train/aws_train.py (the one
editable source; guide AWS.md beside it), with launches limited to this effort's runs. `launch --run` and every run
name of a `batch` file, and the batch file's own name, must start with bw- or bf-. State, staging, outputs and the
Mac mini paths are aws_train.py's own (train/aws/, ~/code/microduck-train-aws/<run>/), whichever entry is used.

  python3 aws_bw.py launch --run bw-... --worker cmu/finetune/kaggle/scratch_worker.py --flags='...' --dollars D --hours H
  python3 aws_bw.py batch bw-runs.json [--dry-run]
  python3 aws_bw.py status | list | fetch | terminate | reap | sweep ...
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "flight-20261110/train"))
import aws_train  # noqa: E402

PREFIXES = ("bw-", "bf-")


def refuse(what, name):
    sys.exit(f"aws_bw.py: {what} {name!r} does not start with {' or '.join(PREFIXES)}; this entry launches only "
             f"battery-walk runs")


def check(argv):
    if not argv:
        return
    if argv[0] == "launch":
        run = aws_train.flag_value(argv, "--run")
        if not run or not run.startswith(PREFIXES):
            refuse("run name", run)
    elif argv[0] == "batch":
        files = [x for x in argv[1:] if not x.startswith("-")]
        if len(files) != 1:
            sys.exit("aws_bw.py: batch takes one file")
        f = Path(files[0])
        if not f.name.startswith(PREFIXES):
            refuse("batch file name", f.name)
        spec = json.loads(f.read_text())
        for r in spec.get("runs", []):
            run = (spec.get("defaults", {}) | r).get("run")
            if not run or not run.startswith(PREFIXES):
                refuse("batch run name", run)


if __name__ == "__main__":
    check(sys.argv[1:])
    aws_train.main(sys.argv[1:])
