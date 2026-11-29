#!/usr/bin/env python3
"""Check and print FETCH-PROBLEMS.json: every problem Shawn reported about the fetch (approach, bite, rise, hand-back,
end to end), each with his words, the cause, one countermeasure and where it stands.

Reports to Shawn about the fetch are written from this list (`--zh` prints the Chinese lines), never from memory of
the chat. A problem he states goes in here in the same turn.

The check fails when
  - an entry lacks his words, the time, a cause (or the test that will find it), a countermeasure, a status or a next step;
  - a status claims the robot ("on_robot", "robot_verified") without `robot_evidence` naming a file that exists;
  - an entry asks Shawn to do something at the robot (`ask_shawn`) without `existing_data_checked`: the records that were
    read first and what each one lacks. A test is asked of him only for a datum no record holds.
It reads structure only: it cannot tell whether a cause is true or a quote is real.
"""
import argparse
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[2]                      # the repository root
STATUSES = {
    "open": "没有修复，原因或方案还缺",
    "cause_found": "原因已查明，修复还没做",
    "in_progress": "修复正在做",
    "coded_not_on_robot": "已写好并通过离线测试，还没上真机",
    "on_robot": "已在真机上，效果未验证",
    "robot_verified": "真机验证通过",
    "answered": "是提问，已回答",
}
NEEDS_ROBOT_EVIDENCE = {"on_robot", "robot_verified"}


def check(data):
    errs = []
    seen = set()
    for e in data.get("problems", []):
        pid = e.get("id", "?")
        if pid in seen:
            errs.append(f"{pid}: duplicate id")
        seen.add(pid)
        for k in ("id", "zh", "problem", "countermeasure", "status", "next"):
            if not str(e.get(k, "")).strip():
                errs.append(f"{pid}: missing {k}")
        words = e.get("words") or []
        if not words or any(not w.get("quote") or not w.get("time") for w in words):
            errs.append(f"{pid}: needs Shawn's words with their time (or `found_by_agent` with a time)")
        if not (str(e.get("cause", "")).strip() or str(e.get("cause_unknown_test", "")).strip()):
            errs.append(f"{pid}: needs a cause, or cause_unknown_test naming the test that will find it")
        st = e.get("status")
        if st not in STATUSES:
            errs.append(f"{pid}: status {st!r} is not one of {sorted(STATUSES)}")
        if st in NEEDS_ROBOT_EVIDENCE:
            ev = e.get("robot_evidence")
            if not ev or not (ROOT / ev).exists():
                errs.append(f"{pid}: status {st} needs robot_evidence naming an existing file (got {ev!r})")
        ask = e.get("ask_shawn")
        if ask:
            if not str(ask.get("action", "")).strip():
                errs.append(f"{pid}: ask_shawn needs the action")
            checked = ask.get("existing_data_checked") or []
            if not checked or any(not c.get("source") or not c.get("lacks") for c in checked):
                errs.append(f"{pid}: ask_shawn needs existing_data_checked (each with source and what it lacks)")
    return errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path", nargs="?", default=str(HERE / "FETCH-PROBLEMS.json"))
    ap.add_argument("--zh", action="store_true", help="print the Chinese one-line list for a chat report")
    a = ap.parse_args()
    data = json.loads(pathlib.Path(a.path).read_text(encoding="utf-8"))
    errs = check(data)
    order = list(STATUSES)
    probs = sorted(data.get("problems", []), key=lambda e: (order.index(e["status"]) if e.get("status") in order else 99,
                                                             e.get("id", "")))
    for e in probs:
        st = e.get("status", "?")
        if a.zh:
            print(f"{e.get('id')} [{STATUSES.get(st, st)}] {e.get('zh')}")
            print(f"    对策：{e.get('countermeasure_zh', e.get('countermeasure'))}")
            if e.get("ask_shawn"):
                print(f"    需要你：{e['ask_shawn'].get('zh', e['ask_shawn'].get('action'))}")
        else:
            print(f"{e.get('id')} [{st}] {e.get('problem')}")
            print(f"    next: {e.get('next')}")
    counts = {}
    for e in probs:
        counts[e.get("status")] = counts.get(e.get("status"), 0) + 1
    print("counts: " + ", ".join(f"{k} {counts[k]}" for k in order if k in counts) + f"; total {len(probs)}")
    if errs:
        print("FAIL:")
        for m in errs:
            print("  " + m)
        return 1
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
