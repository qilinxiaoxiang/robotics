"""Writes t1_exam_assets.args (the --repo-asset list every T1 exam shares) and t1_exam_launch.txt (the three launch
lines), checking that every source file exists now except the T1 ONNX, which exist only after training is fetched.

    python3 t1_exam_lines.py        (no launch; prints what is missing)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
E = os.path.dirname(HERE)
WT = "/Users/xiangzheng/code/robotics/microduck-sim/microduck_rl-walkstep"
OVL = f"{WT}/cmu/whole/runtime-overlay/models"
TRAIN_OUT = "/Users/xiangzheng/code/robotics/microduck-sim/extensions/flight-20261110/train/aws/out"
RCN030 = f"{WT}/cmu/step/models/rcn030_w918.onnx"
SKILLS = ("dock_commander", "groundpick61", "kick_left61", "kick_right61", "nudge61", "seepick61", "seepickpix_dk61",
          "sitstand61")
Y4_CELLS = ("1701_s1", "1718_s1", "1718_s2", "1718_s3", "1718_s4")
LONG = sorted(f[:-5] for f in os.listdir(os.path.join(HERE, "t1-long", "replays")) if f.endswith(".json"))


def common():
    a = [("y4/y4_cell.py", f"{HERE}/y4_cell.py"), ("y4/y4_metrics.py", f"{HERE}/y4_metrics.py"),
         ("y4/y4_hb.py", f"{HERE}/y4_hb.py"), ("y4/t1_exam.sh", f"{HERE}/t1_exam.sh"),
         ("y4/t1_summary.py", f"{HERE}/t1_summary.py"),
         ("y4/settle/settle_after_release.py", f"{HERE}/settle/settle_after_release.py"),
         ("y4/compare.py", f"{E}/michael-compare-20261124/compare.py"),
         ("y4/out/stretches.json", f"{HERE}/y4-out/stretches.json")]
    a += [(f"y4/out/replays/{c}.json", f"{HERE}/y4-out/replays/{c}.json") for c in Y4_CELLS]
    a += [("y4/long/stretches.json", f"{HERE}/t1-long/stretches.json")]
    a += [(f"y4/long/replays/{c}.json", f"{HERE}/t1-long/replays/{c}.json") for c in LONG]
    a += [(f"y4/models-rcn030/{s}.onnx", f"{OVL}/{s}.onnx") for s in SKILLS]
    return a


def policy(src):
    return [("y4/models-rcn030/walk61.onnx", src), ("y4/models-rcn030/stand61.onnx", src)]


def args(pairs):
    return " ".join(f"--repo-asset {d}={s}" for d, s in pairs)


def line(run, mode, src):
    return (f"python3 aws_bw.py launch --run {run} --repo {WT} --market on-demand --types g4dn.2xlarge --dollars 0.8 "
            f"--hours 1.0 --cmd 'bash y4/t1_exam.sh {mode}' {args(common() + policy(src))}")


def main():
    miss = [s for _, s in common() + policy(RCN030) if not os.path.isfile(s)]
    open(os.path.join(HERE, "t1_exam_assets.args"), "w").write(" " + args(common()) + "\n")
    runs = [("bw-t1-exam-s1", "full", f"{TRAIN_OUT}/bw-t1-s1/out/t1_s1_1499.onnx"),
            ("bw-t1-exam-s2", "full", f"{TRAIN_OUT}/bw-t1-s2/out/t1_s2_1499.onnx"),
            ("bw-t1-exam-rcn030", "long", RCN030)]
    L = [f"Stage T1 exam launch lines (written by t1_exam_lines.py, none run). Run from {E} on the MacBook.",
         "Order: bw-t1-exam-rcn030 can go now (it needs no T1 output); bw-t1-exam-s1 and -s2 once "
         "`python3 aws_bw.py fetch --run bw-t1-sN` has put t1_sN_1499.onnx on disk. On-demand G quota is 16 vCPUs and each "
         "exam takes 8, so two exams fit at once only when no training holds G vCPUs.",
         "Cap 0.8 USD and 1.0 h each (g4dn.2xlarge 0.765 USD/h all-in, so the hour cap binds at about 0.77 USD).",
         "Expected (from bw-y4-aws-3: about 9 min fixed boot, uv sync and final pull; a cell's wall is about "
         "2 rounds x 0.72 s per simulated s x (span + 6.5 s) + 12 s):",
         "  full: five Y4 cells about 13.5 min (bw-y4-aws-3's own walls 557 + 112 + 69 + 42 + 25 s) + long set about "
         "8.5 min (11 cells, 196 s of replay) + summary about 1 min + 9 min fixed = about 32 min, about 0.41 USD. "
         "A policy that falls early in 1701_s1 finishes sooner.",
         "  long: about 8.5 + 1 + 9 = about 19 min, about 0.24 USD.",
         "Fetch: python3 aws_bw.py fetch --run <run>; outputs land in "
         f"{TRAIN_OUT}/<run>/out/ (t1_summary.json, heartbeat.json, cells/<run>/<cell>/cell.json, logs/).",
         "Verdict (under a second, stdlib only): python3 "
         f"{HERE}/t1_compare.py --t1 {TRAIN_OUT}/bw-t1-exam-s1/out --rcn-y4 {HERE}/y4-out/bw-y4-aws-3 "
         f"--rcn-long {TRAIN_OUT}/bw-t1-exam-rcn030/out",
         ""]
    for run, mode, src in runs:
        L += [f"{run} ({mode}; policy {src}):", "", line(run, mode, src), ""]
    open(os.path.join(HERE, "t1_exam_launch.txt"), "w").write("\n".join(L))
    print("wrote t1_exam_assets.args and t1_exam_launch.txt;", len(common()), "common assets; missing now:", miss or "none")


if __name__ == "__main__":
    main()
