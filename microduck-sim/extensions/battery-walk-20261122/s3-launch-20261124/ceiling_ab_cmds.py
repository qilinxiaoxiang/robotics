"""Write commands.json for the current-limit A/B (bw-s3-ceil-ab): the S3 screen cells (A, B+0.3, B-0.3, 12 seeds,
copied from the existing S3 commands) for b2, bw-s3-w0-1 model_5999 and bw-s3-wh-2 model_5999, and Y1's old/new
backpack pair (balance stand 15 s, 7.9 V, drop 0.036, mu 0.4, 10 seeds: 650 mAh no shift, current backpack with the
zero shift), each at --current-limit 1.47 and 1.75. Run from microduck_rl/. Prints the --input flags."""
import json
import sys
from pathlib import Path

RUN = "bw-s3-ceil-ab"
LIMITS = ("1.47", "1.75")
SI = Path("cmu/finetune/kaggle/sim_inputs")
S3 = [("bw-s3-screen-w0", "frozen-b2"), ("bw-s3-screen-w0", "bw-s3-w0-1_5999"), ("bw-s3-screen-wh", "bw-s3-wh-2_5999")]
Y1_MODELS = "cmu/whole/runtime-overlay/models"
ZERO = ["--zero", "left_hip_roll", "5.5", "--zero", "right_hip_roll", "-3.5", "--zero", "head_roll", "-3.5",
        "--zero", "head_yaw", "-5"]
Y1_BASE = ["--vx", "0", "--walk-s", "15", "--stand-s", "0", "--volt", "7.9", "--drop", "0.036", "--floor-mu", "0.4",
           "--models", Y1_MODELS]


def main():
    if not Path("cmu/mac/brain_sim_check.py").is_file():
        sys.exit("run from microduck_rl/")
    cmds, inputs = [], set()
    for run, tag in S3:
        src = [c for c in json.loads((SI / run / "commands.json").read_text()) if c["name"].startswith(tag + "_")]
        assert len(src) == 36, (tag, len(src))
        inputs |= {str(SI / run / tag / "walk61.onnx"), str(SI / run / tag / "stand61.onnx")}
        for lim in LIMITS:
            for c in src:
                name = f"{c['name']}_I{lim.replace('.', '')}"
                argv = list(c["argv"])
                k = argv.index("--tick-log")
                argv[k + 1] = "{run_dir}/ticks/" + name + ".jsonl"
                cmds.append(dict(name=name, argv=argv + ["--current-limit", lim]))
    inputs |= {Y1_MODELS + "/walk61.onnx", Y1_MODELS + "/stand61.onnx"}
    y1 = {"y1old_none": ["--model", "asbuilt", "--manifest", "cmu/model/manifests/battery-20261104.json",
                         "--historical-model", "Y1 anchor: 650 mAh backpack the robot walked on"],
          "y1cur_shift": ["--model", "asbuilt", "--manifest", "current"] + ZERO}
    for lim in LIMITS:
        for cell, head in y1.items():
            for s in range(10):
                name = f"{cell}_s{s}_I{lim.replace('.', '')}"
                cmds.append(dict(name=name, argv=["{python}", "cmu/mac/brain_sim_check.py"] + head + Y1_BASE +
                                 ["--seed", str(s), "--current-limit", lim]))
    out = SI / RUN
    out.mkdir(parents=True, exist_ok=True)
    (out / "commands.json").write_text(json.dumps(cmds, indent=1))
    for p in sorted(inputs):
        assert Path(p).is_file(), p
    print(len(cmds), "commands ->", out / "commands.json")
    print("--commands " + str(out / "commands.json") + " " + " ".join("--input " + p for p in sorted(inputs)))


if __name__ == "__main__":
    main()
