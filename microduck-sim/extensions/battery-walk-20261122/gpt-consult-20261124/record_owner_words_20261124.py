"""Records the owner's requirements of 2026-11-24 00:30 (verbatim) in the contract and the register. Run once."""
import json, pathlib
E = pathlib.Path(__file__).resolve().parents[1]
src = "session 36bac9bf-70c0-4bab-aeb0-55c3a39149bb, 2026-11-24 about 00:30, after he drove bw-s2c-b1 by phone"
words = [
    ("R4", "要把头部的可控性也训在里面，因为我们本身approach的时候就需要训练一个好一点的模型",
     "the head can be posed by command while the robot stands, walks and turns, without the walk degrading (needed for the approach behaviour)",
     "open: robot routine with head raised, level and lowered; none yet", "head_pose_tracking, head command curriculum (trained to +-1.10 rad already; fails on the robot at about 34 deg up)"),
    ("R5", "我尝试了几下弯腰和起身，以及坐下和起身，基本上要么摔倒，要么不听话。你看看是不是也要放在S3里面去训？",
     "bend and rise, sit and rise work on the robot with the 3000 mAh backpack",
     "open: none yet (Pollen's groundpick61 and sitstand61 are 737 g policies; their hand-back goes to the stand slot)", "not in the walking task (body pose weight 0); separate skill policies"),
    ("R6", "明天先要能用。这几个虽然不完美，但凑合还是能用的 ... 至少它能走路",
     "interim: the best S2 policy is the robot's default walking policy from 2026-11-24 (bw-s2c-b2 deployed 00:35 in both slots)",
     "done: deploy gate passed, ~/duck-policy names bw-s2c-b2", "none"),
]
c = json.loads((E / "TRAIN-CONTRACT.json").read_text())
W = c["lines"][0]
W["owner_words"].append({"date": "2026-11-24", "quote": "这个东西是我们在S2的某个种子上再继续微调，还是要从头开始训其他模型？要把头部的可控性也训在里面，因为我们本身approach的时候就需要训练一个好一点的模型 ... 我尝试了几下弯腰和起身，以及坐下和起身，基本上要么摔倒，要么不听话。你看看是不是也要放在S3里面去训？ ... 飞行背包的训练是同步进行，还是要等我们训出一个S3以后，再接着在S3上训练？", "source": src})
(E / "TRAIN-CONTRACT.json").write_text(json.dumps(c, indent=1, ensure_ascii=False) + "\n")
r = json.loads((E / "REQUIREMENTS.json").read_text())
have = {i["id"] for i in r["requirements"]}
for rid, w, req, gate, terms in words:
    if rid not in have:
        r["requirements"].append({"id": rid, "words": w, "date": "2026-11-24", "requirement": req, "gate": gate, "training_terms": terms})
orig = (E / "REQUIREMENTS.json").read_text()
indent = 1 if orig.startswith('{\n "') else 2
(E / "REQUIREMENTS.json").write_text(json.dumps(r, indent=indent, ensure_ascii=False) + "\n")
print("ok", [i["id"] for i in r["requirements"]])
