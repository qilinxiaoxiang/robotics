"""Study manifests for Y2 (not variants, not current): the 918 g body and walk61's 650 mAh body (battery-20261104) each with
the box sole (contact/foot-box1-20261123.json) and the crowned sole (contact/foot-sole1-20261123.json) from
cmu/model/contact (the foot-contact agent's layers, uncommitted; their sha1 is written to manifests/hashes.json).
Writes manifests/m{918,650}_{box,crown}.json here. Usage: python y2_manifests.py <microduck_rl dir>"""
import hashlib
import json
import os
import sys

H = os.path.dirname(os.path.abspath(__file__))
RL = sys.argv[1]
MD = os.path.join(RL, "cmu", "model")
os.makedirs(os.path.join(H, "manifests"), exist_ok=True)
BODIES = {"918": ("battery-v2m5-w918-20261123.json", "battery-v2m5-w918-20261123"),
          "650": ("battery-20261104.json", "battery-20261104")}
SOLES = {"box": "contact/foot-box1-20261123.json", "crown": "contact/foot-sole1-20261123.json"}
hashes = {}
for b, (man, vis) in BODIES.items():
    base = json.load(open(os.path.join(MD, "manifests", man)))
    hashes[man] = hashlib.sha1(open(os.path.join(MD, "manifests", man), "rb").read()).hexdigest()
    for s, layer in SOLES.items():
        d = dict(base)
        d["build"] = f"Y2 study: {man} + foot layer {layer}"
        d["visual_variant"] = vis
        d["foot_contact"] = layer
        json.dump(d, open(os.path.join(H, "manifests", f"m{b}_{s}.json"), "w"), indent=0)
        hashes[layer] = hashlib.sha1(open(os.path.join(MD, layer), "rb").read()).hexdigest()
json.dump(hashes, open(os.path.join(H, "manifests", "hashes.json"), "w"), indent=1)
print(hashes)
