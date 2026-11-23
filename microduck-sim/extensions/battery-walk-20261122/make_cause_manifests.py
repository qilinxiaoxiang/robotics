"""Study manifests for the forward-lean cause sweep (cause_sweep.sh): copies of the current mass manifest
(battery-v2m5-20261121) with the battery backpack V2 parts (the 11 add-bv2-* parts, 177.5 g, masses estimated, not
weighed) scaled in mass or moved. Labelled studies, never the current model: current.json is not touched.
Output: cause-manifests/<name>.json. Usage: python3 make_cause_manifests.py"""
import copy, json, os

W = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.normpath(os.path.join(W, "..", ".."))
CUR = json.load(open(os.path.join(SIM, "microduck_rl/cmu/model/current.json")))
SRC = os.path.join(SIM, "microduck_rl", CUR["mass_manifest"])
OUT = os.path.join(W, "cause-manifests")

# name: (mass scale, shift mm [x forward, y left, z up] in trunk_base)
VARIANTS = {"bp_x1.2": (1.2, (0, 0, 0)), "bp_x1.5": (1.5, (0, 0, 0)), "bp_x2": (2.0, (0, 0, 0)),
            "bp_back15": (1.0, (-15, 0, 0)), "bp_fwd15": (1.0, (15, 0, 0)), "bp_up15": (1.0, (0, 0, 15)),
            "bp_x1.5_back15": (1.5, (-15, 0, 0))}


def main():
    base = json.load(open(SRC))
    os.makedirs(OUT, exist_ok=True)
    for name, (k, d) in VARIANTS.items():
        m = copy.deepcopy(base)
        n, g0, g1 = 0, 0.0, 0.0
        for p in m["parts"]:
            if not p["id"].startswith("add-bv2-"):
                continue
            n += 1; g0 += p["mass_kg"]
            p["mass_kg"] *= k
            if "inertia_about_com_kg_m2" in p:
                p["inertia_about_com_kg_m2"] = [[v * k for v in row] for row in p["inertia_about_com_kg_m2"]]
            p["position_m"] = [v + dd / 1000 for v, dd in zip(p["position_m"], d)]
            g1 += p["mass_kg"]
        assert n == 11, n
        m["visual_variant"] = CUR["variant"]
        m["study"] = (f"battery-walk-20261122 forward-lean cause sweep {name}: the 11 add-bv2-* parts x{k} mass "
                      f"({g0 * 1000:.1f} g -> {g1 * 1000:.1f} g), moved {d} mm; NOT the robot as built")
        m["build"] = f"{CUR['variant']} study {name}: " + m["build"]
        json.dump(m, open(os.path.join(OUT, name + ".json"), "w"), indent=1)
        print(name, f"{g0 * 1000:.1f} g -> {g1 * 1000:.1f} g, shift {d} mm")


if __name__ == "__main__":
    main()
