"""Cut the real CAD (shells, rear pack, saddle V1.35, A7Z, 6530B) at x = -30 (seen from behind) and y = +10 (seen from the left); write sections.json."""
import json, sys, trimesh, numpy as np
from pathlib import Path
H = Path(__file__).resolve().parent; S = H.parent; W = S.parents[0] / 'world'
parts = {'shell_left': W/'shell_left.stl', 'shell_right': W/'shell_right.stl', 'rear_pack': W/'rear_pack.stl',
         'saddle': S/'build/saddle_body-world.stl', 'lid': S/'build/saddle_lid-world.stl', 'pcb': S/'build/a7z_pcb-world.stl',
         'heatsink': S/'build/heatsink_6530b-world.stl', 'back_plate': None}
out = {}
for cut, (orig, normal, ax) in {'xs': ([-21.5, 0, 0], [1, 0, 0], (1, 2)), 'y10': ([0, 10, 0], [0, 1, 0], (0, 2))}.items():
    out[cut] = {}
    for n, p in parts.items():
        if p is None or not Path(p).exists(): continue
        m = trimesh.load(str(p), force='mesh')
        sec = m.section(plane_origin=orig, plane_normal=normal)
        if sec is None: continue
        polys = []
        for e in sec.discrete:
            polys.append([[round(float(v[ax[0]]), 2), round(float(v[ax[1]]), 2)] for v in e])
        out[cut][n] = polys
json.dump(out, open(H/'sections.json', 'w'))
for c in out: print(c, {k: len(v) for k, v in out[c].items()})
