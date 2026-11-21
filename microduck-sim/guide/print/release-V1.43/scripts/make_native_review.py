"""Write run/native-review.json for V1.43 (one Orange plate: battery backpack V2 rev M4 frame, cap and button prints, roof saddle V4
body and roof plate). From release-V1.42/scripts/make_native_review.py. Read-only on the reviews; fails unless every review passed
(scripts/review_v143.py and review_brim.py, both machines).

    ~/.venvs/microduck-cad/bin/python scripts/make_native_review.py
"""
import hashlib, json
from pathlib import Path

HERE = Path(__file__).resolve().parent; REL = HERE.parent; RUN = REL / 'run'


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def ref(p):
    return {'path': str(Path(p).resolve()), 'sha256': sha(p)}


prep = json.loads((RUN / 'preparation.json').read_text())
assert {r['color'] for r in prep['rows']} == {'Orange'}
reviews, o = {}, {}
for m in ('Bambu', 'Elegoo'):
    p = REL / f'review/Orange_{m}-review.json'; o[m] = json.loads(p.read_text()); assert o[m]['passed'] is True, p
    reviews[f'Orange_{m}'] = ref(p)
    p = REL / f'review/Orange_{m}-brim.json'; assert json.loads(p.read_text())['passed'] is True, p
    reviews[f'Orange_{m}_brim'] = ref(p)
archives = {}
for row in prep['rows']:
    res = json.loads((RUN / f"native/{row['color']}_{row['machine']}/result.json").read_text())
    a = Path(res['archive']['path']).resolve(); archives[str(a)] = sha(a)
fl = lambda m, k: o[m]['firstLayerComparison'][f'{k}_1']['v111']
keys = ('battery_v2_frame', 'battery_v2_cap', 'saddle_body', 'roof_plate', 'battery_v2_btn_retainer', 'battery_v2_btn_retainer43',
        'battery_v2_btn_plunger43')
notes = ('V1.43 on one Orange plate: battery backpack V2 rev M4 frame (front face down) and cap (back face down), the roof '
         'saddle V4 body (flat floor down) and the roof plate (flat top down) in the first row; the 5 mm button retainer, the 4.3 mm '
         'retainer and the 4.3 mm plunger in the second row. First layer, Bambu / Elegoo: ' + ', '.join(f"{k} {fl('Bambu', k)} / {fl('Elegoo', k)} mm2" for k in keys) + '. '
         'No support region is required: the saddle port window top is bridged, as on the printed V1.35 body. Brims as planned (review_brim.py).')
out = dict(passed=True, preparationSha256=sha(RUN / 'preparation.json'), reviewNotes=notes, nativeArchives=archives, reviews=reviews)
(RUN / 'native-review.json').write_text(json.dumps(out, indent=2) + '\n')
print(json.dumps({'passed': True, 'reviews': list(reviews), 'archives': len(archives)}))
