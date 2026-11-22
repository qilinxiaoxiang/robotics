"""Write run/native-review.json for V1.47 (one Orange plate, X1C/Elegoo holes: battery backpack V2 rev M5 frame and cap, PRINT-FIT pilot coupon). From release-V1.44/scripts/make_native_review.py. Read-only on the reviews; fails unless every
review passed (scripts/review_v146.py and review_brim.py, both machines).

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
keys = ('battery_v2_frame', 'battery_v2_cap', 'pilot_coupon')
notes = ('V1.47 on one Orange plate, one row: battery backpack V2 rev M5 frame (front face down), cap (back face down), both with '
         'the X1C/Elegoo hole sizes, and the PRINT-FIT pilot coupon (as modelled, bottom down). Delivered for the X1C (Textured PEI '
         'and Cool Plate) and the Elegoo, 100 % infill; the H2S file is V1.46. First layer, Bambu / Elegoo: ' + ', '.join(f"{k} {fl('Bambu', k)} / {fl('Elegoo', k)} mm2" for k in keys) + '. '
         'No support region is required. Brims as planned (review_brim.py).')
out = dict(passed=True, preparationSha256=sha(RUN / 'preparation.json'), reviewNotes=notes, nativeArchives=archives, reviews=reviews)
(RUN / 'native-review.json').write_text(json.dumps(out, indent=2) + '\n')
print(json.dumps({'passed': True, 'reviews': list(reviews), 'archives': len(archives)}))
