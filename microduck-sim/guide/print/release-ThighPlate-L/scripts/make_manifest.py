"""Write the ThighPlate-L incremental release manifest (13-RELEASE-PIPELINE schema 1, pipeline v2).

ThighPlate-L reprints the left-leg "Thigh reinforcing plate B" (stock community-22.stl, copy-manifest object 54, print-manifest
instances[16]) unchanged in Black PLA: the plate on the robot's left leg is damaged (2026-11-23). The STL is the 10/1 print file
in its printed pose (flat on its 58 x 45 face, 1.0 mm tall), so the row is the exact stock STL with an identity pose and a
`damageReprint` reason. Side from the guide's solids report (key `plate`, module left-leg, 05_community-22.stl). Built from
release-V1.27 (damage reprint of community-32); base manifest manifest-V1.27.json (profiles, baseline stock, contract).
100 % sparse infill so the 1 mm plate is fully dense even if a layer is left between top and bottom shells.

    ~/.venvs/microduck-cad/bin/python scripts/make_manifest.py
"""
import hashlib, json, sys
from pathlib import Path
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent; REL = HERE.parent; PRINT = REL.parent; SIM = PRINT.parent.parent
VER = 'ThighPlate-L'
BASE = PRINT / 'release-V1.27/manifest-V1.27.json'
STL = SIM / 'build-pack-20260913/assembly/print-parts/community-22.stl'
STL_SHA = '4fa5a1d6573b1b444ee15d5df53582c5ecf7f1bbb0d14587835004640dbf148b'   # copy-manifest object 54
SOLIDS = SIM / 'guide/content/interference-audit/solids-report.json'
sys.path.insert(0, str(SIM / 'build-pack-20260913/redesign-20260913/printing/13-RELEASE-PIPELINE-20261009'))
import wall_check  # noqa: E402
WALL_REASON = ('stock community-22 (1.0 mm thigh reinforcing plate) as printed in the 10/1 batch, which served on the robot '
               'until it was damaged; reprinted unchanged')
FULL = {'sparse_infill_density': '100%', 'sparse_infill_pattern': 'zig-zag'}


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def ref(p):
    p = Path(p); assert p.is_file(), p
    return {'path': str(p.resolve()), 'sha256': sha(p)}


def main():
    assert sha(STL) == STL_SHA, 'community-22.stl differs from the printed stock'
    side = next(p for p in json.loads(SOLIDS.read_text())['records'] if p['key'] == 'plate')
    assert side['module'] == 'left-leg' and side['source']['path'].endswith('05_community-22.stl'), side
    m = trimesh.load(STL, force='mesh', process=False); m.apply_translation([0, 0, -m.bounds[0, 2]])
    area = float(m.area_faces[np.max(np.abs(m.triangles[:, :, 2]), axis=1) <= .01].sum())
    size = (m.bounds[1] - m.bounds[0]).round(2).tolist()
    assert abs(size[0] - 58.06) < .05 and abs(size[1] - 45.0) < .05 and abs(size[2] - 1.0) < .01, size
    regs = [g for g in wall_check.check(m.copy(), (), 'plate_left')['regions'] if g['status'] == 'FAIL']
    allow = [dict(bbox=[[c - .05 for c in g['bbox'][0]], [c + .05 for c in g['bbox'][1]]], minMm=round(g['minMm'] - .005, 3), reason=WALL_REASON) for g in regs]
    evidence = REL / 'damage-evidence.json'
    evidence.write_text(json.dumps(dict(
        report='2026-11-23: the thigh reinforcing plate B on the MicroDuck left leg is damaged; reprint it unchanged, quantity 1, Black PLA.',
        part='Thigh reinforcing plate B (left leg)', stockObjectId='54', printManifestInstance=16, stl=ref(STL),
        sideSource=dict(ref(SOLIDS), key='plate', module=side['module'], sourcePath=side['source']['path']),
        colourSource='Black PLA: available per microduck-sim/CURRENT-STATE.json print_filament_stock (verified 2026-11-12)'), indent=1))
    row = dict(
        key='plate_left', color='Black', quantity=1, decision='replacement', replacesStockIds=['54'],
        path=str(STL), sha256=STL_SHA, sourceFrame='10/1 print STL (already in its print pose)',
        sourceToPrint=np.eye(4).tolist(), flatContact={'minimumAreaMm2': round(0.95 * area, 1)},
        poseName='10/1 pose', poseOrigin=f'10/1 pose, flat on its 58 x 45 face, {size[2]} mm tall, {area:.1f} mm2 contact.',
        poseCheck=dict(printStl=ref(STL), bedContactMm2=round(area, 2), printSizeMm=size, note='10/1 print STL dropped to the bed'),
        changeReason='Damage reprint: the left thigh reinforcing plate B is damaged (2026-11-23); stock geometry, Black PLA.',
        damageReprint='The left-leg thigh reinforcing plate B (community-22, 10/1 batch) is damaged; same part, reprinted unchanged.',
        supersedes='plate (left leg): the damaged community-22 from the 10/1 batch',
        incrementalEvidence=ref(evidence), thinWallAllowances=allow)
    base = json.loads(BASE.read_text())
    # donor profiles as bound by the newest release (Black_Bambu was resliced for the Textured PEI Plate in V1.41)
    base['profiles'] = json.loads((PRINT / 'release-V1.47/manifest-V1.47.json').read_text())['profiles']
    lo = m.bounds[0]
    base['parts'] = [row]
    base['placements'] = {'Black': [dict(key='plate_left', copy=1, translation=[round(128.0 - size[0] / 2 - float(lo[0]), 4), round(128.0 - size[1] / 2 - float(lo[1]), 4), 0.0])]}
    base['processOverrides'] = {'Black_Bambu': dict(FULL), 'Black_Elegoo': dict(FULL)}
    base['processOverrideReason'] = '100 % sparse infill (zig-zag): the 1 mm plate prints fully dense.'
    base['retiredParts'] = []
    base['version'] = VER
    base['prototypeScope'] = f'{VER}: one Black plate with the left thigh reinforcing plate B, reprinted unchanged because the printed one is damaged.'
    base['knownFitBoundary'] = 'Same STL and pose as the 10/1 plate that fitted; no new fit.'
    base.pop('deferred', None)
    base['deliveryContract'] = dict(base['deliveryContract'], colors=['Black'], filesPerColor=2, fileCount=2,
                                    baseline='printed releases through V1.47',
                                    supersedes=['the damaged left thigh reinforcing plate B (community-22, 10/1 batch)'], status='INCREMENTAL_REPRINT')
    (REL / f'manifest-{VER}.json').write_text(json.dumps(base, indent=1, ensure_ascii=False))
    print(json.dumps(dict(contact=round(area, 1), size=size, thin=[(g['minMm'], g['areaMm2']) for g in regs], placements=base['placements'])))


if __name__ == '__main__':
    main()
