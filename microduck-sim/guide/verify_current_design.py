#!/usr/bin/env python3
"""Verify the current MicroDuck design: the released incremental print set, the guide built from the same geometry,
the print gate on that guide, the screw stock rule and the live pages. Read-only; it never rebuilds anything.

--scope design   passes when every digital check passes.
--scope project  runs the design checks, then lists the physical work that no file can prove (printing and fitting the
                 current release, bench bring-up, commissioning, the visual-pickup goal). It passes only when
                 PROJECT-CONTEXT.json records each of those as accepted with evidence.
--offline        skips the live-page hash comparison (for use without the tailnet).

Sources: PROJECT-CONTEXT.json current_build.current_incremental_print_release (release) and current_build.design_gate
(served files, physical acceptance); guide/content/interference-audit/gate-receipt.json (run_gate.py).
Writes guide/current-design-verification.json and prints it; exit 0 on pass.
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import re
import subprocess
import sys
import zipfile
from pathlib import Path

import numpy as np

GUIDE = Path(__file__).resolve().parent
SIM = GUIDE.parent
STOCK_M2 = {4, 6, 8, 10}          # memory microduck-screw-stock: even M2 lengths only
# M2.6x6 and M2.6x8: loose screws in the OMX kit bags (Shawn, 2026-10-13); M2.6x8 is also each XL330's factory rear centre.
STOCK_OTHER = {'M2.5x6', 'M2.5x8', 'M2.6x6', 'M2.6x8'}


def sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def rel(p: str | Path) -> Path:
    p = Path(str(p)).expanduser()
    return p if p.is_absolute() else SIM / p


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scope', choices=['design', 'project'], default='design')
    ap.add_argument('--offline', action='store_true')
    args = ap.parse_args()
    ctx = json.loads((SIM / 'PROJECT-CONTEXT.json').read_text())
    cb = ctx['current_build']
    rel_ = cb['current_incremental_print_release']
    gate_cfg = cb['design_gate']
    errors: list[dict] = []
    checks: dict[str, dict] = {}

    def fail(check: str, code: str, detail) -> None:
        errors.append({'check': check, 'code': code, 'detail': detail})

    # 1. Release: manifest parts are the current files; binding, native review and archives match the context.
    c = checks['release'] = {'version': rel_['version'], 'status': rel_['status']}
    if rel_['status'] != 'RELEASED':
        fail('release', 'not_released', rel_['status'])
    manifest = json.loads(rel(rel_['manifest']).read_text())
    if manifest.get('version') != rel_['version']:
        fail('release', 'manifest_version', [manifest.get('version'), rel_['version']])
    c['parts'] = len(manifest['parts'])
    for part in manifest['parts']:
        p = rel(part['path'])
        if not p.is_file() or sha(p) != part['sha256']:
            fail('release', 'part_changed_since_release', part['key'])
    binding = json.loads(rel(rel_['sourceBoundVerification']).read_text())
    c['binding'] = binding.get('status')
    if binding.get('status') != 'RELEASED':
        fail('release', 'binding_not_released', binding.get('status'))
    # Every released plate is centred on the 256 mm bed (Shawn 2026-10-15: the printed V1.18 plate was 38 / 63 mm off centre).
    # Recomputed from the preparation model bounds, so releases prepared before the pipeline check are covered too.
    prep = json.loads((rel(rel_['sourceBoundVerification']).parent / 'preparation.json').read_text())
    offsets = {}
    for row in prep['rows']:
        b = [np.array(x) for x in row['modelBounds']]
        lo = np.min([x[0][:2] for x in b], axis=0); hi = np.max([x[1][:2] for x in b], axis=0)
        offsets[f"{row['color']}_{row['machine']}"] = ((lo + hi) / 2 - 128).round(2).tolist()
    c['plateCentreOffsetMm'] = offsets
    off_centre = {k: v for k, v in offsets.items() if max(abs(x) for x in v) > 1.0}
    if off_centre:
        fail('release', 'plate_not_centred', off_centre)
    native = json.loads(rel(rel_['nativeReview']).read_text())
    c['nativeReviewPassed'] = native.get('passed')
    if native.get('passed') is not True:
        fail('release', 'native_review', native.get('passed'))
    p = rel(rel_['archive'])
    if not p.is_file() or sha(p) != rel_['archiveSha256']:
        fail('release', 'archive_hash', str(p))
    # Downloads copy: the SD zip itself, or (Shawn 2026-10-14, no zip) the folder from print/make_delivery_folder.py: one subfolder per printer holding exactly
    # the delivered machine files, byte for byte.
    p = rel(rel_['downloadsCopy'])
    subset = rel_.get('deliveryMachines')
    if rel_.get('fourFiles') and p.is_dir():
        # V1.47 (Shawn 2026-11-21: "你把三种打印机的打印切片都做出来好了。然后X one C的那个光盘和粗糙盘都做一个，一共四种"): one folder,
        # four files, each byte for byte its source: X1C-TexturedPEI/ and Elegoo/ the pipeline's delivery index, X1C-CoolPlate/
        # the passing Cool Plate result, H2S/ the companion release's passing make_h2s.py file (scripts/add_h2s_and_coolplate.py).
        index = json.loads((rel(rel_['archive']).parent / 'delivery-index.json').read_text())
        exp = {('X1C-TexturedPEI' if f['machine'] == 'Bambu X1 Carbon' else 'Elegoo') + '/' + f['filename']: f['sha256'] for f in index['files']}
        cool = json.loads(rel(rel_['x1cCoolPlate']['result']).read_text())
        h2s = rel(rel_['h2sCompanion']['file']); h2s_res = json.loads((h2s.parents[1] / 'run-h2s/Orange/result.json').read_text())
        ok_ = cool.get('passed') is True and h2s_res.get('passed') is True and h2s_res['delivered']['sha256'] == sha(h2s)
        exp['X1C-CoolPlate/' + Path(cool['delivered']['path']).name] = cool['delivered']['sha256']
        exp['H2S/' + h2s.name] = sha(h2s)
        got = {str(f.relative_to(p)): sha(f) for f in p.rglob('*') if f.is_file() and f.name.endswith(('.gcode', '.gcode.3mf'))}
        c['downloadsFourFiles'] = sorted(got)
        if not ok_ or got != exp or len(got) != 4:
            fail('release', 'downloadsCopy_four_files', {'want': sorted(exp), 'have': sorted(got)})
    elif subset is not None and p.is_dir():
        # A machine-subset delivery (V1.44, make_delivery_folder.py --machines H2S: the backpack pilots are sized for the H2S
        # only, PRINT-FIT 2026-11-21): one subfolder per listed machine, H2S/ holding exactly the passing make_h2s.py files,
        # and at the top the plate pictures make_delivery_folder.py drew for that subset, byte for byte against the release's
        # record of the delivered folder (deliveryRecord).
        assert subset == ['H2S'], subset
        hs = rel_['h2s']; exp = []; ok_ = True
        for h in hs:
            src = rel(h['file']); res = json.loads(rel(h['result']).read_text())
            exp.append((src.name, sha(src)))
            ok_ &= res.get('passed') is True and res['delivered']['sha256'] == sha(src)
        got = sorted((f.name, sha(f)) for f in (p / 'H2S').glob('*') if f.is_file() and not f.name.startswith('.'))
        made = rel(rel_['deliveryRecord'])
        pics = sorted((f.name, sha(f)) for f in made.glob('*-plate.png'))
        top = sorted((f.name, sha(f)) for f in p.iterdir() if f.is_file() and not f.name.startswith('.'))
        c['downloadsH2SFiles'] = len(got); c['downloadsFolderFiles'] = len(top)
        if not ok_ or got != sorted(exp):
            fail('release', 'downloadsCopy_h2s', str(p / 'H2S'))
        if not pics or top != pics or sorted(x.name for x in p.iterdir() if x.is_dir()) != subset:
            fail('release', 'downloadsCopy_folder', str(p))
    elif p.is_dir():
        index = json.loads((rel(rel_['archive']).parent / 'delivery-index.json').read_text())
        # The club X1C has a Cool Plate (Shawn 2026-11-12): when the release lists x1cCoolPlate, X1C-CoolPlate/ holds that
        # file and its plate picture (scripts/make_x1c_coolplate.py, x1c_coolplate_to_delivery.py) in place of X1C/ with the
        # pipeline's Textured PEI file; each needs a passing result whose delivered bytes are the file.
        cools = rel_.get('x1cCoolPlate') or []
        x1c_sub = 'X1C-CoolPlate' if cools else 'X1C'
        want = sorted((f['filename'], f['sha256']) for f in index['files'] if not (cools and f['machine'] == 'Bambu X1 Carbon'))
        have = sorted((f.name, sha(f)) for sub in ('X1C', 'Elegoo') for f in (p / sub).glob('*') if f.is_file() and not f.name.startswith('.'))
        # Since 2026-11-23 make_delivery_folder.py always delivers both X1C plates (Shawn: "切片为什么不出X1C的PEI垫子的"):
        # X1C-TexturedPEI/ holds the pipeline's X1C file renamed ..._Bambu-X1C-TexturedPEI_... (same bytes) and its embedded
        # plate thumbnail, next to X1C-CoolPlate/; such a release must list x1cCoolPlate.
        if (p / 'X1C-TexturedPEI').is_dir():
            if not cools:
                fail('release', 'downloadsCopy_x1c_coolplate_missing', str(p))
            x1c_sub = 'X1C-TexturedPEI'
            exp = []
            for f in [f for f in index['files'] if f['machine'] == 'Bambu X1 Carbon']:
                with zipfile.ZipFile(f['path']) as z:
                    exp += [(f['filename'].replace('_Bambu-X1C_', '_Bambu-X1C-TexturedPEI_'), f['sha256']),
                            (f"{f['color']}_X1C_TexturedPEI_plate.png", hashlib.sha256(z.read('Metadata/plate_1.png')).hexdigest())]
            got = sorted((f.name, sha(f)) for f in (p / 'X1C-TexturedPEI').glob('*') if f.is_file() and not f.name.startswith('.'))
            c['downloadsX1CTexturedPEIFiles'] = len(got)
            if got != sorted(exp):
                fail('release', 'downloadsCopy_x1c_texturedpei', str(p / 'X1C-TexturedPEI'))
            want = sorted((f['filename'], f['sha256']) for f in index['files'] if f['machine'] != 'Bambu X1 Carbon')
        if cools:
            exp = []; ok_ = True
            for h in cools:
                src = rel(h['file']); res = json.loads(rel(h['result']).read_text())
                exp += [(f.name, sha(f)) for f in (src, src.parent / f"{res['color']}_X1C_CoolPlate_plate.png")]
                ok_ &= res.get('passed') is True and res.get('bed') == 'Cool Plate' and res['delivered']['sha256'] == sha(src)
            got = sorted((f.name, sha(f)) for f in (p / 'X1C-CoolPlate').glob('*') if f.is_file() and not f.name.startswith('.'))
            c['downloadsX1CCoolPlateFiles'] = len(got)
            if not ok_ or got != sorted(exp):
                fail('release', 'downloadsCopy_x1c_coolplate', str(p / 'X1C-CoolPlate'))
        extra = sorted(f.name for f in p.iterdir() if f.is_file() and not f.name.startswith('.'))
        previews = sorted(f'{col}-plate.png' for col in {f['color'] for f in index['files']})   # make_delivery_folder.py
        # An extra-printer slice (V1.33 h2s: the club H2S, make_h2s.py) sits in its own H2S/ subfolder: its delivered file and
        # plate picture, byte for byte, from a passing result.
        x1c_subs = ['X1C-TexturedPEI', 'X1C-CoolPlate'] if x1c_sub == 'X1C-TexturedPEI' else [x1c_sub]
        subs = sorted(['Elegoo', *x1c_subs])
        # Since 2026-11-01 every release carries one H2S slice per colour, so h2s may be a list of such entries.
        if rel_.get('h2s'):
            hs = rel_['h2s'] if isinstance(rel_['h2s'], list) else [rel_['h2s']]; subs = sorted(['Elegoo', 'H2S', *x1c_subs]); exp = []; ok_ = True
            for h in hs:
                src = rel(h['file']); res = json.loads(rel(h['result']).read_text())
                exp += [(f.name, sha(f)) for f in (src, src.parent / f"{res['color']}_H2S_plate.png")]
                ok_ &= res.get('passed') is True and res['delivered']['sha256'] == sha(src)
            got = sorted((f.name, sha(f)) for f in (p / 'H2S').glob('*') if f.is_file() and not f.name.startswith('.'))
            c['downloadsH2SFiles'] = len(got)
            if not ok_ or got != sorted(exp):
                fail('release', 'downloadsCopy_h2s', str(p / 'H2S'))
        c['downloadsFolderFiles'] = len(have)
        if have != want or extra != previews or sorted(x.name for x in p.iterdir() if x.is_dir()) != subs:
            fail('release', 'downloadsCopy_folder', str(p))
    elif not p.is_file() or sha(p) != rel_['archiveSha256']:
        fail('release', 'downloadsCopy_hash', str(p))
    world = {p.name: sha(p) for p in (GUIDE / 'print/world').glob('*.stl')}
    # A colour-only reprint (pipeline v2 colourOnlyReprint) is the exact 10/1 stock STL of the instances it replaces, so the
    # guide keeps drawing that part from the full build; it must match its stock record instead of a world file.
    stock = {str(r['object_id']): r['sha256'] for r in json.loads(rel(manifest['baselineStock']['path']).read_text())['copy_records']
             if 'manifest_instance_index' in r} if manifest.get('baselineStock') else {}
    colour_only = [pt for pt in manifest['parts'] if str(pt.get('colourOnlyReprint', '')).strip()]
    c['colourOnlyReprints'] = len(colour_only)
    for pt in colour_only:
        if not pt.get('replacesStockIds') or any(stock.get(str(i)) != pt['sha256'] for i in pt['replacesStockIds']):
            fail('release', 'colour_only_reprint_not_stock', pt['key'])
    # A size variant (V1.30 loose clamp half B beside A) is printed as a spare and never drawn: the guide draws the part it
    # varies, and the variant's own fit record (no overlap with its neighbours, walls passed) stands in for the gate.
    variants = rel_.get('sizeVariants', {})
    keys = {pt['key']: pt for pt in manifest['parts']}
    for key, v in variants.items():
        top = rec = json.loads(rel(v['evidence']).read_text())
        for step in v['recordPath']:
            rec = rec[step]
        if v.get('kind') == 'cad_checks':
            # A spare checked by a CAD checks.py (V1.43 4.3 mm button retainer and plunger, battery-v2-cad-20261120/checks):
            # its fit record has no overlaps, its wall check no failing region, and the checks file reports no failures.
            wall = top
            for step in v['wallPath']:
                wall = wall[step]
            fits = rec.get('overlaps') == {} and wall.get('fail_regions') == [] and top.get('fails') == []
        else:
            fits = ([rec[k]['intersectionMm3'] for k in ('vsJawSupport', 'vsHeadBottom')] == [0.0, 0.0] and rec['wallCheck']['passed'] is True
                    and all(n['minMm'] != 0 for n in rec['vsNeighbours'].values()))
        if key not in keys or v['of'] not in keys or sha(rel(keys[v['of']]['path'])) not in world.values() or not fits:
            fail('release', 'size_variant_unchecked', key)
    c['sizeVariants'] = sorted(variants)
    # A test piece (V1.44 M2 pilot strip from cad-practice/coupons, PRINT-FIT.md) rides on the plate to check the printer's
    # holes; it is not part of the robot, so the guide never draws it. Only files from the shared coupon folder qualify.
    tests = set(rel_.get('testPieces', []))
    for key in tests:
        pt = keys.get(key)
        if not pt or '/cad-practice/coupons/' not in str(rel(pt['path'])):
            fail('release', 'test_piece_not_a_coupon', key)
    c['testPieces'] = sorted(tests)
    # A printer hole variant (V1.47 backpack for the X1C/Elegoo, build_v2.py MICRODUCK_BV2_PRINTER=X1C) is the guide's part
    # with only the hole sizes changed for another printer (PRINT-FIT offsets): the guide draws the default build (guideFile,
    # which must be a world file), the variant has the same bounds and a volume within 60 mm3 of it, and its PRINT-FIT check
    # passes with no failing fit.
    hole_variants = rel_.get('printerHoleVariants', {})
    for key, v in hole_variants.items():
        pt = keys.get(key); gf = rel(v['guideFile'])
        fc = json.loads(rel(v['fitCheck']).read_text())
        fits_ok = bool(fc) and all(f.get('verdict') == 'OK' and not f.get('fails') for f in (fc if isinstance(fc, list) else fc.get('fits', [])))
        same = False
        if pt and gf.is_file():
            import trimesh
            a = trimesh.load(gf, force='mesh'); b = trimesh.load(rel(pt['path']), force='mesh')
            same = bool(np.allclose(a.bounds, b.bounds, atol=0.01) and abs(a.volume - b.volume) < 60)
        if not pt or sha(gf) not in world.values() or not fits_ok or not same:
            fail('release', 'printer_hole_variant_unchecked', key)
    c['printerHoleVariants'] = sorted(hole_variants)
    released = {sha(rel(pt['path'])) for pt in manifest['parts']
                if rel(pt['path']).is_file() and pt not in colour_only and pt['key'] not in variants and pt['key'] not in tests
                and pt['key'] not in hole_variants}
    c['partsInGuideWorld'] = sum(1 for h in released if h in world.values())
    if c['partsInGuideWorld'] != len(released):
        fail('release', 'released_part_missing_from_guide_geometry', len(released) - c['partsInGuideWorld'])

    # 2. Print gate receipt bound to the current guide data and world STLs.
    receipt_p = GUIDE / 'content/interference-audit/gate-receipt.json'
    receipt = json.loads(receipt_p.read_text()) if receipt_p.is_file() else {}
    c = checks['printGate'] = {'checkedAt': receipt.get('checkedAt'), 'guideRevision': receipt.get('guideRevision'),
                               'results': {k: v.get('passed') for k, v in receipt.get('checks', {}).items()}}
    if not receipt.get('passed') or not receipt.get('ranJobs'):
        fail('printGate', 'gate_not_passed', receipt.get('checks') and {k: v for k, v in receipt['checks'].items() if not v['passed']})
    data_sha = sha(GUIDE / 'data/guide-data.json')
    if receipt.get('inputs', {}).get('guideData') != data_sha:
        fail('printGate', 'guide_data_changed_since_gate', 'rerun content/interference-audit/run_gate.py')
    if receipt.get('inputs', {}).get('world') != world:
        changed = sorted(set(world.items()) ^ set(receipt.get('inputs', {}).get('world', {}).items()))
        fail('printGate', 'world_geometry_changed_since_gate', [n for n, _ in changed][:10])

    # 3. Guide HTML built from the current guide data.
    html = (GUIDE / 'dist/MICRODUCK-BUILD.html').read_text(errors='ignore')
    checks['guide'] = {'dataSha256': data_sha[:16], 'embedded': data_sha in html}
    if data_sha not in html:
        fail('guide', 'html_not_built_from_current_data', 'rerun build_guide.py')

    # 4. Screws: only stocked lengths in fasteners.json and the step text.
    fast = json.loads((GUIDE / 'content/fasteners.json').read_text())
    specs = []
    def walk(o):
        if isinstance(o, dict):
            for k, v in o.items():
                if k in ('spec', 'screw') and isinstance(v, str):
                    specs.append(v)
                walk(v)
        elif isinstance(o, list):
            for v in o:
                walk(v)
    walk(fast)
    text = (GUIDE / 'content/steps.py').read_text()
    bad = set()
    for s in specs + re.findall(r'M2(?:\.\d)?\s*[x×]\s*\d+', text):
        m = re.match(r'M(2(?:\.\d)?)\s*[x×]\s*(\d+)', s.replace(' ', ''))
        if not m:
            continue
        d, l = m.group(1), int(m.group(2))
        if (d == '2' and l not in STOCK_M2) or (d != '2' and f'M{d}x{l}' not in STOCK_OTHER):
            bad.add(f'M{d}x{l}')
    checks['screws'] = {'specsRead': len(specs), 'unstocked': sorted(bad)}
    if bad:
        fail('screws', 'unstocked_screw', sorted(bad))

    # 5. Live pages: the served bytes equal the local files.
    live = checks['live'] = {'skipped': args.offline, 'files': {}}
    if not args.offline:
        for route, local in gate_cfg['servedFiles'].items():
            want = sha(rel(local))
            r = subprocess.run(['curl', '-sf', '-H', 'Accept-Encoding: identity', gate_cfg['baseUrl'] + route],
                               capture_output=True, timeout=120)
            got = hashlib.sha256(r.stdout).hexdigest() if r.returncode == 0 else None
            live['files'][route] = got == want
            if got != want:
                fail('live', 'served_bytes_differ' if got else 'not_served', route)

    # 6. Project scope: physical acceptance recorded in the context.
    pending = []
    if args.scope == 'project':
        for item in gate_cfg['physicalAcceptance']:
            if not (item.get('accepted') is True and item.get('evidence')):
                pending.append(item['id'])
        checks['physical'] = {'pending': pending}
        for p in pending:
            fail('physical', 'not_accepted', p)

    report = {'checkedAt': datetime.datetime.now().astimezone().isoformat(timespec='seconds'), 'scope': args.scope,
              'passed': not errors, 'release': rel_['version'], 'checks': checks, 'errors': errors}
    (GUIDE / 'current-design-verification.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if not errors else 1


if __name__ == '__main__':
    sys.exit(main())
