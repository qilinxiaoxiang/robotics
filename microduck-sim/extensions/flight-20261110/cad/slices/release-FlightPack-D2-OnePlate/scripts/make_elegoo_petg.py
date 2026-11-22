"""Elegoo Centauri Carbon PETG file of FlightPack-D2-OnePlate (Shawn 2026-11-22: "那要重新做切片文件吗 需要的话 切一盘petg的",
"只要elegoo的就行"). PETG because the wing plate root band, which caps lift-by-one-nacelle at SF about 1.7 in PLA, reaches about
2.1 in PETG (strength/README.md); HDT 69 C against PLA's 57-60 C.

The release pipeline is PLA-only by design (release_pipeline_v2.check_profile). This takes the pipeline's prepared Elegoo project
(run/Orange_Elegoo_editable.3mf: same meshes, placements, process, 100 % zig-zag, 4 walls, 0.2 mm), replaces every filament key with
the Orca system preset "Elegoo PETG @ECC" (resolved through its inherits chain in the Orca 2.4.2 profiles, Elegoo vendor first,
then OrcaFilamentLibrary), slices with the pipeline's Orca command, adds the Centauri Carbon preview block (rp.cc_preview) and
checks filament type, temperatures, bed, objects and preview. Geometry and fit numbers are unchanged (PRINT-FIT.md is PLA-only).

    python3 run_bounded_cad.py ... -- /tmp/microduck-cad-venv/bin/python scripts/make_elegoo_petg.py
writes ../release-FlightPack-D2-OnePlate-PETG/ (run/preparation.json copy, run/native/Orange_Elegoo/, run/delivery/,
run/delivery-index.json, STATUS.json copy) so that guide/print/make_delivery_folder.py --machines Elegoo can deliver it.
"""
import json, re, shutil, subprocess, sys, zipfile
from pathlib import Path

REL = Path(__file__).resolve().parents[1]
SIM = Path(__file__).resolve().parents[6]
PIPE = SIM / 'build-pack-20260913/redesign-20260913/printing/13-RELEASE-PIPELINE-20261009'
sys.path.insert(0, str(PIPE)); sys.path.insert(0, str(REL / 'scripts'))
import release_pipeline_v2 as rp  # noqa: E402
from object_extrusion import per_object  # noqa: E402

ORCA = Path('/Volumes/OrcaSlicer/OrcaSlicer.app/Contents/Resources/profiles')
PRESET = 'Elegoo PETG @ECC'
OLD = 'MicroDuck Generic PLA @Elegoo CC'
VER = 'FlightPack-D2-OnePlate-PETG'
OUT = REL.parent / f'release-{VER}'
META = {'name', 'type', 'from', 'inherits', 'include', 'instantiation', 'version', 'setting_id', 'filament_colour', 'description',
        'compatible_printers', 'compatible_printers_condition', 'compatible_prints', 'compatible_prints_condition'}


def index():
    idx = {}
    for root in (ORCA / 'Elegoo/filament', ORCA / 'OrcaFilamentLibrary/filament'):
        for p in sorted(root.rglob('*.json')):
            try: n = json.loads(p.read_text()).get('name')
            except Exception: continue
            idx.setdefault(n, p)   # Elegoo vendor file wins over the library copy of the same name
    return idx


def resolve(name, idx):
    x = json.loads(idx[name].read_text()); o = {}
    if x.get('inherits'): o.update(resolve(x['inherits'], idx))
    for n in x.get('include', []): o.update(resolve(n, idx))
    o.update(x); return o


def listify(v): return v if isinstance(v, list) else [v]


def main():
    assert __import__('os').environ.get('MICRODUCK_BOUNDED_CAD'), 'run through run_bounded_cad.py'
    idx = index(); new = resolve(PRESET, idx)
    assert new['filament_type'] in (['PETG'], 'PETG'), new['filament_type']
    old = json.loads((SIM / 'build-pack-20260913/redesign-20260913/printing-elegoo-20260929/filament.json').read_text())
    assert old['name'] == OLD
    prep = rp.read(REL / 'run/preparation.json')
    row = next(r for r in prep['rows'] if r['color'] == 'Orange' and r['machine'] == 'Elegoo')
    project = rp.bound(row['project'])
    with zipfile.ZipFile(project) as z: files = {n: z.read(n) for n in z.namelist()}
    cfg = json.loads(files['Metadata/project_settings.config'])
    assert cfg['filament_settings_id'] == [OLD] and cfg['printer_model'] == 'Elegoo Centauri Carbon', (cfg['filament_settings_id'], cfg['printer_model'])
    keys = (set(old) | set(new)) - META
    swapped, dropped = [], []
    for k in sorted(keys):
        if k in new:
            cfg[k] = listify(new[k]) if isinstance(cfg.get(k, []), list) else new[k]; swapped.append(k)
        elif k in cfg:
            cfg.pop(k); dropped.append(k)
    cfg.update(filament_settings_id=[PRESET], filament_type=['PETG'], filename_format=f'zhengxia_{VER}_Orange_Elegoo.gcode')
    if 'inherits_group' in cfg and len(cfg['inherits_group']) >= 2: cfg['inherits_group'][1] = PRESET
    if 'different_settings_to_system' in cfg and len(cfg['different_settings_to_system']) >= 2: cfg['different_settings_to_system'][1] = ''
    files['Metadata/project_settings.config'] = json.dumps(cfg, indent=2).encode()
    fil = dict(new); fil.update(type='filament', name=PRESET, **{'from': 'system'}, instantiation='true')
    fil.pop('inherits', None); fil.pop('include', None)
    nat = OUT / 'run/native/Orange_Elegoo'; nat.mkdir(parents=True, exist_ok=True)
    (nat / 'filament-petg.json').write_text(json.dumps(fil, indent=2))
    ed = nat / 'Orange_Elegoo_PETG_editable.3mf'
    with zipfile.ZipFile(ed, 'w', zipfile.ZIP_DEFLATED) as z:
        for n, b in files.items(): z.writestr(n, b)
    cmd = [rp.MACHINES['Elegoo']['exe'], '--allow-newer-file', '--arrange', '0', '--orient', '0', '--slice', '0',
           '--load-filaments', str(nat / 'filament-petg.json'), '--export-3mf', 'sliced.3mf', '--outputdir', str(nat), str(ed)]
    with (nat / 'cli.log').open('w') as f: r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, timeout=300)
    assert r.returncode == 0, f'native failure {r.returncode}: {nat / "cli.log"}'
    arc = nat / 'sliced.3mf'
    g, scfg, imgs = rp.native_payload(arc)
    hdr = lambda k: (m.group(1).decode() if (m := re.search(rb'\n; ' + k.encode() + rb' = ([^\n]*)\n', g)) else None)
    assert scfg['filament_type'] == ['PETG'] and hdr('filament_type') == 'PETG', (scfg['filament_type'], hdr('filament_type'))
    assert hdr('filament_settings_id') in (f'"{PRESET}"', PRESET), hdr('filament_settings_id')
    assert scfg['curr_bed_type'] == 'Textured PEI Plate' and scfg['printer_model'] == 'Elegoo Centauri Carbon'
    noz = {int(v) for v in scfg['nozzle_temperature'] + scfg['nozzle_temperature_initial_layer']}
    bed = {int(v) for v in scfg['textured_plate_temp'] + scfg['textured_plate_temp_initial_layer']}
    assert noz <= set(range(220, 271)) and bed <= set(range(60, 91)), ('PETG temperatures', noz, bed)
    assert scfg['sparse_infill_density'] == cfg['sparse_infill_density'] and scfg['wall_loops'] == cfg['wall_loops']
    with zipfile.ZipFile(arc) as z: gname = next(n for n in z.namelist() if n.endswith('.gcode'))
    tmp = nat / 'plate.gcode'; tmp.write_bytes(g)
    objs = per_object(tmp); assert len(objs) == 6 and all(v > 100 for v in objs.values()), objs
    first, _ = rp.first_layer(g, ed, 'Elegoo'); assert len(first) == 6, ('first-layer objects', len(first))
    # Orca's CLI stores no plate image; as release_pipeline_v2.package does, take the same-layout Bambu native image
    if 'Metadata/plate_1.png' not in imgs:
        peer = next(x for x in prep['rows'] if x['color'] == 'Orange' and x['machine'] == 'Bambu'); assert peer['placements'] == row['placements']
        pr = rp.read(REL / 'run/native/Orange_Bambu/result.json'); _, _, imgs = rp.native_payload(rp.bound(pr['archive']))
    payload = rp.cc_preview(g, imgs['Metadata/plate_1.png']); pv = rp.check_cc_preview(payload, g)
    secs = rp.time_seconds(g, 'Elegoo'); eta = f'{secs // 3600}h{secs % 3600 // 60:02d}m'
    grams = re.search(rb'filament used \[g\] = ([\d.]+)', g) or re.search(rb'total filament weight \[g\] : ([\d.]+)', g)
    errs = [l for l in (nat / 'cli.log').read_text().splitlines() if '[error]' in l.lower()]
    deliv = OUT / 'run/delivery'; deliv.mkdir(parents=True, exist_ok=True)
    for x in deliv.glob('*.gcode'): x.unlink()
    dest = deliv / f'zhengxia_{VER}_Orange_Elegoo-Centauri-Carbon_{eta}.gcode'; dest.write_bytes(payload)
    shutil.copyfile(REL / 'run/preparation.json', OUT / 'run/preparation.json')
    shutil.copyfile(REL / 'STATUS.json', OUT / 'STATUS.json')
    rp.write(OUT / 'run/delivery-index.json', dict(version=VER, status='RELEASED', distinctPartTypes=6, printedQuantity=6,
             files=[dict(color='Orange', machine='Elegoo Centauri Carbon', path=str(dest), filename=dest.name, estimatedSeconds=secs,
                         estimatedTime=eta, sha256=rp.digest(payload), plate='Textured PEI Plate')],
             source=rp.ref(project), note='PETG copy of FlightPack-D2-OnePlate Elegoo: filament preset swapped only'))
    res = dict(passed=True, preset=PRESET, swappedKeys=len(swapped), droppedKeys=dropped, nozzleC=sorted(noz), bedC=sorted(bed),
               fan=[hdr('fan_max_speed'), hdr('fan_min_speed')], maxVolumetric=hdr('filament_max_volumetric_speed'),
               infill=scfg['sparse_infill_density'], walls=scfg['wall_loops'], objectsMmFilament=objs, preview=pv, estimatedTime=eta,
               grams=float(grams.group(1)) if grams else None, cliErrorLines=errs, delivered=rp.ref(dest), command=cmd)
    rp.write(nat / 'result.json', res); print(json.dumps(res, indent=1))


if __name__ == '__main__':
    main()
