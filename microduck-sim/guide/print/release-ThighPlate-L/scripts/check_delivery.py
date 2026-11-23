"""Read back the ThighPlate-L Downloads folder: Elegoo header/thumbnail placement, 3mf thumbnails, filament, object footprint,
print time, grams and the absence of sparse infill.   ~/.venvs/microduck-cad/bin/python scripts/check_delivery.py"""
import json, re, zipfile
from pathlib import Path

OUT = Path.home() / 'Downloads/zhengxia_MicroDuck_ThighPlate-L'
for p in sorted(OUT.rglob('*')):
    if p.is_file(): print('file', p.relative_to(OUT), p.stat().st_size)


def gstats(g):
    feats = sorted(set(re.findall(r'^; FEATURE: (.+)$|^;TYPE:(.+)$', g, re.M)))
    feats = sorted({a or b for a, b in feats})
    zs = [float(z) for z in re.findall(r'^G1 Z([\d.]+)', g, re.M)]
    return feats, (max(zs) if zs else None)


for gpath in OUT.glob('Elegoo/*.gcode'):
    lines = gpath.read_text(errors='replace').splitlines()
    print('ELEGOO', gpath.name)
    print('  slicer in first 30 lines:', [l for l in lines[:30] if 'OrcaSlicer' in l or 'ElegooSlicer' in l][:1])
    he = next(i for i, l in enumerate(lines) if l.startswith('; HEADER_BLOCK_END'))
    tb = next(i for i, l in enumerate(lines) if 'THUMBNAIL_BLOCK_START' in l)
    fg = next(i for i, l in enumerate(lines) if re.match(r'^[GM]\d', l))
    print(f'  HEADER_BLOCK_END line {he + 1}, THUMBNAIL_BLOCK_START line {tb + 1}, first G/M line {fg + 1}: ok={he < tb < fg}')
    print('  thumbnail sizes:', re.findall(r'; thumbnail(?:_\w+)? begin (\d+x\d+)', '\n'.join(lines))[:4])
    g = '\n'.join(lines)
    for k in ('estimated printing time \\(normal mode\\)', 'total filament used \\[g\\]', 'filament used \\[g\\]', 'filament_type', 'sparse_infill_density', 'top_shell_layers', 'bottom_shell_layers', 'layer_height'):
        m = re.search(rf'^; {k} = (.+)$', g, re.M)
        if m: print(f'  {k.replace(chr(92), "")} = {m.group(1)}')
    feats, zmax = gstats(g); print('  features:', feats, 'max Z', zmax)
    print('  objects:', re.findall(r'EXCLUDE_OBJECT_DEFINE NAME=(\S+).*?POLYGON', g)[:3] or re.findall(r'EXCLUDE_OBJECT_DEFINE (.+)', g)[:3])

for a in sorted(OUT.glob('*/*.gcode.3mf')):
    print('3MF', a.relative_to(OUT))
    with zipfile.ZipFile(a) as z:
        names = z.namelist()
        pngs = [(n, len(z.read(n))) for n in names if re.search(r'Metadata/plate_\d+\.png$', n)]
        print('  plate thumbnails:', pngs)
        pj = json.loads(z.read('Metadata/plate_1.json'))
        objs = pj.get('bbox_objects', [])
        print('  objects:', [(o['name'], round(o['bbox'][2] - o['bbox'][0], 2), round(o['bbox'][3] - o['bbox'][1], 2)) for o in objs])
        cfg = json.loads(z.read('Metadata/project_settings.config'))
        print('  filament_type', cfg.get('filament_type'), 'printer', cfg.get('printer_model'), 'bed', cfg.get('curr_bed_type'),
              'infill', cfg.get('sparse_infill_density'), 'layer', cfg.get('layer_height'), 'top/bottom', cfg.get('top_shell_layers'), cfg.get('bottom_shell_layers'))
        g = z.read([n for n in names if n.endswith('.gcode')][0]).decode(errors='replace')
        for k in ('model printing time', 'total estimated time', 'total filament weight \\[g\\]'):
            m = re.search(rf'; {k}[^:\n]*: ?([^;\n]+)', g)
            if m: print(f'  {k.replace(chr(92), "")}: {m.group(1).strip()}')
        feats, zmax = gstats(g); print('  features:', feats, 'max Z', zmax)
