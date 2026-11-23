#!/usr/bin/env python3
"""Write the print delivery folder for a released MicroDuck print version (Shawn 2026-10-14: no zip, one folder per printer,
one preview picture per plate).

    /tmp/microduck-cad-venv/bin/python guide/print/make_delivery_folder.py guide/print/release-V1.13

Creates ~/Downloads/zhengxia_MicroDuck_<version>/ (or <--out-root>/zhengxia_MicroDuck_<version>/) with
  X1C-TexturedPEI/  the Bambu X1C .gcode.3mf files sliced for the Textured PEI Plate (the pipeline's run/delivery files,
                    renamed ..._Bambu-X1C-TexturedPEI_... so they stay distinct on the SD card) and their plate thumbnails
  X1C-CoolPlate/    the Bambu X1C .gcode.3mf files sliced for the Cool Plate (make_x1c_coolplate.py, passing
                    run-x1c-cool/<Colour>/result.json) and their plate thumbnails
                    The club X1C's bed plate changes (Textured PEI 11-01, Cool Plate 11-12), so every delivery carries both
                    (Shawn 2026-11-23: "切片为什么不出X1C的PEI垫子的"). The bed type is read from inside each file; a missing
                    or mismatched variant fails the delivery (exit 2) and names it.
  Elegoo/   the Elegoo Centauri Carbon .gcode   (copy this folder onto the Centauri SD card)
  H2S/      the club Bambu H2S .gcode.3mf files and their plate thumbnails, from <release>/delivery-h2s/ (make_h2s.py; one per
            colour by default since Shawn 2026-11-01: "以后默认也切一个H2S好了"); each needs a passing run-h2s/<Colour>/result.json
  <Colour>-plate.png  one picture per plate: a top view of the 256 mm bed with every part's footprint, the bed centre,
                      the excluded corners and the measured centre offset (Shawn 2026-10-15), the thumbnail embedded in
                      each machine file (X1C and Elegoo), and every part rendered on its own, in the pose it prints in
                      on the bed (Shawn 2026-10-20: cards drawn in the model frame did not match the Elegoo file).
Nothing else goes in the folder (Shawn 2026-10-20: no HTML in it).
--machines H2S (or another subset) delivers only those machines' folders: V1.44's backpack pilots are sized for the H2S, so
its folder is H2S/<file>.gcode.3mf plus <Colour>-plate.png whose header names the H2S file, with the H2S bed and thumbnail.
Every machine file is copied from run/delivery-index.json and checked byte for byte against its recorded sha256, and each
part's footprint centre in the picture is checked against the object boxes written in both machine files.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import io
import json
import re
import shutil
import sys
import tempfile
import zipfile
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parent / 'content'))
from render import render  # noqa: E402
sys.path.insert(0, str(HERE))
import make_parts_sheet as sheet  # noqa: E402  (part names, colours)

FOLDERS = {'Bambu X1 Carbon': 'X1C', 'Elegoo Centauri Carbon': 'Elegoo'}
H2S_MACHINE = 'Bambu H2S'   # make_h2s.py files; in the plate picture only when the delivery is a machine subset (--machines)
MACHINE_SETS = ('X1C', 'Elegoo', 'H2S')
PEI, COOL = 'Textured PEI Plate', 'Cool Plate'
X1C_FOLDERS = {PEI: 'X1C-TexturedPEI', COOL: 'X1C-CoolPlate'}


def bed_type(path: Path) -> str:
    """The plate a Bambu .gcode.3mf was sliced for, read from the file itself (what the printer compares with its bed)."""
    with zipfile.ZipFile(path) as z:
        cfg = json.loads(z.read('Metadata/project_settings.config'))
        g = z.read('Metadata/plate_1.gcode')
    m = re.search(rb'^; curr_bed_type = (.+)$', g, re.M)
    header = m.group(1).decode().strip() if m else None
    assert header in (None, cfg['curr_bed_type']), (path, cfg['curr_bed_type'], header)
    return cfg['curr_bed_type']


def x1c_variants(rel: Path, index: dict) -> tuple[list[dict], list[tuple[Path, str]]]:
    """Both X1C plate variants of every colour, or exit 2 naming each missing one. Paths are taken inside <rel>, so a copy of
    a release is checked on its own files. Returns the machine files (folder set) and the thumbnails to copy (src, folder)."""
    files, pngs, missing = [], [], []
    for f in [f for f in index['files'] if f['machine'] == 'Bambu X1 Carbon']:
        colour = f['color']
        src = rel / 'run' / 'delivery' / f['filename']
        if not src.is_file() or sha(src) != f['sha256']:
            missing.append(f'{colour} X1C Textured PEI: {src} missing or not the released bytes (release_pipeline_v2.py package)')
        elif bed_type(src) != PEI:
            missing.append(f'{colour} X1C Textured PEI: {src} is sliced for {bed_type(src)!r}')
        else:
            name = f['filename'].replace('_Bambu-X1C_', '_Bambu-X1C-TexturedPEI_')
            files.append(dict(f, path=str(src), filename=name, folder=X1C_FOLDERS[PEI], bed=PEI))
            pngs.append((src, f'{colour}_X1C_TexturedPEI_plate.png'))
        res_p = rel / 'run-x1c-cool' / colour / 'result.json'
        res = json.loads(res_p.read_text()) if res_p.is_file() else {}
        cool = rel / 'delivery-x1c-cool' / Path(res.get('delivered', {}).get('path', 'none')).name
        if not (res.get('passed') is True and cool.is_file() and sha(cool) == res['delivered']['sha256']):
            missing.append(f'{colour} X1C Cool Plate: no passing {res_p} with its file in {rel / "delivery-x1c-cool"} '
                           f'(run {HERE / "make_x1c_coolplate.py"} {rel} {colour} under run_bounded_cad.py)')
        elif bed_type(cool) != COOL:
            missing.append(f'{colour} X1C Cool Plate: {cool} is sliced for {bed_type(cool)!r}')
        else:
            files.append(dict(color=colour, machine='Bambu X1 Carbon', path=str(cool), filename=cool.name,
                              sha256=res['delivered']['sha256'], folder=X1C_FOLDERS[COOL], bed=COOL))
            pngs.append((cool, f'{colour}_X1C_CoolPlate_plate.png'))
    if not files and not missing:
        missing.append('the release has no X1C file at all')
    if missing:
        print('DELIVERY FAILED, missing X1C variant(s):\n  ' + '\n  '.join(missing), file=sys.stderr)
        sys.exit(2)
    return files, pngs


def sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def font(size: int):
    for f in ('/System/Library/Fonts/Supplemental/Arial Bold.ttf', '/System/Library/Fonts/Helvetica.ttc', '/Library/Fonts/Arial.ttf'):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


def part_image(path: Path, colour: str, size=(420, 330), T=None) -> Image.Image:
    m = trimesh.load(path, force='mesh', process=False)
    if T is not None:   # the print pose on the bed (print z up)
        m.apply_transform(np.asarray(T, dtype=float))
    v = np.asarray(m.vertices, dtype=np.float64)
    c = (v.min(0) + v.max(0)) / 2
    r = float(np.linalg.norm(v.max(0) - v.min(0))) / 2
    d = np.array([1.0, -1.25, 0.9]); d /= np.linalg.norm(d)
    pos = c + d * r / np.tan(np.radians(15)) * 1.1
    shade = {'White': (205, 203, 196)}.get(colour, sheet.RGB[colour])   # pure white vanishes on the light background
    scene = {'p': {'v': v, 'f': np.asarray(m.faces), 'color': shade, 'module': 'p'}}
    with tempfile.TemporaryDirectory() as tmp:
        out = render(scene, [(pos.tolist(), c.tolist(), (0, 0, 1))], str(Path(tmp) / 'x.png'), size=size)[0]
        return Image.open(out).convert('RGB')


BED_MM = 256.0
EXCLUDED = {'X1C': (0, 0, 18, 28), 'Elegoo': (246, 0, 256, 20)}   # release_pipeline_v2.first_layer exclusion boxes (x0, y0, x1, y1)


def bed_map(prep: dict, colour: str, size: int = 470, bed: tuple = (BED_MM, BED_MM), shift: tuple = (0.0, 0.0),
            excluded: dict = EXCLUDED, title: str = 'Bed 256 x 256 mm') -> tuple[Image.Image, list[float]]:
    """Top-down view of the bed as the slicer shows it (front edge at the bottom): grid every 32 mm, the bed centre cross,
    the printers' excluded corners and every part's footprint at its plate position. Default: the 256 x 256 mm bed of the
    X1C and the Centauri Carbon; an H2S-only delivery passes the 340 x 320 bed and make_h2s.py's plate shift. Returns the
    image and the model footprint centre offset from the bed centre in mm."""
    row = next(r for r in prep['rows'] if r['color'] == colour and r['machine'] == 'Bambu')
    parts = {p['key']: p for p in prep['parts']}
    W, H = map(float, bed); sh = np.array(shift, float)
    m = 34; s = (size - 2 * m) / max(W, H)
    px = lambda x, y: (m + x * s, m + (H - y) * s)
    img = Image.new('RGB', (size, round(2 * m + H * s)), (255, 255, 255)); d = ImageDraw.Draw(img)
    d.rectangle((*px(0, H), *px(W, 0)), fill=(236, 236, 232), outline=(120, 120, 124), width=2)
    for g in range(32, int(max(W, H)), 32):
        if g < W: d.line((*px(g, 0), *px(g, H)), fill=(220, 220, 214))
        if g < H: d.line((*px(0, g), *px(W, g)), fill=(220, 220, 214))
    for name, (x0, y0, x1, y1) in excluded.items():
        d.rectangle((*px(x0, y1), *px(x1, y0)), fill=(242, 205, 205)); d.text((px(x0, y1)[0] + (2 if x0 < W / 2 else -44), px(x0, y1)[1] - 16), name, fill=(170, 60, 60), font=font(12))
    shade = {'White': (190, 188, 180)}.get(colour, sheet.RGB[colour])
    for pl in row['placements']:
        p = parts[pl['key']]; T = np.array(p['sourceToPrint'], float); T[2, 3] += p['dropToBedMm']
        mesh = trimesh.load(p['source']['path'], force='mesh', process=False); mesh.apply_transform(T)
        tri = mesh.triangles[:, :, :2] + np.array(pl['translation'][:2]) + sh
        for t in tri:
            d.polygon([px(*v) for v in t], fill=shade)
    b = [np.array(x) for x in row['modelBounds']]
    lo = np.min([x[0][:2] for x in b], axis=0) + sh; hi = np.max([x[1][:2] for x in b], axis=0) + sh
    off = ((lo + hi) / 2 - np.array([W, H]) / 2).round(1) + 0.0   # no "-0.0"
    d.rectangle((*px(lo[0], hi[1]), *px(hi[0], lo[1])), outline=(60, 110, 200), width=1)
    c = px(W / 2, H / 2); fc = px(*((lo + hi) / 2))
    d.line((c[0] - 12, c[1], c[0] + 12, c[1]), fill=(29, 29, 31), width=2); d.line((c[0], c[1] - 12, c[0], c[1] + 12), fill=(29, 29, 31), width=2)
    d.ellipse((fc[0] - 5, fc[1] - 5, fc[0] + 5, fc[1] + 5), outline=(60, 110, 200), width=2)
    d.text((m, 8), f'{title}, top view, front edge at the bottom', fill=(93, 93, 99), font=font(15))
    d.text((m, img.size[1] - m + 8), 'front', fill=(93, 93, 99), font=font(14))
    return img, off.tolist()


def elegoo_thumbnail(gcode: Path) -> Image.Image:
    """The largest PNG thumbnail embedded in an Orca/Elegoo .gcode (the picture the printer shows for the file)."""
    best = None; lines = gcode.read_text(errors='replace').splitlines()[:4000]
    for i, l in enumerate(lines):
        if l.startswith('; thumbnail') and ' begin ' in l:
            w = int(l.split(' begin ')[1].split('x')[0]); j = i + 1; b = []
            while ' end' not in lines[j]:
                b.append(lines[j][2:].strip()); j += 1
            if best is None or w > best[0]:
                best = (w, base64.b64decode(''.join(b)))
    assert best, f'{gcode}: no embedded thumbnail'
    return Image.open(io.BytesIO(best[1]))


def file_objects(files: list[dict]) -> dict:
    """Per machine folder (both X1C plate variants are checked), object name -> where the machine file itself puts it: Bambu
    Metadata/plate_1.json bbox_objects (the first-layer box, brim included) as (xmin, ymin, xmax, ymax), Elegoo
    EXCLUDE_OBJECT_DEFINE CENTER as (x, y)."""
    out = {}
    for f in files:
        path = Path(f['path'])
        if f['machine'] == 'Bambu X1 Carbon':
            with zipfile.ZipFile(path) as z:
                objs = json.loads(z.read('Metadata/plate_1.json'))['bbox_objects']
            out[f.get('folder', 'X1C')] = {o['name']: tuple(o['bbox']) for o in objs}
        elif f['machine'] == H2S_MACHINE:   # back to the 256 mm plate frame of the Bambu row: minus make_h2s.py's shift
            with zipfile.ZipFile(path) as z:
                objs = json.loads(z.read('Metadata/plate_1.json'))['bbox_objects']
            sx, sy = f['shiftMm']
            out['H2S'] = {o['name']: (o['bbox'][0] - sx, o['bbox'][1] - sy, o['bbox'][2] - sx, o['bbox'][3] - sy) for o in objs}
        else:
            c = {}
            for l in path.read_text(errors='replace').splitlines():
                if l.startswith('EXCLUDE_OBJECT_DEFINE'):
                    name = l.split('NAME=')[1].split()[0]; x, y = l.split('CENTER=')[1].split()[0].split(',')
                    c[name.split('_id_')[0]] = (float(x), float(y))
            out['Elegoo'] = c
    return out


def check_footprints(prep: dict, colour: str, files: list[dict]) -> None:
    """Every part drawn on the bed map (Bambu row placement) sits where both machine files put it. Elegoo gives the
    object centre (within 1 mm). The X1C box covers only the first layer plus brim, which on a part that touches the bed
    at one end is far from the part's centre (V1.27 lower-leg link: 14 mm), so it must lie inside the part's drawn
    outline grown by its brim reach plus 1 mm."""
    row = next(r for r in prep['rows'] if r['color'] == colour and r['machine'] == 'Bambu')
    parts = {p['key']: p for p in prep['parts']}
    drawn, reach = {}, {}
    for pl, b in zip(row['placements'], row['modelBounds']):
        name = f'{pl["key"]}_{pl.get("copy", 1)}'; drawn[name] = np.array(b)[:, :2]
        o = parts[pl['key']].get('objectSettings') or {}
        reach[name] = (0.0 if o.get('brim_type', 'no_brim') == 'no_brim' else float(o.get('brim_width', 4)) + float(o.get('brim_object_gap', 0.1))) + 1.0
    for machine, objs in file_objects(files).items():
        assert set(objs) == set(drawn), (machine, sorted(objs), sorted(drawn))
        for name, v in objs.items():
            lo, hi = drawn[name]
            if machine == 'Elegoo':
                assert np.hypot(*(np.array(v) - (lo + hi) / 2)) <= 1.0, (machine, name, v, ((lo + hi) / 2).tolist())
            else:
                r = reach[name]
                assert lo[0] - r <= v[0] and lo[1] - r <= v[1] and v[2] <= hi[0] + r and v[3] <= hi[1] + r, (machine, name, v, lo.tolist(), hi.tolist(), r)


def plate_picture(version: str, colour: str, parts: list[dict], files: list[dict], thumbs: list, names: dict, prep: dict,
                  folder_of: dict = FOLDERS, bed_kw: dict | None = None) -> Image.Image:
    W, pad, cw, ch = 1500, 24, 460, 380
    cols = 3
    rows = (len(parts) + cols - 1) // cols
    top = 600
    H = top + rows * (ch + pad) + pad
    img = Image.new('RGB', (W, H), (247, 246, 242)); d = ImageDraw.Draw(img)
    d.text((pad, pad), f'MicroDuck {version} · {colour} plate · {(n := sum(p["quantity"] for p in parts))} part{"s" if n != 1 else ""}', fill=(29, 29, 31), font=font(40))
    y = pad + 58
    for f in files:
        d.text((pad, y), f'{f.get("folder") or folder_of[f["machine"]]}/  {f["filename"]}', fill=(93, 93, 99), font=font(22)); y += 32
    d.text((pad, y + 8), 'Load this colour, print one file on one printer. Right: the parts on the bed. Below: each part.', fill=(93, 93, 99), font=font(22))
    bm, off = bed_map(prep, colour, **(bed_kw or {}))
    img.paste(bm, (W - pad - bm.size[0], pad))
    ok = max(abs(v) for v in off) <= 1.0
    d.text((pad, y + 48), f'Centre of the parts vs bed centre: x {off[0]:+.1f} mm, y {off[1]:+.1f} mm' + ('  (centred)' if ok else '  (NOT CENTRED)'),
           fill=(40, 120, 60) if ok else (190, 40, 40), font=font(24))
    x = pad
    for label, thumb in thumbs:
        th = thumb.convert('RGBA'); th = th.resize((260, round(260 * th.size[1] / th.size[0])), Image.LANCZOS)
        bg = Image.new('RGBA', th.size, (255, 255, 255, 255)); bg.alpha_composite(th)
        img.paste(bg.convert('RGB'), (x, top - pad - 30 - th.size[1]))
        d.text((x, top - pad - 26), label, fill=(93, 93, 99), font=font(18)); x += 260 + pad
    for i, p in enumerate(parts):
        x0 = pad + (i % cols) * (cw + pad); y0 = top + (i // cols) * (ch + pad)
        d.rounded_rectangle((x0, y0, x0 + cw, y0 + ch), 14, fill=(255, 255, 255), outline=(227, 225, 218), width=2)
        T = np.array(p['sourceToPrint'], float)
        pi = part_image(Path(p['source']['path']), colour, size=(cw - 20, ch - 70), T=T); img.paste(pi, (x0 + 10, y0 + 10))
        label = names.get(p['key'], p['key']) + (f'  × {p["quantity"]}' if p['quantity'] > 1 else '') + ', as on the bed'
        d.text((x0 + 16, y0 + ch - 50), label, fill=(29, 29, 31), font=font(23))
    return img


def main() -> None:
    ap = argparse.ArgumentParser(); ap.add_argument('release', type=Path)
    ap.add_argument('--out-root', type=Path, default=Path.home() / 'Downloads')
    ap.add_argument('--machines', default=','.join(MACHINE_SETS),
                    help='comma list of X1C, Elegoo, H2S to deliver (default all three). A subset writes only those folders; '
                         'with H2S in a subset its file is named in the plate picture header, its thumbnail and footprints are '
                         'shown and checked there, and no separate H2S thumbnail is copied (V1.44: H2S only, the backpack pilots '
                         'are sized for the H2S)')
    ap.add_argument('--x1c-both-plates', action='store_true',
                    help='no effect: both X1C plate variants (X1C-TexturedPEI/ and X1C-CoolPlate/) are always delivered since '
                         '2026-11-23; kept so older release scripts still run')
    a = ap.parse_args()
    sel = set(a.machines.split(',')); assert sel and sel <= set(MACHINE_SETS), a.machines
    full = sel == set(MACHINE_SETS)
    rel = a.release.resolve(); run = rel / 'run'
    index = json.loads((run / 'delivery-index.json').read_text())
    assert index['status'] == 'RELEASED', index['status']
    prep = json.loads((run / 'preparation.json').read_text())
    version = index['version']
    # X1C: both plate variants, checked before anything is written (exit 2 names a missing one); Elegoo: the pipeline file.
    x1c_files, x1c_pngs = x1c_variants(rel, index) if 'X1C' in sel else ([], [])
    other = [dict(f, path=str(run / 'delivery' / f['filename']), folder=FOLDERS[f['machine']])
             for f in index['files'] if f['machine'] != 'Bambu X1 Carbon' and FOLDERS[f['machine']] in sel]
    index['files'] = x1c_files + other
    out = a.out_root / f'zhengxia_MicroDuck_{version}'
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)   # an H2S-only delivery writes the plate picture before any machine subfolder
    names =sheet.INCREMENTAL_NAMES_BY_VERSION.get(version, {})
    written = []
    folder_of = dict(FOLDERS, **{H2S_MACHINE: 'H2S'})
    for src, png in x1c_pngs:   # each X1C variant's own embedded plate thumbnail beside it
        dst = out / X1C_FOLDERS[bed_type(src)] / png; dst.parent.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(src) as z:
            dst.write_bytes(z.read('Metadata/plate_1.png'))
        written.append(str(dst))
    h2s_files = []   # passing make_h2s.py files of this release
    if 'H2S' in sel and (rel / 'delivery-h2s').is_dir():
        for src in sorted((rel / 'delivery-h2s').glob('*.gcode.3mf')):
            colour = src.name.split('_')[2]
            res = json.loads((rel / 'run-h2s' / colour / 'result.json').read_text())
            assert res.get('passed') is True and res['delivered']['sha256'] == sha(src), src
            h2s_files.append(dict(machine=H2S_MACHINE, color=colour, path=str(src), filename=src.name, sha256=sha(src), shiftMm=res['shiftMm']))
    assert 'H2S' not in sel or h2s_files or full, 'H2S asked for but the release has no passing H2S file'
    for f in index['files']:
        src = Path(f['path']); assert sha(src) == f['sha256'], src
        dst = out / f['folder'] / f['filename']; dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dst); assert sha(dst) == f['sha256'], dst; written.append(str(dst))
        if f['machine'] == 'Bambu X1 Carbon':
            assert bed_type(dst) == f['bed'], (dst, f['bed'])
    pictured = index['files'] + ([] if full else h2s_files)   # the default picture names the X1C and Elegoo files, as before
    for colour in sorted({f['color'] for f in pictured}):
        files = [f for f in pictured if f['color'] == colour]
        thumbs = []
        for f in files:
            if f['machine'] in ('Bambu X1 Carbon', H2S_MACHINE):
                with zipfile.ZipFile(f['path']) as z:
                    thumbs.append((f'{f.get("folder") or folder_of[f["machine"]]} thumbnail', Image.open(io.BytesIO(z.read('Metadata/plate_1.png')))))
            else:
                thumbs.append(('Elegoo file thumbnail', elegoo_thumbnail(Path(f['path']))))
        check_footprints(prep, colour, files)
        parts = [p for p in prep['parts'] if p['color'] == colour]
        pic = out / f'{colour}-plate.png'
        only_h2s = {f['machine'] for f in files} == {H2S_MACHINE}
        bed_kw = dict(bed=(340.0, 320.0), shift=tuple(files[0]['shiftMm']), excluded={}, title='H2S bed 340 x 320 mm') if only_h2s else None
        plate_picture(version, colour, parts, files, thumbs, names, prep, folder_of, bed_kw).save(pic, optimize=True); written.append(str(pic))
    for src in sorted((rel / 'delivery-h2s').glob('*')) if 'H2S' in sel and (rel / 'delivery-h2s').is_dir() else []:
        if not full and not src.name.endswith('.gcode.3mf'):
            continue   # a subset delivery shows the H2S thumbnail in the plate picture instead
        if src.name.endswith('.gcode.3mf'):
            colour = src.name.split('_')[2]
            res = json.loads((rel / 'run-h2s' / colour / 'result.json').read_text())
            assert res.get('passed') is True and res['delivered']['sha256'] == sha(src), src
        dst = out / 'H2S' / src.name; dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dst); assert sha(dst) == sha(src), dst; written.append(str(dst))
    extra = sorted(str(x.relative_to(out)) for x in out.rglob('*') if x.is_file() and str(x) not in written)
    assert not extra, f'unexpected files in the delivery folder: {extra}'
    beds = {str(x.relative_to(out)): bed_type(x) for x in sorted(out.rglob('*.gcode.3mf'))}
    print(json.dumps({'out': str(out), 'files': written, 'bedTypeInsideEachFile': beds}, indent=1))


if __name__ == '__main__':
    main()
