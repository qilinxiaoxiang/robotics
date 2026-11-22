"""Filament extruded per object in a sliced plate, to confirm per-object infill (objectProcess) reached the G-code.
Bambu G-code brackets each object with '; start printing object, unique label id: N' / '; stop printing object'; OrcaSlicer
(Elegoo) with 'EXCLUDE_OBJECT_START NAME=<name>' / 'EXCLUDE_OBJECT_END'. Relative (M83) extrusion is summed per object.
Label ids map to object names through the model_settings identify_id (2000 + object id) in the prepared project.
    python3 scripts/object_extrusion.py <plate.gcode> [<prepared project .3mf>]   -> JSON {object: mm of filament}
"""
import json
import re
import sys
import zipfile
from collections import defaultdict
from pathlib import Path

START_B = re.compile(r'^; start printing object, unique label id: (\d+)')
STOP_B = re.compile(r'^; stop printing object')
START_O = re.compile(r'^EXCLUDE_OBJECT_START NAME=(\S+)')
STOP_O = re.compile(r'^EXCLUDE_OBJECT_END')
E = re.compile(r'^G[123]\b.*?\bE(-?[\d.]+)')


def names_from_project(p):
    import xml.etree.ElementTree as ET
    with zipfile.ZipFile(p) as z:
        cfg = ET.fromstring(z.read('Metadata/model_settings.config'))
    out = {}
    for obj in cfg.findall('object'):
        name = next(m.get('value') for m in obj.findall('metadata') if m.get('key') == 'name')
        out[str(2000 + int(obj.get('id')))] = name
    return out


def per_object(gcode, names=None):
    cur, tot = None, defaultdict(float)
    with open(gcode, errors='replace') as f:
        for line in f:
            if line.startswith(';') or line.startswith('E'):
                m = START_B.match(line) or START_O.match(line)
                if m:
                    cur = m.group(1); continue
                if STOP_B.match(line) or STOP_O.match(line):
                    cur = None; continue
            if cur is not None and line[:1] == 'G':
                m = E.match(line)
                if m and float(m.group(1)) > 0:
                    tot[cur] += float(m.group(1))
    names = names or {}
    return {names.get(k, k): round(v, 1) for k, v in sorted(tot.items())}


if __name__ == '__main__':
    names = names_from_project(sys.argv[2]) if len(sys.argv) > 2 else None
    print(json.dumps(per_object(sys.argv[1], names), indent=1))
