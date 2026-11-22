"""Copy the printed parts that V1.45 retires (the same as V1.43 and V1.44) into ../retired/, byte for byte as they were released, for the parts sheet:
the battery backpack now on the robot (V1.40 frame, V1.41 cap and hatch) and the V1.35 A7Z saddle body. Each is the guide-world
file named in its release manifest; when that file has changed since, the released bytes are read from git history and must
match the manifest sha256.

    ~/.venvs/microduck-cad/bin/python scripts/fetch_retired.py
"""
import hashlib, json, subprocess
from pathlib import Path

REL = Path(__file__).resolve().parents[1]; PRINT = REL.parent
REPO = Path(subprocess.run(['git', '-C', str(PRINT), 'rev-parse', '--show-toplevel'], capture_output=True, text=True, check=True).stdout.strip())
WANT = (('release-V1.40/manifest-V1.40.json', 'battery_backpack_frame', 'battery_backpack_frame-V1.40.stl'),
        ('release-V1.41/manifest-V1.41.json', 'battery_backpack_cap', 'battery_backpack_cap-V1.41.stl'),
        ('release-V1.41/manifest-V1.41.json', 'battery_hatch', 'battery_hatch-V1.41.stl'),
        ('release-V1.35/manifest-V1.35.json', 'saddle_body', 'saddle_body-V1.35.stl'))
sha = lambda b: hashlib.sha256(b).hexdigest()
SIM = PRINT.parents[1]
# copies of released guide-world files kept elsewhere (the guide world itself is not in git)
COPIES = [SIM / 'extensions/flight-20261110/cad/build-access/saddle_body.stl',
          SIM / 'extensions/flight-20261110/cad/build-access/battery_backpack_frame.stl']
# the V1.40 frame's released world bytes are gone (guide world moved 8.7 mm in x since, not in git); its release source
# build/battery_backpack_frame-world.stl (named by the V1.40 manifest poseCheck, same volume 15348.7 mm3) stands in, picture only
STAND_IN = {'battery_backpack_frame': PRINT / 'battery-quickswap-20261101/build/battery_backpack_frame-world.stl'}


def released_bytes(path: Path, want: str, key: str):
    for p in [path] + COPIES:
        if p.is_file() and sha(p.read_bytes()) == want:
            return p.read_bytes(), str(p)
    relp = path.resolve().relative_to(REPO).as_posix()
    revs = subprocess.run(['git', '-C', str(REPO), 'log', '--format=%H', '--', relp], capture_output=True, text=True, check=True).stdout.split()
    for rev in revs:
        b = subprocess.run(['git', '-C', str(REPO), 'show', f'{rev}:{relp}'], capture_output=True).stdout
        if b and sha(b) == want:
            return b, f'git {rev[:10]}:{relp}'
    if key in STAND_IN:
        return STAND_IN[key].read_bytes(), f'stand-in {STAND_IN[key]} (released bytes {want[:12]} not kept; same part, picture only)'
    raise SystemExit(f'released bytes of {relp} ({want[:12]}) not found')


out = REL / 'retired'; out.mkdir(exist_ok=True); rec = {}
for man, key, name in WANT:
    row = next(r for r in json.loads((PRINT / man).read_text())['parts'] if r['key'] == key)
    b, src = released_bytes(Path(row['path']), row['sha256'], key); (out / name).write_bytes(b)
    rec[name] = dict(release=man, key=key, color=row['color'], releasedSha256=row['sha256'], sha256=sha(b), source=src)
(out / 'retired-sources.json').write_text(json.dumps(rec, indent=1) + '\n')
print(json.dumps(rec, indent=1))
