"""Put the battery backpack V2 rev M4 and the screwed bench box into guide/print/world for build_guide_data.py and the
print gate (guide chapter 12; M4 = M3 + Pololu 2813 + XIAO cutoff, 2026-11-21).

- bv2_*.stl: the M4 frame (same as M3), cap and button retainer (the 5 mm-switch one; the 4.3 mm retainer and plunger
  are spares, checked in checks.py, not drawn) and every bought part of the backpack, copied unchanged from build/
  (guide frame = backpack frame: front face x -45 on the four OpenRB pack posts, screwed straight on; no Dual Lock
  plate, CURRENT-STATE backpack_swap_plugs 2026-11-10 "现在没装背板，是直接battery pack装在openRB盒子上的"). The Swann
  rocker and the bare balance plug of M3 are gone: bv2_tap.stl is the battery's balance plug pushed onto the 3-pin header.
- Rev M has no dock: the dock base, leaves and jack (print/battery-dock-20261120/, deferred) are not drawn. Any bv2_* or
  dock_* file in world/ that this script does not write is stale and is removed, because the gate globs both prefixes.
- rear_frame.stl, rear_lid.stl, xl4015_left.stl, xl4015_right.stl, pd5991.stl: the bench box back in its screwed pose,
  copied unchanged from ../back-plate/layout-F/ (the Dual Lock plate is not fitted, so the box screws onto the posts as
  before 2026-10-31).
Writes world-sources.json here with the sha256 of every source and output.
    ~/.venvs/microduck-cad/bin/python to_guide_world.py"""
import hashlib, json
from pathlib import Path
import trimesh

HERE = Path(__file__).resolve().parent
PRINT = HERE.parent
WORLD = PRINT / 'world'
B = HERE / 'build'
LF = PRINT / 'back-plate' / 'layout-F'
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()

COPY = {
    'bv2_frame.stl': [B / 'battery_v2_frame-world.stl'],
    'bv2_cap.stl': [B / 'battery_v2_cap-world.stl'],
    'bv2_battery.stl': [B / 'parts/battery_2S_3000-world.stl'],
    'bv2_foam.stl': [B / 'parts/battery_foam_pad-world.stl'],
    'bv2_dfr1202.stl': [B / 'parts/DFR1202-world.stl'],
    'bv2_dfr_tape.stl': [B / 'parts/DFR1202_tape-world.stl'],
    'bv2_dfr_leads.stl': [B / 'parts/DFR1202_solder_joints-world.stl', B / 'parts/DFR1202_leads-world.stl'],
    'bv2_pololu.stl': [B / 'parts/Pololu_2813-world.stl'],
    'bv2_pololu_tape.stl': [B / 'parts/Pololu_2813_tape-world.stl'],
    'bv2_xiao.stl': [B / 'parts/XIAO_SAMD21-world.stl'],
    'bv2_xiao_tape.stl': [B / 'parts/XIAO_SAMD21_tape-world.stl'],
    'bv2_button.stl': [B / 'parts/push_button-world.stl'],
    'bv2_btn_retainer.stl': [B / 'battery_v2_btn_retainer-world.stl'],
    'bv2_plug1.stl': [B / 'parts/plug_1-world.stl'],
    'bv2_plug2.stl': [B / 'parts/plug_2-world.stl'],
    'bv2_tap.stl': [B / 'parts/balance_tap-world.stl'],
    'bv2_dc5.stl': [B / 'parts/DC5_5_plug-world.stl'],
    'rear_frame.stl': [LF / 'rear_frame-world.stl'],
    'rear_lid.stl': [LF / 'rear_lid-world.stl'],
    'xl4015_left.stl': [LF / 'xl4015_top_7V-world.stl'],
    'xl4015_right.stl': [LF / 'xl4015_mid_5V-world.stl'],
    'pd5991.stl': [LF / 'pd5991_F-world.stl'],
}


def main():
    out = {'files': {}, 'removedStale': []}
    for name, srcs in COPY.items():
        ms = [trimesh.load(src, force='mesh', process=False) for src in srcs]
        m = ms[0] if len(ms) == 1 else trimesh.util.concatenate(ms)
        m.export(WORLD / name)
        out['files'][name] = {'source': [str(src.relative_to(PRINT)) for src in srcs], 'sourceSha256': [sha(src) for src in srcs],
                              'sha256': sha(WORLD / name)}
    for p in sorted(list(WORLD.glob('bv2_*.stl')) + list(WORLD.glob('dock_*.stl'))):
        if p.name not in COPY:
            p.unlink(); out['removedStale'].append(p.name)
    (HERE / 'world-sources.json').write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps({k: v['sha256'][:12] for k, v in out['files'].items()}, indent=1), out['removedStale'])


if __name__ == '__main__':
    main()
