# A7Z roof saddle V4 (2026-11-21; V3 of D-028, V2 and V1.29 of D-022 superseded)

V4 (Shawn 2026-11-21 "你试一试呢" on `concept-plate-20261121/`): the V1.35 (V3) saddle, taped to the shell roofs by its curved,
tree-supported floor underside, kept falling off, fitted the shells poorly and printed an untidy arc at the wall feet. V4 adds a
printed roof plate (`roof_plate`, underside following the roof 0.2 above it, flat top z 43.6, printed upside down) held down by
the two existing roof screws, now M2 x 10 through it into the pilot already in the pack bar. The saddle floor is flat (z 44.1..45.7,
printed on the bed) and taped to the plate's flat top; two dia 4.8 floor pockets round the screw heads locate it. The walls no
longer drape down the roof shoulders. The floor is open under the CSI connector and the microSD notch is open at the bottom.
Every feature's reason: `features.json` (checked by `build_saddle.py`). Release: `../release-V1.42/` (one Orange plate with the
BatteryV2-M3 backpack frame and cap; the V1.35 lid is reused). Renders: `renders/saddle.png`.

## V3 (history)

The Radxa Cubie A7Z leaves the head (closed-head soak: 85 C in 5 min, both clusters at 416 MHz, resets) and sits in a
printed saddle on the torso roof over the V1.9 rear pack with the Radxa Heatsink 6530B on it. Board turned 180 deg from the
printed V1.29: USB-C ①② and micro HDMI through one window in the rear wall (plugged from behind), 40-pin header at the front
edge in an open strip (no lid over the Dupont housings; the front wall top is lowered to z 63 there so the head wires come over
it from the neck), AC019 antenna on the front wall inner face, +y wall bulge for the IPEX pigtail, microSD tweezer notch in
the -y wall (friction socket).
V3 (Shawn's review of the V2 files, same evening): the saddle floor itself carries the board: four floor bosses, four M2 x 6 up
from below on the bench into the 6530B's threaded bosses, so saddle + board + heatsink are one unit; the unit is fixed to the
shell roof with 3M 0.5 mm foam double-sided tape (the floor's 0.5 mm gap); the lid is a cover that touches nothing (no bars,
no pads; screw bosses 1 mm above the heatsink). The V2 tray and the lid-pressure clamp are gone. The approved design is
`DESIGN-CONTRACT.json`; `../design_contract.py` checks every build against it (the bounded runner runs it after each job).
Every number is in the `build_saddle.py` docstring; `renders/saddle.png` shows the result. Print material PLA (every MicroDuck
plate; interim colour orange while white is out). Concept and history: `flip-concept-20261025/`, `concept-v3-20261025/` (the section sketch Shawn saw), `../a7z-slice-20261022/`.
Release: `../release-V1.35/` (Orange plate, body + lid; `scripts/run_v135.sh`). Routes: `route_check_saddle.py --write`
(0 mid-route penetrations). Head sweep on the V3 outline: `head_sweep_v3.out` (box -45..-5, -36.4..36.4, 42..68.1).

## Files
- `build_saddle.py`: the V2 geometry (every number in its docstring); run under the bounded runner:
  `python3 build-pack-20260913/redesign-20260913/head-redesign-20261008/run_bounded_cad.py --seconds 500 --max-mib 2048 --report guide/print/a7z-saddle/build/bounded-report.json -- /tmp/microduck-cad-venv/bin/python guide/print/a7z-saddle/build_saddle.py`
  (about 8 s). Writes `build/saddle_body-world.stl`, `build/saddle_lid-world.stl`, the bought parts in the saddle pose
  (`build/<name>-world.stl`, remapped from `../a7z-head/a7z_parts/` through the board frame), `build/build.json`
  (parameters, part bounds, fit checks, screws, wall allowances) and `build/pins.json` (header pin tops for the routes).
- `to_guide_world.py`: copies the parts into `guide/print/world/` (`saddle_body.stl`, `saddle_lid.stl`, `sd_*.stl`), moves retired
  world files (V1.29 copper/fan, the V2 tray) into `build/retired-v129/` and records the sha256 in `guide-world.json`.
- `render_views.py` (`~/.venvs/microduck-dyn/bin/python`): `renders/saddle.png`, five views on the as-built model at HOME.
- `head_sweep.py` (microduck-dyn): neck/head joint sweep of the head meshes against the saddle outline; `head_sweep_final.out`
  is the run on the released outline (`-45 -34.4 42 -5 34.4 74`): HOME clearance 25.1 mm, 105 of the 633 trained-range poses
  that clear the existing parts hit the saddle (neck forward, head pitched up) — a software keep-out in walk_brain when fitted.
- `stl_clean.py`: makes the manifold3d exports trimesh-watertight (sliver triangles removed with the neighbour split at the
  T-vertex, pinch edges split at the vertex fans); `build_saddle.py` runs it on the two prints before export, the release
  pipeline's load_mesh needs it.
- `route_check_saddle.py`: the saddle-era cable routes in `guide/content/routes.json` (torso and head wires to the header
  pins, fan lead, camera USB, antenna pigtail) checked at 0.25 mm against the guide solids; `--write` regenerates the
  pin tails from `build/pins.json` (not idempotent on pi-lead's anchor; after a board move, shift the drop columns by hand).
- `balance/`: `make_manifest.py` (saddle manifest from the as-built mass manifest), `run_balance.sh` (walk x3, stand61,
  open-loop stand with `firmware/mac/brain_sim_check.py`), results `balance/saddle-*.json`.
- `build/wall_check.out`: `wall_check.py` on both prints. The lid passes. The body's only thin regions are the wall feet,
  wedges where the vertical outer face meets the shell's sloping roof seat; they are listed as `thinWallAllowances` in
  `build.json` for the release rows.

## Board position (V1.29, history; V2 numbers are in build_saddle.py: board rear edge x -41.7, header housings x -17.74..-12.66, pin 1 at +y)
Header edge x -42.8 (0.6 off the rear wall inner face), pin-1 end at -y, USB-C/HDMI edge x -12.8. Moved 0.3 mm forward
on 2026-10-22 after the route check: the AC019 strip on the rear wall ends at |y| 21 inside the Dupont housing span, so
its 1.13 mm pigtail runs between the wall and the housings (1.56 mm, 1.26 over the strip) to |y| 25.4 and on to the IPEX
socket. The floor passage (x -21..-5, |y| <= 16) runs out under the front wall as a 32 x 4.5 mm slot: the neck bundle
leaves the roof opening forward to the neck through it (the wall above is a bridge printed on support).

## Release and gate (V3: `../release-V1.35/`, Orange body + lid, re-sliced 2026-10-25 night; gate on guide revision guide-20261025-saddle-v3; see `../release-V1.35/logs-run.out` for the times; the V1.29 text below is history)
`../release-V1.29/` (scripts/run_v129.sh: manifest, prepare, both slices, reviews, native review, package, verify, parts
sheet, delivery folder). Body upright with the domed floor on tree support (2.3 mm2 own contact, no_brim), lid upside
down on its plate; X1C 1h34m 29.9 g, Elegoo 1h41m 30.4 g. Print gate 2026-10-22 passed with chapter 7 of the guide
(`guide/content/interference-audit/gate-receipt.json`); the card goes in through the +Y wall slot after the board, the
USB-C plug drops into the 10 mm gap before the neck and goes back through the notch, the lid comes in from behind
under the head.

## Fit checks (V1.29; V2 checks are in build/build.json `checks`)
Zero overlap between the body and the shells, rear pack, rear box frame and lid, IMU board, OpenRB, torso clip, neck ring
and the head parts at HOME; zero between the body/lid and the board, its components, the copper, fan, housings, antenna
and the USB-C plug. Fan to copper 8.7 mm, fan to Dupont housings 1.3 mm (the fan is in front of the housings, so the
wires leave upward behind it), roof-screw heads 0.65 mm under the microSD socket.
