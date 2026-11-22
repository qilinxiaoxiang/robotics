# Nacelle inner half, D2, fan load on the ear pads (2026-11-21)

D2 bolts each fan by its own two ears; the clamp bore no longer touches the duct (cad/NACELLE-D2-AUDIT.md), so `fea_setup.py`'s
uniform bore load is the wrong load path for D2. `setup_d2.py` puts the load on the four ear pads (face y 109.1, +y, 5 mm washer
footprint at each ear screw from screws.json); `fea_nacelle_inner_d2.json` holds the run (Mac mini, h 0.6, 512k DOF).
SF against 32 MPa in the layer plane (common.py PLA):

- Thrust x1.5: peak 8.5 MPa, SF 3.8.
- Lift by one nacelle through the fan ears: worst section x 10 at 12.4 MPa (SF 2.6); lug root 14.6 MPa (SF 2.2); element peak
  18.7 MPa (SF 1.7) at (-18.9, 94.4, 61.3), where the middle web meets the rear collar top.
- Hand pushing up under the printed front collar (not a gate): same corner 26.1 MPa (SF 1.23), lug root 25.0 MPa (SF 1.28).
  If that corner peak is mostly across the layers (allowable 17.5 MPa) its SF would be near 0.9: the weak point of the part.
- Old bore load on the D2 STL gives nearly the old numbers, so the geometry change did little; the ear load path lowers the
  governing sections by 30 to 35 %.
- `depth_d2.py`: sections x -36, -25, 0, 10 are at most 1.71 mm deep, so 6 walls print them solid; x -12 (middle web) reaches
  3.93 mm (61 mm2 sparse at 40 %). The FlightPack-D2-OnePlate print is 100 % infill, so the part prints solid anyway.

`tray_shell_depth.py`: battery trays under 6 walls keep a 2 mm sparse core in the 4 mm deck (34 % of the volume); deck bending SF
52 -> about 46, pull-out SF 32.5 is the least certain number. FC bracket prints fully solid under 6 walls.
