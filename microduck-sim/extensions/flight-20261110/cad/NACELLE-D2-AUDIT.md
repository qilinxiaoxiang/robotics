# Nacelle D2 against the holder principles (2026-11-21)

Rule: `~/code/claude-config/rules/common/bought-part-interface-and-constraint.md`.

1. **Interface used**: each ARESWEI HDS001 has two radial fin ears 180 deg apart (fin 1.8 +-0.3 mm, tip r 31.3, through hole d 3.1 at t 23.0, r 28.4), computed from the listing photos. Each ear is bolted flat on a printed pad: M2 x 6 self-tapping screw plus M2 washer, pilot 8.6 mm deep (takes any common M2 length).
2. **Constraint table** (per fan): two bolted flat ears in one plane fix all six freedoms. Axial slide, both radial slides, roll about the axis, pitch and yaw are each fixed by the ear pair: the screw clamps the fin to the pad face (axial, pitch, yaw), and the two screws in their holes stop the radial slides and the roll. The half bore touches nothing (duct band 49.1 to 52.5 inside a 53.2 bore), so nothing fixes a freedom twice.
3. **Unknowns**: the duct OD (band 49.1 to 52.5) no longer matters because the bore does not clamp. The ear hole position (+-0.5) is taken by the 0.55 mm slack of an M2 in the 3.1 hole. The fin thickness (+-0.3) changes only how far the screw bites (3.6 to 4.2 mm).
4. **Part-count verdict**:
   - Kept: inner half (the structure from the ear pads to the lug), 4 ear screws (they are the interface), 3 M3 lug screws (the joint to the arm, needed so the nacelle can be serviced).
   - Deleted: outer half, 5 clamp screws, foam tape in both bores. Once the ears are bolted these fix no freedom and carry no load.
5. **Load path**: thrust and landing loads go from the duct through the two ears, the two M2 screws and the pads, into the collar, then through the middle web and end blocks into the lug and the 3 M3 screws, and from there into the wing arm web. The weakest joint is one ear screw in PLA: about 8 N per screw at hover thrust, against the M2 pull-out of the practice (several hundred N). On the printed side the weakest point is the lug root (FEA SF 2.0 to 2.3 lift, inner half alone).
