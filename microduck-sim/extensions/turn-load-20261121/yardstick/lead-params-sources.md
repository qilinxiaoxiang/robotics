# Lead and power bank parameters for stage Y2: ranges and sources (read 2026-11-21)

Sourced means a datasheet, review or paper states it. Estimated means derived here; the arithmetic is given.

## Power bank

- Model: Xiaomi 212W HyperCharge Power Bank 25000 (P03MI), 55.4 x 55.4 x 160 mm (Xiaomi global spec page). Named by Shawn on 2026-10-24;
  the bank in his 2026-11-21 photo has this shape, the name is not legible there.
- Mass: use 0.63 kg, range 0.58 to 0.633. Xiaomi publishes none. 633 g: Notebookcheck hands-on review
  (https://www.notebookcheck.com/Teiltransparente-Xiaomi-Powerbank-mit-bis-zu-212-Watt-und-Farbdisplay-Praxis-Test.904807.0.html).
  600 g (Digitec) and 580 g (Gizmochina) were seen in search snippets only.
- Shell: plastic (Notebookcheck). Floor friction 0.4, range 0.3 to 0.5, estimated from "hard plastic on dry wood" 0.4
  (https://web.mae.ufl.edu/designlab/Class%20Projects/Background%20Information/Friction%20coefficients.htm).
- Estimated from these: the bank starts to slide at about 0.63 x 9.81 x 0.4 = 2.5 N.

## Lead geometry and mass (sourced from StarTech datasheets)

- Smooth TPE jacket: 3.8 to 4.0 mm. USB2EPR2MW (240 W, 2 m): 4.0 mm, 60 g (https://farnell.com/datasheets/4459470.pdf).
  60 W series: 3.8 mm, 28 g at 1 m and 20 g at 0.5 m (listing snippets).
- Braided: 4.2 to 5 mm. S2CEPR1M (1 m): 4.2 mm, 43 g (https://docs.rs-online.com/4b63/A700000014075322.pdf); S2CEPR2M (2 m): 4.7 mm, 86 g.
- Mass per metre, estimated from the length pairs (about 12 g for the two plugs): smooth 15 to 25 g/m, braided 33 to 40 g/m.
- Plug body about 12 x 6.5 mm (datasheets); plug plus strain relief as a rigid piece 20 to 30 mm, estimated.

## Bending stiffness EI (estimated; no measured value for a USB lead was found)

- Smooth TPE or PVC, 4 mm: 1e-4 (low), 3e-4 (typical), 1e-3 (high) N m^2.
- Braided, 4.2 to 4.7 mm: 2e-4, 6e-4, 2e-3 N m^2.
- How the band was set: bending length Lc = (EI / w)^(1/3) with w = 0.24 N/m; Lc of 7, 10 and 15 cm give 8e-5, 2.4e-4 and 8e-4 N m^2.
  The 10 cm overhang is a guess, not a measurement.
- Cross-checks: slender objects identified at E = 22.7 to 40.5 MPa (arXiv 2609.26004, snippet) against the 24 to 30 MPa the typical values
  imply; ropes of 11 to 13 mm at 0.017 to 0.047 N m^2 (AssistDLO, https://arxiv.org/html/2605.06323) as an upper reference;
  MuJoCo's own cable example corresponds to about 2e-3 N m^2 at 80 g/m.
- Real cables keep a built-in curve of about 3 per metre and show hysteresis (Fraunhofer MeSOMICS, Zhao et al., MULTIBODY 2023 abstract).
  Model: rest curvature 0 to 5 per metre.

## Floor friction (estimated, no laminate measurement found)

- Smooth jacket on laminate: 0.3 to 0.7, typical 0.5. Braided sleeve: 0.2 to 0.4, typical 0.3.

## What the ranges already say (estimated, before any sim run)

- Floor drag on the whole lead is small: 0.24 N/m x 0.5 = 0.12 N per metre lying on the floor.
- The moment a bent lead puts on the pack is EI times its curvature. At a 4 cm bend radius: 0.0025 N m (EI 1e-4), 0.0075 N m (3e-4),
  0.025 N m (1e-3). The policies in the sim stalled near 0.024 N m. So the lead's stiffness alone reaches the stall level only at the stiff
  end of the range or with a tighter bend; my figure of 0.02 to 0.2 N m given to Shawn at about 20:35 assumed EI up to 1e-2 and was about
  ten times too high.
- The value that would replace the whole estimated band: how far the real lead stands out horizontally before it droops (Lc).
