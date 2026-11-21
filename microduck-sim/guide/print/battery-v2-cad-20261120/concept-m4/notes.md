# MicroDuck battery backpack M4: concept (no CAD release)

M4 = M3 + Pololu 2813 + XIAO SAMD21 low-voltage cutoff + one RoboClub 6x6 pushbutton. Only the cap is reprinted; the M3
frame stays as it is. Pictures: `m4-concept.png` (rear-top 3D view plus a straight-behind view of the cap),
`m4-wiring.png`. Geometry and clearances: `m4_geom.py` -> `out/geom.json`; the onboard-button placement search:
`m4_onboard_search.py` -> `out/onboard_search.json` (both run on the Mac mini, flight-cad venv, inputs = M3 `build/`).
Frame: guide/trunk frame of build_v2.py (mm, x forward, y left, z up).

## Problems and the feature that answers each

1. The pack must never be over-discharged, and Shawn does nothing.
   - Pololu 2813 replaces the Swann rocker on today's switch lead: the battery XT30 goes to plug 1, then VIN; VOUT goes to plug 2,
     the DFR1202 feed, which also feeds plug 3 (servos) from the DFR VIN pad as today. Off-state draw is under 0.2 uA.
   - The XIAO (firmware `xiao_cutoff`, unchanged logic) gets its 5 V from the DFR1202 VOUT pad through D2, a 1N4148, so it
     is powered only while the robot is on. A0 reads the pack at the Pololu VOUT small pin. A1 reads the middle cell
     through a 3-pin 0.1" header: the pack's balance plug pushes onto it, and only the middle pin is wired. D6 drives the
     Pololu OFF pin through D1, a 1N4148. Trip: pack under 6.3 V or a cell under 3.1 V, held for 3 s.
   - A2 and A3 are tied to GND. The firmware reads A3 as the button input. Left floating, it could read high, look
     like a 2 s hold, and cut the power. A2 (dock contacts) only sets a flag.
2. A fall draws 25-29 A, and that must never cut the power.
   - Pololu 2813 (HP), from pololu.com/product/2813 (read 2026-11-21): 90 A maximum current, 16 A continuous at 150 C
     and 6 A at 55 C, Rds(on) 8.6 mOhm max at 10 V. It has no current sensing: the latch drives two MOSFETs, and only a
     button press, OFF/CTRL, or a supply below about 4.5 V switches it off. At 29 A it dissipates about 7 W, for under 1 s.
   - The power wires go into the 2.18 mm big holes (the page says use these above 5 A). The negative goes in through
     GND hole 1 and out through GND hole 2, so the Pololu ground is connected without a splice.
   - The firmware's 3 s hold ignores a fall sag.
   - The button cap sits about 0.2 mm below the cap surface (for a 5 mm-tall 6x6 switch), so a flat impact cannot press it.
3. Built before 2026-12-05 from RoboClub stock plus the one Pololu.
   - From RoboClub: XIAO (3 sealed), 1/4 W resistors from the listed drawers, small-signal diodes ("small-signal
     100 V 0.2 A" drawer = 1N4148 class), a breadboard pushbutton, a straight header strip.
   - Reused: the switch lead (its XT30s and wire), the DFR1202 and its leads, the battery, plugs 1-4.
   - Pololu and XIAO are held with Shawn's foam tape on existing frame surfaces, so the frame gets no new features.
     Only the cap changes.
4. Charging works as it does now: switch off, balance plug into the B3.
   - Press the button and the robot's own lights go out. Pull the balance plug off the tap header, plug it into the
     B3, and push it back on the header after charging.
   - If the balance plug is not pushed back, the firmware pauses the cell check but keeps the pack check (`xh=0`).

## Where the parts sit (world mm) and clearances (out/geom.json)

- Pololu 2813: under the roof in the Swann's old room, component side down, back taped to the roof with 2 layers of
  1 mm foam tape. The wire fillets (wires pushed in from below) stay inside the 2 mm gap.
  - Board: x -70.58..-50.28 (20.3), y 4.45..29.85 (25.4), PCB z 38.03..39.60, parts down to z 35.63.
  - Big holes along the left (+y) end at y 27.56: VIN x -52.9, GND x -57.9, GND x -62.9, VOUT x -67.9.
  - Small pins: OFF (-51.5, 12.1), GND (-51.5, 17.2), A (-69.3, 12.1), B (-69.3, 14.6), VOUT (-69.3, 24.8).
  - VOUT and GND 2 drop straight down the left wing to plug 2. VIN and GND 1 come from plug 1 through the roof slot.
- XIAO: rev B's place on the right wall, moved 1 mm forward and 0.5 mm up. x -72.3..-51.3, y -29.35..-24.85,
  z 18.0..35.5, USB end toward the cap; tape y -30.35..-29.35.
- Button: cap upper left, the corner where the rocker was. Axis at y 18.0, z 30.0; 4.5 mm hole; body x -73.85..-70.35.
  - The printed seat on the cap has walls top, bottom and at -y, and a back shelf that takes the press. The switch
    slides in from +y; the legs come out above and below the shelf and are soldered to the A/B wires.
- Balance plug on the tap header: lies on the roof like plug 1, x -75..-61, y 4..11.6.
- Tightest gaps:
  - 0.5 mm: Pololu PCB to the left wall (a taping position; it can be centred for 0.5 or more each side).
  - 1.0 mm: XIAO to the frame (right-column wall top at z 17, cap-high-right boss at z 36.5).
  - 1.55 mm: XIAO to the battery column, the foam pad and the cap.
  - 1.6 mm: Pololu tape to the DC5.5 plug parked on the roof (the roof is between them).
  - 2.2 mm: Pololu MOSFETs to the button seat.
  - 2.6 mm: button seat to the foam pad.
  - Every new part has 0 overlap with the frame, the battery, the DFR1202 (leads included), plug 2, and each other.
  - Leads are flexible and are drawn as centre lines only; their clearance is not checked.

## Button choice: a RoboClub pushbutton on A/B, because the onboard button cannot face out without a frame change

The onboard button is on the component side (1.9 mm tall, about 2 mm from the edge opposite the big holes), so the
board would have to lie flat on the cap's inside. The placement search found 0 placements in all 4 rotations
(0.2 mm grid). It was optimistic on purpose: MOSFETs touching the cap, cap ribs ignored, joints only 1.0 mm deep.

- The board's 20.3 mm side must fit between the frame's cap-high-left screw boss (y 29, z 19, r 2.5; top at z 21.5)
  and the roof (z 41.6). That is 20.1 mm: 0.2 mm short at nominal size, 0.5 mm short with the +0.3 mm edge tolerance.
- Shifting the board right to clear the boss (left edge at y 28.0 or less) puts the OFF joint at y 10.2 or less. That
  is directly in front of the foam pad (x -70.3) and the battery (x -69.3). The PCB back is at x -69.88, so there is no
  room for the joint.
- The board's back also presses the foam pad 0.42 mm over y 4.85..10.7.
- The other two rotations collide with the DFR1202 (920 px) and the frame.
- Making the onboard button work means moving or deleting that boss, which is a frame reprint, with only 0.3 to 0.4 mm
  left at the DFR1202 top (z 20.5) and at the roof. In exchange it saves the 6x6 button, two wires and the seat, and
  the Pololu's green LED could show through the cap.

## Resistors (RoboClub listed values) and firmware constants

- A0 (pack), top at the Pololu end: 6.8 k + 6.8 k in series; bottom 4.7 k at the XIAO.
  - DIV_PACK = 18.3 / 4.7 = 3.894 (was 133/33 = 4.030).
  - 8.4 V reads 2.16 V; the 6.3 V trip reads 1.62 V.
  - Draw is 0.46 mA, and only while the robot is on (the divider sits after the switch).
  - If the "10K?" drawer reads 10 k: 10 k / 4.7 k, DIV_PACK = 3.128.
- A1 (middle cell), top at the header pin: 62 k + 62 k in series; bottom 62 k at the XIAO.
  - DIV_MID = 186 / 62 = 3.0 (was 2.0).
  - 4.2 V reads 1.40 V; the 3.1 V trip reads 1.03 V.
  - Source impedance is 41 k; the sketch already sets SAMPLEN 63.
- PACK_TRIM and MID_TRIM: set from a meter reading, as in the firmware README.
- Calibration: take the cap off (4 screws); the XIAO USB-C then faces the open back. D2 keeps USB from back-feeding
  the A7Z, so plug 4 can stay connected.
- DIV_DOCK and DIV_ON no longer matter (A2 and A3 are grounded). No logic change.

## Reprint

- Cap only. M3 cap features unchanged: plate, outline, the four cap screws, ribs and tabs, lead slot.
- Changes:
  - Swann cutout (y 0.05..27.55, z 29.45..41.75) closed.
  - The two 1.3 mm switch panel pads removed.
  - Button hole (4.5 mm) and seat added.
  - Volume 10.16 cm3 (M3 cap 9.53).
- Estimated about 25-30 min on the X1C, not sliced: the M3 plate (frame + cap, 35.7 cm3) is 1 h 27 m, scaled by
  volume, plus warm-up.
- If the M3 frame is not printed yet, it prints on the same Orange plate, about 1 h 30 m.

## Not settled

- RoboClub pushbutton type and height. The design assumes a 6x6 tactile switch with a 3.5 mm body and 5 mm overall
  height. A taller one sticks out 2 to 4.5 mm. A 12x12 one needs a bigger seat.
- Whether the "10K?" drawer is 10 k, and whether 100 k / 33 k exist in the Craftsman cabinet. Either changes only the
  divider constants.
- Wire gauge of today's switch lead and whether it fits the 2.18 mm big holes. 18 AWG or thinner fits.
- Whether the lead is long enough from plug 1 (on the roof) to the Pololu's front-left VIN hole (about 60 mm route).
  Shawn has said he can solder a new XT30 if it is short.
- Fit numbers for the button hole, seat and shelf slots: come from PRINT-FIT.md at CAD time.
- Whether the M3 frame is already printed (it decides between 30 min and 1 h 30 m).
- The XH-3P plug on a 2.54 mm header: 2.5 mm pitch against 2.54 mm, 0.08 mm across 3 pins. It normally mates, but
  this is not checked on this pack.
- The Pololu's own green LED is hidden under the roof, so there is no on-light on the backpack. On/off shows on the
  robot's own lights. The LED-ring button needed DigiKey parts.
- Not in M4: the A7Z header pin 22 to OFF line (PS-3, software shutdown cuts power). It joins at the OFF node through
  a second 1N4148, drawn dashed.
