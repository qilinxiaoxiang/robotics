// MicroDuck battery backpack M4: XIAO SAMD21 divider ratios and trims. Pure constants, included by the sketch and by the
// host test (../test/test_cutoff_logic.cpp checks the ADC range and the trip voltages with these numbers).
//
// M4 wiring (RoboClub 1/4 W stock, guide/print/battery-v2-cad-20261120/concept-m4/notes.md):
//   A0 pack: top 6.8 k + 6.8 k in series at the Pololu VOUT small pin, bottom 4.7 k at the XIAO -> (6.8+6.8+4.7)/4.7
//   A1 middle cell: top 62 k + 62 k in series at the tap header's middle pin, bottom 62 k at the XIAO -> 186/62 = 3.0
//   A2, A3: tied to GND in M4 (no dock contacts; the button is on the Pololu's A/B pins). The logic reads them as
//   "not charging" and "button up", so they never cut; a floating A3 could read high and look like a 2 s hold.
// If the "10K?" drawer turns out to be 10 k and is used as the A0 top: DIV_PACK = (10 + 4.7) / 4.7 = 3.128.
#pragma once

namespace cal {

static const float VREF = 3.30f;          // analog supply; 12-bit reads, 0-3.3 V (Seeed wiki)
static const float ADC_FULL = 4095.0f;
static const float DIV_PACK = (6.8f + 6.8f + 4.7f) / 4.7f;   // A0, 3.894
static const float DIV_MID = (62.0f + 62.0f + 62.0f) / 62.0f;  // A1, 3.0
static const float DIV_DOCK = 1.0f;       // A2 grounded in M4 (reads 0 V)
static const float DIV_ON = 1.0f;         // A3 grounded in M4 (reads 0 V)
// TRIM = meter volts / printed volts, set after the bench check in README.md "Calibrate"
static const float PACK_TRIM = 1.000f;
static const float MID_TRIM = 1.000f;
static const float DOCK_TRIM = 1.000f;
static const float ON_TRIM = 1.000f;

}  // namespace cal
