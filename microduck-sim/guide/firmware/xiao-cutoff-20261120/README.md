# XIAO SAMD21 low-voltage cutoff (MicroDuck power V2, PS-2 / PV-2)

Battery backpack M4 (guide chapter 12; wiring picture
`../../print/battery-v2-cad-20261120/concept-m4/m4-wiring.png`). The XIAO sits after the Pololu 2813 switch (5 V from
the DFR1202), so it runs only while the robot is on. It switches the robot off by driving D6 high into the Pololu OFF
pin (through a 1N4148) when:

- the pack (A0, Pololu VOUT) stays under 6.3 V for 3 s, or
- either cell stays under 3.1 V for 3 s (A1 = middle pin of the 3-pin tap header that the battery's balance plug
  pushes onto = cell 1; cell 2 = pack minus cell 1).

The 6 x 6 button on the cap is wired to the Pololu's own A and B pins (push on, push off), not to the XIAO. No cut in
the first 3 s after power-on. A balance plug that is off the header (middle tap near 0 V) pauses the cell check; the
pack check stays. The rules are in `xiao_cutoff/cutoff_logic.h`.

## Wiring (M4)

- A0: Pololu VOUT small pin, 6.8 k, 6.8 k (in series, at the Pololu end), A0, 4.7 k to GND (at the XIAO).
  8.4 V full reads 2.16 V at the pin; the 6.3 V trip reads 1.62 V.
- A1: tap header middle pin, 62 k, 62 k, A1, 62 k to GND. 4.2 V reads 1.40 V; the 3.1 V trip reads 1.03 V.
- A2 and A3: a short wire from each to GND. M4 has no dock contacts and the button is not on the XIAO; a floating A3
  could read high and look like a 2 s hold, so both are tied down. Grounded they read "not charging" and "button up"
  (host test `M4: A2 and A3 tied to GND`).
- D6, 1N4148 (D1, band toward the Pololu), Pololu OFF.
- 5V pad, 1N4148 (D2, band toward the XIAO), DFR1202 VOUT pad. GND to the Pololu GND small pin.

## Files

- `xiao_cutoff/calibration.h`: divider ratios (`DIV_PACK = (6.8+6.8+4.7)/4.7`, `DIV_MID = 3.0`), `VREF`, `*_TRIM`.
- `xiao_cutoff/xiao_cutoff.ino`: the sketch (pins, ADC sampling, LED, serial).
- `xiao_cutoff/cutoff_logic.h`: the decision logic, no Arduino dependency.
- `test/run_tests.sh`: builds and runs `test/test_cutoff_logic.cpp` with g++ (M4 grounded A2/A3, M4 divider ranges,
  healthy, slow sag, weak cell bottom and top, dips under 3 s, hysteresis band, flat pack at power-on, balance plug off
  the header, latch; the older dock and button cases stay as logic tests).
- `compile-log.txt`: the arduino-cli compile for the Seeeduino XIAO; `test/test-output.txt`: the last host test run.

## Flash (on the Mac, the XIAO on its own USB-C cable, before it is soldered into the harness)

```sh
arduino-cli core update-index --additional-urls https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
arduino-cli core install Seeeduino:samd --additional-urls https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
cd ~/code/robotics/microduck-sim/guide/firmware/xiao-cutoff-20261120
arduino-cli compile --fqbn Seeeduino:samd:seeed_XIAO_m0 --output-dir build xiao_cutoff
arduino-cli board list                      # the XIAO shows as /dev/cu.usbmodemXXXX
arduino-cli upload --fqbn Seeeduino:samd:seeed_XIAO_m0 -p /dev/cu.usbmodemXXXX --input-dir build
arduino-cli monitor -p /dev/cu.usbmodemXXXX -c baudrate=115200
```

Arduino IDE instead: Preferences, Additional boards manager URLs = the Seeed URL above; Boards Manager, install
"Seeed SAMD Boards"; Tools, Board = "Seeeduino XIAO"; open `xiao_cutoff/xiao_cutoff.ino`; Upload; Serial Monitor at
115200. If the port does not appear, short the two RST pads twice quickly (bootloader mode) and upload again.

On USB alone every input reads near 0 V, so the status line shows `pack=0.00`. After 3 s the cutoff fires
(`cut=1 reason=pack_low`) and the orange LED stays on: that is the correct result with no battery.

## Live feedback

- Orange user LED (pin 13): one short blink a second = watching, all fine; fast blink (5 Hz) = undervoltage being
  timed; steady on = cutting. (The second "dock" blink cannot appear in M4: A2 is grounded.)
- Serial, 115200 baud, every 0.5 s: `t=… pack=7.92 c1=3.96 c2=3.96 dock=0.00 on=0.00 xh=1 chg=0 btn=0 held=0 grace=0
  low_ms=0 cut=0 reason=- raw=…` (raw = averaged 12-bit counts of A0..A3; in M4 `dock`, `on`, `chg` and `btn` stay 0).

USB in the harness: the XIAO's 5V pad is the USB VBUS (Seeed wiki pin table). In M4 it reaches the DFR1202 rail only
through D2, whose band faces the XIAO, so a USB cable from the Mac powers the XIAO alone and never back-feeds the A7Z.
A0 sits on the Pololu output, so with the robot off and USB in the line shows `pack=0.00` and a cut after 3 s; that is
expected and does nothing, since the Pololu is already off.

## Calibrate (optional)

The 1 % resistors put the 6.3 V trip within about 0.06 V without trimming. To trim: with the robot on and USB in, read
`pack` and `c1` on the serial line next to the A7Z's own pack reading (or a meter at the XT30), set
`PACK_TRIM = true / printed pack` and `MID_TRIM = true / printed c1` in `calibration.h`, and flash again.
