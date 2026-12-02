# DEVLR Timer: build guide

Parts list with links: [devlr.app/timer](https://devlr.app/timer). This guide covers printing, wiring, flashing and assembly.

Besides the modules on that page you need:
- 1N5819 diode, 2 × 1 kΩ resistor, 5-pin JST SM connector (pair), silicone wire
- M2 self-tapping screws (TM1638, 4), M2.5 × 6 self-tapping (encoder, 2), M3 screws (back plate, 4; cheese head DIN 84 fits)
- 4 self-adhesive silicone feet, Ø10 × 4 mm
- Self-adhesive UHMW-PE tape, 0.25 mm (a ring under the knob, so it doesn't rub on the face)

## 1. Print

Easiest: open [`cad/devlr-timer-plates.3mf`](../cad/devlr-timer-plates.3mf) in Bambu Studio. It is set up for an A1 mini (0.4 nozzle, 0.20 mm, smooth PEI plate, Generic PLA) with two plates, one colour each:

| Plate | Colour | Parts |
|---|---|---|
| 1 | Black | Case (`timer_shell`), knob disc (`timer_knob_cover`) |
| 2 | White | Back plate (`timer_back`), keys (`timer_keys_white`), knob core (`timer_knob_core`), display window (`timer_disp_plug`), diffuser (`timer_light`) |

Black and white PLA is what the timer is designed and tested with, but any colours (or another material such as PETG) will do. No supports. Other printers: the single STLs are in [`cad/stl/`](../cad/stl/), each with a JPG preview, already in printing orientation.

| File | Orientation | Notes |
|---|---|---|
| `timer_shell` | face down (as exported) | 3+ walls; the face is the first layer, so a smooth plate gives a clean face |
| `timer_back` | as exported | feet recesses towards the bed |
| `timer_keys_white` | blocks down, START upright | 100 % infill |
| `timer_knob_core` | lying flat | |
| `timer_knob_cover` | top on the bed | elephant-foot compensation ~0.1–0.15, so the mark windows don't close |
| `timer_disp_plug` | face down | **0.2 mm layers**: the skin over the display is 2 layers = 0.4 mm |
| `timer_light` | as exported | 100 % infill; diffuser for the optional light plate |
| `timer_felt_guide` | as exported | cutting template for the UHMW tape ring (not on the plates; any colour) |

## 2. Wiring (ESP32-C3 SuperMini)

Solder the wires straight to the SuperMini pads. Using one colour per GPIO helps when you check it later.

| ESP32-C3 | Goes to | Notes |
|---|---|---|
| **5V** | TM1638 VCC **through the 1N5819** (stripe towards the TM1638) | The TM1638 doesn't work at 3.3 V. With the diode it sees ~4.3 V and the ESP's 3.3 V still counts as a "1" |
| 5V | KS0019 buzzer V | Straight from the 5V pad, split **before** the diode |
| **3V3** | Encoder "+" | **Not 5 V**: the module's pull-ups go to "+", and 5 V on CLK/DT would reach the C3 |
| GND | GND of everything (TM1638, encoder, buzzer, jack sleeve) | |
| **GPIO7** | TM1638 STB | through the JST |
| **GPIO8** | TM1638 CLK | through the JST. Also the SuperMini's blue LED: remove it (see below) |
| **GPIO9** | TM1638 DIO | through the JST, **1 kΩ in series** |
| **GPIO10** | Buzzer S | |
| **GPIO1** | Pedal jack **tip** | sleeve to GND. Polarity is detected at power-up |
| **GPIO3** | Encoder CLK (A) | |
| **GPIO4** | Encoder DT (B) | |
| **GPIO5** | Encoder SW | |
| GPIO6 | Light plate (optional): 2 red 3 mm LEDs, each with 1 kΩ to GND | Off in the current firmware (`LIGHT_PLATE = false`) |

- **TM1638:** 5-pin JST SM, VCC / GND / STB / CLK / DIO, pin 1 to pin 1. Check that each colour is on the same pin on both halves.
- **SuperMini LEDs:** remove both before fitting the board. The red power LED is always on whatever the firmware does; the blue one flickers with the TM1638 clock. A touch of the hot iron tip lifts them off; don't lift the pads or touch the parts next to them. The board works the same without them.
- **Buzzer:** remove its 3-pin header and solder the wires.
- **Pedal jack:** mono 6.35 mm, tip + sleeve. If it has a switch contact, leave it unconnected.
- **Shelly:** not wired. It switches the lamp over the timer's own Wi-Fi network.

## 3. Flash the firmware

**From the browser (recommended):** open [devlr.app/timer](https://devlr.app/timer) in Chrome or Edge on a computer, plug the ESP32-C3 in with a USB-C data cable and press **Flash**. This is the official firmware, with film mode. Updates are done the same way and keep your settings.

If the board isn't found: hold the SuperMini's **BOOT** button while plugging it in, then try again.

**From the source (your own changes):** [`firmware/`](../firmware/) builds the timer without film mode in the Arduino IDE; see [`firmware/README.md`](../firmware/README.md).

On first boot the timer makes its own Wi-Fi network (`devlr-timer-XXXX`, random password). To pair the Shelly, choose `PAir` in the settings (`SEtt.`); see the [user manual](manual-en.pdf).

The Shelly must be **new or factory-reset**: the timer only finds a Shelly that shows its own `shelly…` Wi-Fi network. A Shelly you have already set up in the Shelly app won't be found. To reset it: unplug it and plug it back in; **within the first minute**, hold its button for **10 s**. It restarts as new and its blue light blinks. Then choose `PAir` again.

## 4. Assemble

1. **TM1638** on its 4 pillars with M2 self-tapping screws (the case fits both versions of the board).
2. **Encoder** on its 2 pillars with M2.5 × 6 self-tapping screws.
3. **Display window:** press it in from the inside. Tight: sand it lightly. Loose: a drop of glue on the flange.
4. **UHMW ring:** lay `timer_felt_guide` on the tape (backing side up), cut with a scalpel inside the ring and around the disc, and stick the ring into the recess under the white core.
5. **Knob:** core + disc with the 4 pins (press fit, or a little gel CA). Push it onto the shaft until it seats.
6. **ESP32-C3** (LEDs removed) into its holder on the back plate: USB-C end first, at an angle, under the arch (towards the back wall), then press the other end down until it clicks under the tooth. **Buzzer** the same way, can up, wires out through the notch.
7. **Back plate:** 4 × M3 into the bosses. Silicone feet in the recesses.

Then calibrate the lamp lag once: [`lamp-calibration.md`](lamp-calibration.md).
