# DEVLR Timer: build guide

![DEVLR Timer](../images/timer_assembled.jpg)

Parts list with links: [devlr.app/timer](https://devlr.app/timer). This guide covers printing, wiring, flashing and assembly, for **hardware revision 3** (the current files; see [`hardware-revisions.md`](hardware-revisions.md)).

Besides the modules on that page you need:
- 1N5819 diode, 1 kΩ resistor (optional, for DIO), 5-pin JST SM connector (pair), silicone wire
- M2 self-tapping screws (TM1638, 4), M2.5 × 6 self-tapping (encoder, 2), M3 × 10 screws (back plate, 4; cheese head DIN 84 fits)
- 4 self-adhesive anti-slip pads, Ø22 mm (they cover the back-plate screws)
- Self-adhesive UHMW-PE tape, 0.25 mm (a ring under the knob, so it doesn't rub on the face)
- Tools: soldering iron, small Phillips screwdriver, scalpel, a thin plastic pry tool (or an old guitar pick)

Notes in *italics* after a step say how to take that joint apart again without breaking anything.

## 1. Print

Easiest: open [`cad/devlr-timer-plates.3mf`](../cad/devlr-timer-plates.3mf) in Bambu Studio. It is set up for an A1 mini (0.4 nozzle, smooth PEI plate, Generic PLA) with two plates, one colour each. Plate 1 (black): the case and the knob disc. Plate 2 (white): the back plate, keys, knob core, display window and diffuser.

![The two print plates](../cad/devlr-timer-plates.jpg)

Black and white PLA is what the timer is designed and tested with; any colours (or PETG) will do. Other printers: the single STLs are in [`cad/stl/`](../cad/stl/), each with a JPG preview, already in printing orientation. Settings per part (0.4 nozzle):

| Part | Material | Colour | Walls | Infill | Layer | Orientation | Supports |
|---|---|---|---|---|---|---|---|
| `timer_shell` (case) | PLA | black | 3 | 15 % | 0.20 | face down (as exported) | none |
| `timer_knob_cover` (knob disc) | PLA | black | 3 | 15 % | 0.20 | top on the bed | none |
| `timer_back` (back plate) | PLA | white | 3 | 15 % | 0.20 | as exported (pad rings towards the bed) | none |
| `timer_keys_white` (keys) | PLA | white | 3 | **100 %** | 0.20 | blocks down, START upright | none |
| `timer_knob_core` (knob core) | PLA | white | 3 | 15 % | 0.20 | lying flat | none |
| `timer_disp_plug` (display window) | PLA | white | 3 | 100 % | **0.20** | face down | none |
| `timer_light` (diffuser, optional) | PLA | white | 3 | **100 %** | 0.20 | as exported | none |
| `timer_felt_guide` (cutting template) | any | any | 2 | 15 % | 0.20 | as exported | none |
| `timer_jack_adapter` (only for a 9 mm jack) | PLA | black | 3 | 100 % | 0.20 | washer on the bed | none |

- **Face first:** the case's face is its first layer, so a smooth plate gives a smooth, matte face. Elephant-foot compensation 0.1 (0.1–0.15 on the knob disc, so its mark windows don't close).
- **Display window:** keep 0.20 mm layers. The skin over the display is exactly 2 layers (0.4 mm); other layer heights change how the digits read through it.
- **Seam** at the back; first layer slow (30 mm/s). All of this is already set in the 3MF, including the 100 % infill of the keys, the display window and the diffuser (set per object).
- **Diffuser** (`timer_light`): only for the optional light plate behind the icons, which the current firmware leaves off. You can skip it.

## 2. Wiring (ESP32-C3 SuperMini)

Solder the wires straight to the SuperMini pads. One colour per GPIO makes it easy to check later; the colours below are the ones the timer is built with.

| ESP32-C3 | Goes to | Wire | Notes |
|---|---|---|---|
| **5V** | TM1638 VCC **through the 1N5819** (stripe towards the TM1638) | red | The TM1638 doesn't work at 3.3 V. With the diode it sees ~4.3 V and the ESP's 3.3 V still counts as a "1" |
| 5V | KS0019 buzzer V | red | Straight from the 5V pad, split **before** the diode |
| **3V3** | Encoder "+" | yellow | **Not 5 V**: the module's pull-ups go to "+", and 5 V on CLK/DT would reach the C3 |
| GND | GND of everything (TM1638, encoder, buzzer, jack sleeve) | black | |
| **GPIO7** | TM1638 STB | JST: green | |
| **GPIO8** | TM1638 CLK | JST: blue | Also the SuperMini's blue LED: remove it (below) |
| **GPIO9** | TM1638 DIO | JST: black (not GND) | 1 kΩ in series: optional, recommended (see below) |
| **GPIO10** | Buzzer S | white, black stripe | |
| **GPIO1** | Pedal jack **tip** (pedal 1) | blue | Sleeve to GND. Polarity is detected at power-up |
| **GPIO0** | Pedal jack **ring** (pedal 2) | grey | Optional. A mono plug grounds it: then there is simply no pedal 2 |
| **GPIO3** | Encoder CLK (A) | yellow, black stripe | |
| **GPIO4** | Encoder DT (B) | white | |
| **GPIO5** | Encoder SW | white, blue stripe | |
| GPIO6 | Light plate (optional): 2 red 3 mm LEDs, each with 1 kΩ to GND | white, orange stripe | Off in the current firmware |

1. **Remove the SuperMini's two LEDs** before anything else. The red power LED is always on whatever the firmware does; the blue one flickers with the TM1638 clock. A touch of the hot iron tip lifts each one off; don't lift the pads or touch the parts next to them. The board works the same without them.

   <!-- PHOTO-TODO: supermini-leds -->
   > 📷 *Photo to come: the SuperMini, with the red and blue LEDs circled.*

2. **Buzzer:** remove its 3-pin header and solder the wires.
3. **TM1638:** 5-pin JST SM, VCC / GND / STB / CLK / DIO, pin 1 to pin 1. Check that each colour is on the same pin on both halves.

   *To unplug the JST later, pull on the plastic housing, never on the wires.*

4. **Encoder (KY-040):** it must have **right-angle pins** (there are ~1.8 mm between its solder side and the back plate).
5. **Pedal jack:** stereo 6.35 mm (tip, ring, sleeve), for one or two pedals. A mono jack (tip + sleeve) also works, for one pedal. If it has switch contacts, leave them unconnected.
6. **1 kΩ on DIO (optional, recommended):** some LED&KEY boards have a pull-up from DIO to their 5 V supply, which pushes current into the ESP's 3.3 V pin. The timer works without the resistor, but it is cheap protection. To check your board: power the timer with the DIO wire disconnected from the ESP and measure from the TM1638's DIO to GND. About 5 V means the board has the pull-up: fit the resistor. If you fit it, solder it inline in the DIO wire and cover it and both joints with heat-shrink.
7. **Shelly:** not wired. It switches the lamp over the timer's own Wi-Fi network.

<!-- PHOTO-TODO: wiring-done -->
> 📷 *Photo to come: all the modules wired, laid out flat before assembly.*

## 3. Flash the firmware

**From the browser (recommended):** open [devlr.app/timer](https://devlr.app/timer) in Chrome or Edge on a computer, plug the ESP32-C3 in with a USB-C data cable and press **Flash**. This is the official firmware, with film mode. Updates are done the same way and keep your settings. Flash before closing the box: it's easier to reach the board's BOOT button.

If the board isn't found: hold the SuperMini's **BOOT** button while plugging it in, then try again.

**From the source (your own changes):** [`firmware/`](../firmware/) builds the timer without film mode in the Arduino IDE; see [`firmware/README.md`](../firmware/README.md).

On first boot the timer makes its own Wi-Fi network (`devlr-timer-XXXX`, random password). With no Shelly paired yet, `PAir` blinks on the display: press START and the timer finds the plug and pairs it as `EnL1`, the enlarger. More plugs (up to three enlargers or UV units, a safelight, a room light) are paired one at a time in the settings (`SEtt.`), under `PAir`; see the [user manual](manual-en.pdf).

The Shelly must be **new or factory-reset**: the timer only finds a Shelly that shows its own `shelly…` Wi-Fi network. A Shelly you have already set up in the Shelly app won't be found. To reset it: unplug it and plug it back in; **within the first minute**, hold its button for **10 s**. It restarts as new and its blue light blinks. Then choose `PAir` again.

## 4. Assemble

### 1. Keys

Lay the case face down on a soft cloth. Drop the white keys into their holes from the inside: RESET (square), FOCUS (small round), MODE (round), M and A (the two upright strips, A with the dot), START (the big round one). Each key has its own shape, so it only fits one hole.

![Keys](../cad/stl/timer_keys_white.jpg)

<!-- PHOTO-TODO: keys-in-case -->
> 📷 *Photo to come: inside of the case with the keys in their holes.*

*The keys are loose until the TM1638 holds them: to take one out later, remove the TM1638 (step 3) and lift it out.*

### 2. Display window

Press the white display window into its opening from the inside, flange towards you, until it sits flush with the face. Tight: sand its sides lightly. Loose: a drop of glue on the flange (not on the face side).

![Display window](../cad/stl/timer_disp_plug.jpg)

<!-- PHOTO-TODO: disp-plug-in -->
> 📷 *Photo to come: the window pressed in, seen from the inside.*

*Not glued, it comes out by pressing evenly on the skin from the front with a fingertip, both ends at once (one end alone cracks the 0.4 mm skin). Glued, it doesn't come out cleanly: reprint it.*

### 3. TM1638

Lay the TM1638 board, display down, on its 4 pillars, over the keys, and fix it with 4 M2 self-tapping screws. The case fits both versions of the board (holes 68 × 40 or 68 × 42.8). Tighten just until snug: the screws cut their own thread in the plastic.

<!-- PHOTO-TODO: tm1638-mounted -->
> 📷 *Photo to come: the TM1638 screwed on its pillars, JST plugged in.*

Check now that every key clicks once and comes back up.

*To remove: undo the 4 screws. Put them back in the same holes, turning them backwards first until they drop into the existing thread; a new thread each time wears the pillar.*

### 4. Encoder (KY-040)

From the inside, push the encoder's threaded bushing up through the hole under the knob, so the encoder body presses against the floor of the well. Fix the board on its 2 pillars with M2.5 × 6 self-tapping screws. From the front, the bushing is now inside the well under the knob: add the washer and the nut there and tighten them gently (optional, the 2 screws already hold the board).

<!-- PHOTO-TODO: encoder-mounted -->
> 📷 *Photo to come: the encoder on its pillars (inside) and the nut in the well (front).*

*To remove: knob off first (step 8), then the nut, then the 2 screws.*

### 5. Pedal jack and USB

The jack goes into the round hole in the back wall (11.5 mm, for a jack whose body passes through), next to the USB-C opening. A 9 mm threaded jack with a nut goes in with the printed `timer_jack_adapter` in the same hole.

Two pedals share the stereo jack: a Y cable (1/4" TRS male to two 1/4" TS female; not an "insert" cable, whose ends are both male) or a dual footswitch on one stereo cable (momentary switches), such as the Behringer FS112B, easy to find second-hand. Plug them in before switching the timer on. What each pedal does is set in `PEd1` / `PEd2`; pedal 2 does nothing until it is set.

![Back of the case: USB-C and jack](../images/build/timer_rear_ports.jpg)

![Jack adapter, for a 9 mm jack](../images/build/timer_jack_adapter.jpg)

### 6. ESP32-C3 and buzzer on the back plate

The back plate carries two holders. The **ESP32-C3** goes in USB-C end first, at an angle, under the arch (towards the back wall), then press the other end down until it clicks under the tooth. The wires leave through the slot in the end wall opposite the USB-C. The **buzzer** goes into its case the same way, can up, wires out through the notch.

![ESP32-C3 holder](../images/build/timer_esp_frame.jpg)

![Buzzer case](../images/build/timer_buz_case.jpg)

<!-- PHOTO-TODO: back-plate-boards -->
> 📷 *Photo to come: the back plate with the ESP32-C3 and the buzzer clicked in.*

*To take the ESP32-C3 out: push the tooth at the far end (away from the USB-C) outwards with a fingernail or the pry tool and lift that end first, then slide the USB-C end out from under the arch. Lifting the USB-C end first breaks the arch. The buzzer: same, push one tooth outwards and lift.*

### 7. UHMW ring

Lay `timer_felt_guide` on the UHMW tape (backing side up). Cut with a scalpel inside the ring and around the disc, peel off the ring and stick it into the shallow recess under the white knob core.

![Cutting template](../cad/stl/timer_felt_guide.jpg)

![Under the knob core: the recess for the ring](../images/build/timer_knob_core_under.jpg)

*The ring peels off with a fingernail; cut a new one, the adhesive doesn't stick twice.*

### 8. Knob

Join the white core and the black disc with their 4 pins: line them up and press until the disc sits flat. The ribs in the holes hold it; a little gel CA makes it permanent. Then push the knob straight onto the encoder shaft until it stops: the black disc's skirt drops into the groove round the dial and must turn without touching.

![Knob core](../cad/stl/timer_knob_core.jpg)

![Knob disc](../cad/stl/timer_knob_cover.jpg)

<!-- PHOTO-TODO: knob-on -->
> 📷 *Photo to come: the knob being pushed on, and seen from the side once seated.*

*To take the knob off: pull it straight up, with your fingers under the disc's edge on opposite sides. Never lever it against the face with a tool: the skirt is in the groove, and levering breaks the groove's edge. Core and disc (not glued): slide a thin blade between them next to a pin and twist gently, one pin at a time. Glued with CA, they don't come apart: reprint the disc.*

### 9. Close the box

Plug in the TM1638's JST. Lay the back plate on the case, with the wires folded so nothing sits on the encoder's pins, and screw in the 4 M3 × 10 screws.

<!-- PHOTO-TODO: closing -->
> 📷 *Photo to come: the open box with all the wires folded, just before the back plate goes on.*

*To open: the 4 screws. As with the TM1638, find the old thread before tightening again.*

### 10. Anti-slip pads

Stick the 4 Ø22 pads inside the printed guide rings at the corners. They cover the screws.

![Back plate: guide rings for the pads](../cad/stl/timer_back.jpg)

*To reach the screws: peel a pad off slowly from one edge. Most pads stick again once or twice; keep spares.*

### 11. First power-up

Plug in the USB-C. The timer beeps and shows `dEuLr` (or the name of the mode it was last in). Turn the knob and press each key: every one should do something (see the [user manual](manual-en.pdf)). Pair the Shelly (START while `PAir` blinks), then calibrate the lamp lag once: [`lamp-calibration.md`](lamp-calibration.md).

<!-- PHOTO-TODO: finished -->
> 📷 *Photo to come: the finished timer, switched on, next to the enlarger.*
