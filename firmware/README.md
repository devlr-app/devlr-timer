# DEVLR Timer firmware (ESP32-C3), source

Required Notice: Copyright (c) 2026 Devlr (https://devlr.app)

Licence: [PolyForm Noncommercial 1.0.0](LICENSE.md).

This is the timer firmware without film mode: f-stops, seconds, test strips, burn / dodge, focus, RA-4 mode, the metronome and the Shelly plugs (up to three enlargers or UV units, safelight, room light). **Film mode** (Devlr film-development recipes over Bluetooth) is part of the official firmware only. To get it, flash the official firmware from [devlr.app/timer](https://devlr.app/timer).

Use this source if you want to change pins, use other modules or try your own changes. Wiring: [`../docs/build-guide.md`](../docs/build-guide.md). How to use the timer: [`../docs/manual-en.pdf`](../docs/manual-en.pdf).

## Build and flash
- Arduino IDE (or arduino-cli), **ESP32 core 3.x**, board **ESP32C3 Dev Module**, *USB CDC On Boot:* **Enabled** (serial over the SuperMini's USB-C).
- The default partition scheme is fine for this build (about 1.0 MB).
- *Erase All Flash Before Sketch Upload* must stay **off**, or the network and the Shelly pairing are lost on every upload.
- Pins are at the top of `devlr_timer.ino` (section 1, CONFIG). Knob direction: `ENC_REVERSE`. Buzzer module with a PNP transistor: `BUZZER_ACTIVE_LOW`.
- The maths (times, test strips, metronome) is in `timer_math.h` and is tested on the PC: `cd devlr_timer_test && make`.

Going back to the official firmware later keeps your settings and the Shelly pairing (both live in the ESP32's NVS).

## First boot and the network
- The timer makes its own Wi-Fi network on first boot: `devlr-timer-XXXX` + a random 16-character password, kept in NVS.
- **For development**, with a Shelly that already knows another network: copy `secrets.example.h` to `secrets.h` (it is in `.gitignore`) and put that network's name and password there before the first flash.
- Shelly: Gen2/3 (Plug M Gen3 is the tested one) or Gen1. Pair it with `PAir` in the settings (`SEtt.`).

## Serial
115200 baud. The log shows the network, the Shelly and every exposure. `VERSION` answers with the firmware version (`FW:<n>`) and the hardware revision it is built for (`HW:<n>`, see [`docs/hardware-revisions.md`](../docs/hardware-revisions.md)).
