# DEVLR Timer

An f-stop timer for the darkroom enlarger, with test strips, burn / dodge in stops, a seconds mode and a wireless lamp switch (a Shelly smart plug). The official firmware also runs Devlr film-development recipes.

![DEVLR Timer](images/timer_assembled.jpg)

More on the timer, and the firmware flasher: **[devlr.app/timer](https://devlr.app/timer)**

## What's here

| | |
|---|---|
| [`cad/devlr-timer-plates.3mf`](cad/devlr-timer-plates.3mf) | Bambu Studio project, ready to print (A1 mini, two plates: black and white PLA; other colours work too) |
| [`cad/stl/`](cad/stl/) | The same parts as single STLs, each with a JPG preview |
| [`docs/build-guide.md`](docs/build-guide.md) | Printing, wiring, flashing and assembly |
| [`docs/manual-en.pdf`](docs/manual-en.pdf) | User manual (A5) |
| [`docs/quick-reference-a6-en.pdf`](docs/quick-reference-a6-en.pdf) | Quick-reference card (A6) |
| [`docs/lamp-calibration.md`](docs/lamp-calibration.md) | Calibrating the lamp lag (`LAG`) |
| [`firmware/`](firmware/) | Timer firmware source, for your own changes (f-stops, seconds, test strips, Shelly; no film mode) |

## Firmware

The easiest way is the **official firmware**, flashed from the browser at [devlr.app/timer](https://devlr.app/timer) (Chrome or Edge, USB-C cable). It includes everything, film mode too.

The source in [`firmware/`](firmware/) is there if you want to change pins or adapt the timer to other parts. It builds the timer without film mode (film mode is in the official firmware only). See [`firmware/README.md`](firmware/README.md).

## Licence

Free for personal, non-commercial use. Design files and documentation: [CC BY-NC-SA 4.0](LICENSE). Firmware source: [PolyForm Noncommercial 1.0.0](firmware/LICENSE.md). If you build one and like it, you can pay what you want at [buymeacoffee.com/devlr](https://buymeacoffee.com/devlr).
