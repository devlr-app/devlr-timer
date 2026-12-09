# DEVLR Timer: hardware revisions

Revisions are listed newest first. Build the **latest** one: older revisions have known problems with the current firmware (see the errata below).

A new revision is counted only when a change matters to the firmware or to the person using the timer. So far that has always been the key row on the face. Smaller changes to the print files (engraved marks, the knob, the feet, the jack hole, the encoder module) keep the same revision number. The firmware reports the revision it is built for: `"hw"` in the Bluetooth status, `HW:<n>` in the answer to `VERSION` on the USB serial port, and in the device info on devlr.app.

| Revision | Name on devlr.app | Date | Key row (left to right) | Status |
|---|---|---|---|---|
| **3** | **DEVLR Timer v3** | 2026-11-27 | RESET · FOCUS · MODE · M · A · START | **latest** |
| 2 | DEVLR Timer v2 | 2026-11-18 | RESET · (none) · MODE · M · A · (none) · START | discontinued |
| 1 | DEVLR Timer v1 | 2026-11-12 | CNT and F/S keys (first boxes) | end of life |

- **latest:** the current print files and firmware. Build this one.
- **discontinued:** no longer made. The current firmware still runs on it, with the problems listed below. Don't build it.
- **end of life:** the current firmware doesn't match its keys. Don't build it.

## Errata

### Revision 3
No known problems.

### Revision 2 (discontinued, don't build)
- **No FOCUS key.** From firmware 2 (27 Nov 2026) focus moved from START held to its own key on S2, which this box doesn't have. With the current firmware it has no focus, no room light (FOCUS held 1 s) and no sound on / off (RESET + FOCUS).
- Fix: reprint the case and the keys from the current files (revision 3). The electronics and the wiring are the same.

### Revision 1 (end of life, don't build)
- **Old key row.** Its keys (CNT and F/S) are the first firmware's. From firmware 2 the keys mean other things, so the engraved marks no longer match and some functions can't be reached.
- Only the first firmware fits it, and that firmware was never published.
- Fix: reprint the case and the keys from the current files (revision 3). The modules are the same; check the wiring against the [build guide](build-guide.md).
