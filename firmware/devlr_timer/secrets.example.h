// Copy to secrets.h (not in git) to give the timer a fixed network during development, e.g. the one your
// Shelly already knows. Without secrets.h the timer makes its own network on first boot:
// "devlr-timer-XXXX" + a random 16-digit password, kept in NVS (that's what a sold unit does; SEtt. > nEt shows it).
// Never flash a timer for someone else with secrets.h in place: it would join your network, and every such timer
// would share it (two timers in one darkroom would fight over the Shellys).
// Only used when NVS has no network yet; to change it later: erase flash (Tools > Erase All Flash).
#define DEVLR_AP_SSID "my-timer-network"
#define DEVLR_AP_PASS "at-least-8-characters"
