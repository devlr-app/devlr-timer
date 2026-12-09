// Devlr Timer firmware — f-stop enlarger timer on an ESP32-C3 SuperMini
// TM1638 LED&KEY panel, HW-040 encoder (the knob), KS0019 passive buzzer, sustain-pedal jack, light plate,
// and Shelly plugs switched over the timer's own WiFi network (SoftAP): the enlarger, and optionally the safelight.
// Needs ESP32 Arduino core 3.x. Wiring: docs/build-guide.md
//
// One file in sections, like the Rotator's firmware (a section only uses what the sections above declare):
//   1. CONFIG    pins, timings, limits
//   2. STATE     settings (NVS), what the timer is doing
//   3. SOUND     note tables + non-blocking player (same engine and family of sounds as the Rotator)
//   4. PANEL     TM1638 driver, 7-segment font, LEDs, light plate
//   5. INPUTS    encoder (interrupt, with speed), knob button, pedal, panel keys
//   6. SHELLY    own network (SoftAP), Shelly RPC (Gen2/3, Gen1 fallback), link check, pairing, safelight
//   7. TIMER     exposures, test strips, metronome, focus
//   8. UI        modes and the mode list, views, setup, RA-4, what each key does
//   8b. FILM     film mode: keys, knob, sounds, NVS and Serial for film_core.h  } in film_mode_ui.h (with
//   8c. BLE      film mode's radio: the Rotator's service; commands shared with  }  film_mode.h at the top);
//                Serial. In this source they are stubs (FILM_MODE 0): film mode is in the official
//                firmware only (devlr.app/timer).
//   9. DISPLAY   what each state shows
//  10. MAIN      setup() and loop()
//
// fw 1 (17 Nov 2026): first ESP32-C3 version.
// fw 2 (19 Nov 2026, step 1 of film-mode-spec §11): keys RESET | MODE · M · A | START (the Rotator lid's layout),
//   mode list like the Rotator's recipe screen (RESET up a level, knob chooses, START goes in), seconds mode,
//   MODE views, RESET in levels, focus, the safelight Shelly, pairing in setup.
// fw 2 step 2 (19 Nov 2026): film mode (`FiLM` in the list), a copy of the Rotator's recipe screen, step screen,
//   sounds and commands (film_core.h), plus agitation prompts. Recipes come over Serial for now (same commands
//   as the app's; `DEMO` loads two test recipes).
// fw 2 step 3 (19 Nov 2026): one radio per mode (film-mode-spec §7): f-stops / seconds = WiFi SoftAP (Shelly),
//   film = Bluetooth with the Rotator's service, characteristics and commands (§8). Needs the partition scheme
//   "Minimal SPIFFS (1.9MB APP with OTA)": 1.76 MB with Bluedroid. The NVS is at the same place, nothing is lost.
//   Not yet: OTA over BLE, flash encryption / Secure Boot.
// fw 2 step 4 (27 Nov 2026): Bluetooth PIN pairing (film_pair.h, film-mode-spec §8a, protocol level 11). Every
//   connection starts locked; new pairings only in the first 30 s of film mode, PIN "P 123456" on the display;
//   4 slots; setup `bLE` shows how many and clears them.

#include <WiFi.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <esp_wifi_ap_get_sta_list.h>
#include <esp_mac.h>
#include <esp_random.h>
#include "timer_math.h"
#include "film_mode.h"         // film mode (the Rotator's recipes + Bluetooth), or the public stub
#if !defined(TIMER_MATH_VERSION) || TIMER_MATH_VERSION < 2
#error "timer_math.h is an old copy: take the one from firmware/devlr_timer in the repo (the whole folder goes together)"
#endif
#if __has_include("secrets.h")
#include "secrets.h"          // optional, not in git: a fixed network for development (see secrets.example.h)
#endif

#define FW_VERSION 3
// The hardware revision this build is made for (docs/RELEASE.md, "Hardware revisions"). It counts only changes
// that matter to the firmware or the user (the key row so far): 1 = CNT / F-S keys, 2 = Rotator keys without
// FOCUS, 3 = FOCUS on S2. A constant: the firmware can't tell the boxes apart. Sent as "hw" in the status JSON
// and as HW:<n> after FW:<n> in the answer to VERSION.
#define HW_VERSION 3

// =================================================================================================
// 1. CONFIG
// =================================================================================================

// ---- pins (docs/build-guide.md) ------------------
#define TM_STB      7
#define TM_CLK      8          // = the SuperMini's blue LED (cover it)
#define TM_DIO      9          // 1 kOhm in series
#define BUZZER_PIN 10          // KS0019 S
#define LIGHT_PIN   6          // light plate: 2 red LEDs, 1 kOhm each
// 26 Nov: the light plate behind the key icons isn't fitted yet, so it is switched off: no LiGt in setup,
// GPIO 6 left alone (also the slow blink while focusing). true again once the two LEDs are on the board.
const bool LIGHT_PLATE = false;
#define ENC_A       3          // HW-040 CLK
#define ENC_B       4          // HW-040 DT
#define ENC_SW      5          // HW-040 SW
#define PEDAL_PIN   1          // jack tip (sleeve to GND)

// KS0019 transistor (marking on Q1): J3Y = NPN, beeps on HIGH -> false; 2TY = PNP, inverted -> true
const bool BUZZER_ACTIVE_LOW = true;   // 2 Dec: a low hum now and then with false = the coil powered at rest (PNP module); test: hum gone, beeps unchanged
const uint8_t BUZZER_LEDC_CH = 4;          // own LEDC channel (tone changes retune its timer)
const uint8_t LIGHT_LEDC_CH = 0;
const uint32_t LIGHT_PWM_HZ = 5000;
const uint8_t LIGHT_DUTY[] = { 0, 2, 5, 12, 30, 80 };      // light plate levels 0 (off) .. 5, of 255
const bool ENC_REVERSE = false;            // knob turns the wrong way? flip this
// HW-040 / EC11: a click (detent) every half quadrature cycle, at rest A=B=1 and at A=B=0 (19 Nov: with
// one step per full cycle only every 2nd click did anything). An encoder with one click per full cycle: false.
const bool ENC_HALF_CYCLE = true;

// ---- TM1638 keys (S1..S8 = bit 0..7), fw 2 = the Rotator lid's layout without arrows --------------
//   S1 RESET (up one level) | S2 — | S3 MODE ≡ · S4 M · S5 A | S6 — | START over S7/S8 (presses S7; S8 also taken)
const uint8_t KEY_RESET = 0x01;
const uint8_t KEY_MODE  = 0x04;
const uint8_t KEY_M     = 0x08;
const uint8_t KEY_A     = 0x10;
const uint8_t KEY_FOCUS = 0x02;      // 27 Nov: S2, the small round key between RESET and MODE
const uint8_t KEY_START = 0x40 | 0x80;
const uint8_t KEYS_USED = KEY_RESET | KEY_FOCUS | KEY_MODE | KEY_M | KEY_A | KEY_START;
const uint8_t LED_LINK = 0;                // LED 1 = enlarger Shelly link; LEDs 2-8 = the strips

// ---- timings -------------------------------------------------------------------------------------
const unsigned long LOOP_MS = 2;
const unsigned long KEY_SCAN_MS = 10;
const uint8_t KEY_RELEASE_SCANS = 3;       // a key counts as released once missing 3 scans in a row
const unsigned long PANEL_REFRESH_MS = 50;
const unsigned long KNOB_DEBOUNCE_MS = 20;
const unsigned long PEDAL_DEBOUNCE_MS = 30;
// 26 Nov: a sustain pedal can click twice in under a second (the spring), which started / stopped an
// exposure he didn't want (a stray 100-200 ms in the LAG test). After the pedal does something, it is deaf
// for this long. A real stop that soon is rare; RESET held or a knob press still stop at once.
const unsigned long PEDAL_LOCKOUT_MS = 600;
const unsigned long ROOM_HOLD_MS = 1000;   // FOCUS held this long, timer idle = room light (27 Nov; START no longer holds for focus)
const unsigned long RESET_HOLD_MS = 1000;  // RESET while something runs: hold this long to stop (as the Rotator)
const unsigned long VIEW_TIMEOUT_MS = 5000;
const unsigned long ILFORD_HOLD_MS = 1000; // film: knob held this long in a running wash = Ilford wash
const unsigned long KNOB_TAP_MAX_MS = 500; // knob tap = START / pedal only if let go within this
const unsigned long BASE_HOLD_MS = 1000;
const unsigned long BURN_HOLD_MS = 1000;   // f-stops: MODE held this long, idle = burn / dodge on / off   // f-stops: knob held this long = the time on the display becomes the base
const unsigned long POUR_REMIND_MS = 8000; // film: waiting for the pour, 2 cris every 8 s
const unsigned long FILM_PEEK_MS = 2000;   // film: knob tap while running shows the time left
const unsigned long SETUP_TIMEOUT_MS = 20000;
const unsigned long SAVE_DELAY_MS = 3000;  // the time is saved 3 s after the last change
const unsigned long CYCLES_SAVE_IDLE_MS = 60000;  // the lamp cycle count is saved after 1 min with the timer untouched
const unsigned long POLL_AFTER_INPUT_MS = 3000;  // no hello to a Shelly until the knob / keys have been still this long
const uint16_t HTTP_START_TIMEOUT_MS = 350;   // spec: no confirmation within ~300 ms = not started
const uint16_t HTTP_TIMEOUT_MS = 400;
// 26 Nov: a tungsten lamp loses ~tens of ms getting up to light on every start, so 10 exposures of 1 s
// are not one of 10 s — cumulative strips (each piece a start) and dodges in pieces come out light. LAG (setup)
// is added to every exposure, the Shelly's own timer included; measured on paper (README: "Measuring LAG").
const uint16_t LAG_MAX_MS = 500, LAG_STEP_MS = 10;   // 26 Nov: the test lamp measured ~280-370 ms (slow-motion video), so up to 500
const unsigned long END_OFF_MS = 300;      // after the local end, "off" once more (safety)
const unsigned long PAIR_SCAN_TIMEOUT_MS = 60000;
const unsigned long PAIR_JOIN_TIMEOUT_MS = 45000;
const uint8_t SOUND_QUEUE = 16;            // RA-4 readout queues up to 12 pips (F/S 1/12)

// ---- own network --------------------------------------------------------------------------------
const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_MASK(255, 255, 255, 0);
const uint8_t AP_CHANNEL = 6;
const IPAddress SHELLY_FACTORY_IP(192, 168, 33, 1);   // a Shelly's own (factory) network
const uint8_t SLOT_ENL = 0, SLOT_SAFE = 1, SLOT_ROOM = 2;   // Shelly slots: enlarger .2, safelight .3, room light .4 (26 Nov)


// =================================================================================================
// 2. STATE
// =================================================================================================

enum Mode : uint8_t { MODE_FSTOP = 0, MODE_SEC = 1, MODE_FILM = 2, MODE_COUNT };
// the mode list (Rotator: the recipe screen); the first items are the modes, in the same order
enum ListItem : uint8_t { LIST_FSTOP = 0, LIST_SEC, LIST_FILM, LIST_SETUP, LIST_COUNT };

struct Settings {
  uint8_t mode = MODE_FSTOP; // last mode used: power-on goes straight into it
  // f-stops
  int16_t idx = 0;           // exposure time (timer_math.h): 0 = the base time
  uint32_t baseT = BASE_DEFAULT;   // base time, tenths (MODE view 3, 19 Nov): the f-stop scale goes around it
  uint8_t fsDen = 3;         // F/S step 1/3
  uint8_t strips = 7;
  // seconds (own values, film-mode-spec §1.4b)
  uint32_t secT = 100;       // tenths: 10.0 s
  uint8_t secStepI = 1;      // SEC_STEPS index: 2 s
  uint8_t secStrips = 5;
  bool stripSingle = false;  // 25 Nov (as the Filmomat): false = InC (each strip adds to the last), true = SinG (each strip its whole time)
  // setup
  uint8_t bright = 1;        // TM1638 0..7 (0-1 is enough with the safelight)
  bool leds = true;          // 27 Nov: false = the 8 LEDs above the display always off (they can be too bright)
  bool rollLog = true;       // 27 Nov: film mode keeps a log of completed rolls for devlr.app (false = none)
  uint8_t light = 2;         // light plate 0..5
  bool metro = true;         // metronome during exposures
  bool clicks = false;       // knob clicks (always on in RA-4 mode)
  uint8_t pauseS = 3;        // auto test strip: seconds between strips
  bool ra4Peek = false;      // RA-4: knob tap shows the time for 1 s at minimum brightness
  uint8_t focMin = 5;        // focus switches itself off after this many minutes
  uint16_t lagMs = 0;        // 26 Nov: lamp lag, added to every exposure (see LAG below)
  bool safeFoc = true;       // safelight off while focusing
  bool safeExp = false;      // safelight off during every exposure
  bool ra4 = false;          // RA-4 mode (total darkness) — kept, so it never comes back on lit
  bool mute = false;
} cfg;

// Shelly slots: [0] enlarger (.2), [1] safelight (.3, optional), [2] room light (.4, optional, 26 Nov)
struct ShellySlot {
  IPAddress ip;
  uint8_t gen = 0;           // 0 = unknown, 1 = Gen1 (/relay), 2 = Gen2/3 (RPC)
  bool paired = false;       // has answered at some point
  bool ok = false;           // answering now
  uint8_t mac[6] = { 0 };    // 26 Nov: from /shelly, to see it on our network without asking it anything
  bool macKnown = false;
};
ShellySlot sh[3];
// fw 1 names for the enlarger, used by section 6
#define shellyIp     sh[SLOT_ENL].ip
#define shellyGen    sh[SLOT_ENL].gen
#define shellyPaired sh[SLOT_ENL].paired
#define linkOk       sh[SLOT_ENL].ok
bool safeOn = false;         // what the safelight was last told
// 26 Nov: M held 1 s switches the safelight off / on by hand (bulb engraved under M). Not kept: back on
// at power-up. The automatic rules (SF F, SF E, RA-4, film) still apply on top.
bool safeHandOff = false;
const unsigned long SAFE_HOLD_MS = 1000;
// 26 Nov ("when I finish a strip I like to switch the light on to look"): FOCUS held 1 s (27 Nov; was A) switches the room light
// (a third Shelly, .4) on / off. Never in RA-4 (and RA-4 switches it off); while it is on, START / the pedal are
// refused (`rooM`), so no exposure ever happens with the room lit. Its state at power-up is left as it is.
bool roomOn = false;
char apSsid[33] = "";
char apPass[65] = "";

Preferences prefs;
// Lamp switchings since the first boot (27 Nov 2026): every exposure and every focus is one cycle of the
// Shelly's relay (rated 10,000 at full load). Shown as `CYC` in the settings; never reset by the timer.
// Counted in RAM and saved only when the timer has been idle and untouched for CYCLES_SAVE_IDLE_MS (27 Nov:
// not one NVS write per cycle, 1 min idle, never in the way of the timer; losing a few cycles on a power cut
// doesn't matter). Saved before a restart too.
uint32_t lampCycles = 0;
uint32_t lampCyclesSaved = 0;        // what NVS holds
unsigned long lampCycleAt = 0;       // millis() of the last cycle

enum UiState : uint8_t { UI_IDLE, UI_VIEW, UI_LIST, UI_SETUP, UI_EXPOSING, UI_STRIP_WAIT, UI_FOCUS, UI_FILM };
UiState ui = UI_IDLE;

// test strip
char stripMode = 0;          // 0 = single exposure, 'M' = manual strip, 'A' = auto strip (armed)
bool stripRun = false;       // a strip is in progress
uint8_t stripN = 0, stripI = 0;
int8_t stripBelowN = 0;      // f-stop strips: how many go below the time on the display (LED bar position)
uint8_t stripEndMask = 0;    // the strip's LEDs, blinking 3 times when it is done (Filmomat)
// 2 Dec: test strips leave the LEDs dark (armed, running, the end blink): the display's bars already
// say it, and no extra light near the paper. The −3…+3 base scale and LED 1 stay. true = as before.
const bool STRIP_LEDS = false;
unsigned long stripEndUntil = 0;
// Burn / dodge (25 Nov; as the RH timers' "expose the difference"): MODE held 1 s. START exposes only what
// the place on the scale still needs. Above the base (b): T(+n) - base, always from the base (burns are
// independent). At / below it (d): the base exposure in pieces, lightest first: -2, then -1 covering the -2
// areas, then 0 covering both; burnDone = how much of the base the whole sheet already has.
bool burnOn = false;
uint32_t burnDone = 0;        // tenths of the base the sheet has had
uint32_t burnTarget = 0;      // the exposure running brings the sheet to this (0 = a burn, nothing to note)
uint32_t stripCum[STRIPS_MAX], stripInc[STRIPS_MAX];
unsigned long stripWaitStart = 0;

// exposure
unsigned long expStart = 0;  // millis() when the Shelly confirmed
long expMs = 0;
long beatAt = -1;            // next metronome beat (ms since expStart), -1 = none
BeatKind beatKind = BEAT_TICK;
unsigned long endOffAt = 0;  // pending safety "off" (0 = none)
unsigned long focusStart = 0;

// views, list, setup
uint8_t viewI = 0;           // 1 = step (F/S or seconds), 2 = number of strips, 3 = base time (f-stops), 4 = strip kind
uint8_t listI = 0;
uint8_t setupItem = 0;
uint8_t pairSlot = SLOT_ENL; // setup "PAir": which Shelly
// 26 Nov: setup is a list like the mode list — the knob moves through the items (name + value), a knob
// tap / START goes into one (the value blinks), the knob changes it, tap / START confirms, RESET puts it back
bool setupEdit = false;
unsigned long lastInputMs = 0;
const bool fine = false;     // f-stops fine mode (knob in half steps): removed 19 Nov, 1/6 F/S does the same
unsigned long saveAt = 0;    // pending NVS save of the time (0 = none)

// display
char flashTxt[12] = "";
unsigned long flashUntil = 0;
bool panelDirty = true;
unsigned long ra4PeekUntil = 0;

void flash(const char* txt, unsigned long ms) {
  strncpy(flashTxt, txt, sizeof(flashTxt) - 1);
  flashTxt[sizeof(flashTxt) - 1] = 0;
  flashUntil = millis() + ms;
  panelDirty = true;
}

void settingsSave() {
  prefs.begin("timer", false);
  prefs.putUChar("mode", cfg.mode);
  prefs.putShort("idx", cfg.idx);
  prefs.putULong("base", cfg.baseT);
  prefs.putUChar("fs", cfg.fsDen);
  prefs.putUChar("strips", cfg.strips);
  prefs.putULong("secT", cfg.secT);
  prefs.putUChar("secSt", cfg.secStepI);
  prefs.putUChar("secN", cfg.secStrips);
  prefs.putBool("strS", cfg.stripSingle);
  prefs.putUChar("bright", cfg.bright);
  prefs.putBool("leds", cfg.leds);
  prefs.putBool("rlog", cfg.rollLog);
  prefs.putUChar("light", cfg.light);
  prefs.putBool("metro", cfg.metro);
  prefs.putBool("clicks", cfg.clicks);
  prefs.putUChar("pause", cfg.pauseS);
  prefs.putBool("peek", cfg.ra4Peek);
  prefs.putUChar("foc", cfg.focMin);
  prefs.putUShort("lag", cfg.lagMs);
  prefs.putBool("sfoc", cfg.safeFoc);
  prefs.putBool("sexp", cfg.safeExp);
  prefs.putBool("ra4", cfg.ra4);
  prefs.putBool("mute", cfg.mute);
  prefs.end();
}

void lampCycleCount() {             // one more switching of the enlarger Shelly (saved later, lampCyclesTask)
  lampCycles++;
  lampCycleAt = millis();
}

void lampCyclesSave() {             // only if there is something new
  if (lampCycles == lampCyclesSaved) return;
  prefs.begin("cycles", false);
  if (prefs.putULong("n", lampCycles)) lampCyclesSaved = lampCycles;   // a failed write is tried again later
  prefs.end();
}

void settingsLoad() {
  prefs.begin("cycles", true); lampCycles = prefs.getULong("n", 0); prefs.end();
  lampCyclesSaved = lampCycles;
  prefs.begin("timer", true);
  cfg.mode = prefs.getUChar("mode", MODE_FSTOP);
  cfg.baseT = constrain(prefs.getULong("base", BASE_DEFAULT), BASE_MIN, BASE_MAX);
  cfg.idx = clampIdx(prefs.getShort("idx", 0), cfg.baseT);
  cfg.fsDen = prefs.getUChar("fs", 3);
  cfg.strips = prefs.getUChar("strips", 7);
  cfg.secT = prefs.getULong("secT", 100);
  cfg.secStepI = prefs.getUChar("secSt", 1);
  cfg.secStrips = prefs.getUChar("secN", 5);
  cfg.stripSingle = prefs.getBool("strS", false);
  cfg.bright = prefs.getUChar("bright", 1) & 7;
  cfg.leds = prefs.getBool("leds", true);
  cfg.rollLog = prefs.getBool("rlog", true);
  cfg.light = min<uint8_t>(prefs.getUChar("light", 2), 5);
  cfg.metro = prefs.getBool("metro", true);
  cfg.clicks = prefs.getBool("clicks", false);
  cfg.pauseS = constrain(prefs.getUChar("pause", 3), 1, 9);
  cfg.ra4Peek = prefs.getBool("peek", false);
  cfg.focMin = constrain(prefs.getUChar("foc", 5), 1, 10);
  cfg.lagMs = min<uint16_t>(prefs.getUShort("lag", 0), LAG_MAX_MS);
  cfg.safeFoc = prefs.getBool("sfoc", true);
  cfg.safeExp = prefs.getBool("sexp", false);
  cfg.ra4 = prefs.getBool("ra4", false);
  cfg.mute = prefs.getBool("mute", false);
  prefs.end();
  bool okDen = false;
  for (uint8_t i = 0; i < FS_COUNT; i++) okDen |= FS_DENS[i] == cfg.fsDen;
  if (!okDen) cfg.fsDen = 3;
  if (cfg.mode >= MODE_COUNT) cfg.mode = MODE_FSTOP;
  cfg.strips = constrain(cfg.strips, STRIPS_MIN, STRIPS_MAX);
  cfg.secStrips = constrain(cfg.secStrips, STRIPS_MIN, STRIPS_MAX);
  cfg.secT = constrain(cfg.secT, SEC_MIN, SEC_MAX);
  if (cfg.secStepI >= SEC_STEP_COUNT) cfg.secStepI = 1;
}

// =================================================================================================
// 3. SOUND
//
// Passive buzzer, square wave from LEDC, one note at a time. Same engine as the Rotator: a sound is a const
// table of notes; soundTask() moves to the next note by millis(), so nothing ever waits for a sound.
// Sounds are numbered 1-15 (timer) and 16-23 (film mode, official firmware).
// =================================================================================================

struct Note { uint16_t hz; uint16_t ms; };   // hz 0 = rest

enum SoundId : uint8_t {
  SND_NONE = 0,
  SND_BOOT,        // 1  power on
  SND_START,       // 2  exposure starts
  SND_STOP,        // 3  manual stop / abort
  SND_TICK,        // 4  metronome
  SND_TICK5,       // 4  metronome, every 5th second
  SND_PIP,         // 5  last 3 s
  SND_END,         // 6  end of exposure
  SND_CRI,         // 7  test strip: move the card
  SND_BELLS,       // 8  test strip finished
  SND_CLICK,       // 9  knob click
  SND_CLICK_STOP,  // 9  knob click on a whole stop
  SND_EDIT_IN,     // 10 edit: enter
  SND_EDIT_OK,     // 10 edit: confirm
  SND_RA4_ON,      // 11
  SND_RA4_OFF,     // 11
  SND_LINK_ON,     // 12 Shelly connected (also: pairing done)
  SND_LINK_OFF,    // 12 Shelly lost
  SND_ERROR,       // 13 refused
  SND_READ,        // 14 one pip of a RA-4 readout
  SND_UNMUTE,      // 15
  SND_RESET_HOLD,  // 16 RESET held to stop (as the Rotator's #8)
  SND_RESET_DONE,  // 17 RESET done (as the Rotator's #9)
  SND_POUR,        // film: end of step, pour the next (Rotator #4, 5 cris)
  SND_REMIND,      // film: still waiting for the pour, every 8 s (Rotator #5)
  SND_FILM_DONE,   // film: recipe done (Rotator #6, Devlr bells x3)
  SND_AGIT,        // film: agitation window, repeats while it is open (1047 Hz 100 ms on / 400 off)
  SND_ILFORD,      // film: Ilford wash accepted (Rotator #7)
  SND_COUNT
};

const Note N_BOOT[]   = { {1047, 90}, {1319, 90}, {1568, 90}, {2093, 200} };
const Note N_START[]  = { {1760, 70}, {0, 40}, {2349, 110} };
const Note N_STOP[]   = { {2349, 70}, {0, 40}, {1760, 110} };
const Note N_TICK[]   = { {2000, 12} };
const Note N_TICK5[]  = { {2637, 20} };
const Note N_PIP[]    = { {1568, 50} };
const Note N_END[]    = { {3136, 120}, {0, 50}, {2093, 220} };
const Note N_CRI[]    = { {2093, 45}, {2637, 45}, {3136, 45}, {2093, 45}, {2637, 45}, {3136, 45} };
const Note N_BELLS[]  = { {2093, 160}, {0, 90}, {2637, 160}, {0, 90}, {3136, 300} };
const Note N_CLICK[]  = { {2700, 8} };
const Note N_CLICK_STOP[] = { {3136, 15} };
const Note N_EDIT_IN[] = { {1760, 40} };
const Note N_EDIT_OK[] = { {1760, 50}, {2349, 70} };
const Note N_RA4_ON[]  = { {1568, 60}, {1047, 100} };
const Note N_RA4_OFF[] = { {1047, 60}, {1568, 100} };
const Note N_LINK_ON[] = { {1760, 50}, {2349, 70} };
const Note N_LINK_OFF[] = { {1397, 80}, {1047, 140} };
const Note N_ERROR[]  = { {880, 140}, {0, 60}, {880, 140} };
const Note N_READ[]   = { {1568, 60}, {0, 150} };
const Note N_UNMUTE[] = { {1568, 50}, {2093, 80} };
const Note N_RESET_HOLD[] = { {1000, 45} };
const Note N_RESET_DONE[] = { {1568, 70}, {1047, 120} };
// film mode: the Rotator's notes
#define CRI {2093, 45}, {2637, 45}, {3136, 45}, {2093, 45}, {2637, 45}, {3136, 45}
const Note N_POUR[]   = { CRI, {0, 450}, CRI, {0, 450}, CRI, {0, 450}, CRI, {0, 450}, CRI };
const Note N_REMIND[] = { CRI, {0, 250}, CRI };
#undef CRI
#define BELLS {2093, 160}, {0, 90}, {2637, 160}, {0, 90}, {3136, 300}, {0, 200}
const Note N_FILM_DONE[] = { BELLS, BELLS, BELLS,
                             {2093, 45}, {2637, 45}, {3136, 45}, {2093, 45}, {2637, 45}, {3136, 45},
                             {2093, 45}, {2637, 45}, {3136, 45}, {2093, 45}, {2637, 45}, {3136, 250} };
#undef BELLS
const Note N_AGIT[]   = { {1047, 100}, {0, 400} };
const Note N_ILFORD[] = { {2093, 50}, {2637, 50}, {3136, 120} };

struct SoundDef { const Note* notes; uint8_t n; };
#define SND(t) { t, (uint8_t)(sizeof(t) / sizeof(Note)) }
const SoundDef SOUNDS[SND_COUNT] = {
  { nullptr, 0 },
  SND(N_BOOT), SND(N_START), SND(N_STOP), SND(N_TICK), SND(N_TICK5), SND(N_PIP), SND(N_END), SND(N_CRI),
  SND(N_BELLS), SND(N_CLICK), SND(N_CLICK_STOP), SND(N_EDIT_IN), SND(N_EDIT_OK), SND(N_RA4_ON), SND(N_RA4_OFF),
  SND(N_LINK_ON), SND(N_LINK_OFF), SND(N_ERROR), SND(N_READ), SND(N_UNMUTE), SND(N_RESET_HOLD), SND(N_RESET_DONE),
  SND(N_POUR), SND(N_REMIND), SND(N_FILM_DONE), SND(N_AGIT), SND(N_ILFORD),
};
#undef SND

uint8_t sndQueue[SOUND_QUEUE];
uint8_t sndQLen = 0;
uint8_t sndCur = SND_NONE, sndNote = 0;
unsigned long sndNoteStart = 0;

void buzzerTone(uint16_t hz) {
  if (hz) ledcWriteTone(BUZZER_PIN, hz);
  else ledcWrite(BUZZER_PIN, 0);
}

void buzzerBegin() {                 // first thing in setup(): a PNP module must see HIGH at once
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LOW ? HIGH : LOW);
  ledcAttachChannel(BUZZER_PIN, 2000, 10, BUZZER_LEDC_CH);
  if (BUZZER_ACTIVE_LOW) ledcOutputInvert(BUZZER_PIN, true);
  buzzerTone(0);
}

void soundTask() {
  unsigned long now = millis();
  for (uint8_t guard = 0; guard < SOUND_QUEUE + 1; guard++) {
    if (sndCur == SND_NONE) {
      if (!sndQLen) return;
      sndCur = sndQueue[0];
      memmove(sndQueue, sndQueue + 1, --sndQLen);
      sndNote = 0;
      sndNoteStart = now;
      buzzerTone(SOUNDS[sndCur].notes[0].hz);
      return;
    }
    const SoundDef& d = SOUNDS[sndCur];
    if (now - sndNoteStart < d.notes[sndNote].ms) return;
    if (++sndNote < d.n) {
      sndNoteStart += d.notes[sndNote - 1].ms;       // no drift inside a tune
      buzzerTone(d.notes[sndNote].hz);
      return;
    }
    buzzerTone(0);
    sndCur = SND_NONE;
  }
}

bool soundBusy() { return sndCur != SND_NONE || sndQLen > 0; }

bool soundPending(uint8_t id) {      // playing now or already waiting in the queue
  if (sndCur == id) return true;
  for (uint8_t i = 0; i < sndQLen; i++) if (sndQueue[i] == id) return true;
  return false;
}

void soundPlay(uint8_t id) {
  if (cfg.mute || id == SND_NONE || id >= SND_COUNT || sndQLen >= SOUND_QUEUE) return;
  // 25 Nov: the knob held against the end of a range queued an error per click (340 ms each),
  // so the beeping went on for seconds after the knob stopped. One refusal at a time is enough.
  if (id == SND_ERROR && soundPending(id)) return;
  sndQueue[sndQLen++] = id;
  if (sndCur == SND_NONE) soundTask();
}

void soundStop() { sndQLen = 0; sndCur = SND_NONE; buzzerTone(0); }

// A sound that must be heard now (start, stop, beats): drops whatever is playing or queued
void soundNow(uint8_t id) { if (cfg.mute) return; soundStop(); soundPlay(id); }

void soundSetMute(bool m) {
  if (m == cfg.mute) return;
  if (m) soundStop();
  cfg.mute = m;
  settingsSave();
  if (!m) soundPlay(SND_UNMUTE);
  flash(m ? "Snd  OFF" : "Snd   on", 1200);
}

// =================================================================================================
// 4. PANEL — TM1638 (bit-banged, slow on purpose: DIO through 1 kOhm, board at ~4.3 V with 3.3 V logic)
// Segment bits: a=0x01 b=0x02 c=0x04 d=0x08 e=0x10 f=0x20 g=0x40 dp=0x80
// =================================================================================================

const uint8_t TM_SETUP_US = 3, TM_CLK_US = 4;
void tmStb(uint8_t v) { digitalWrite(TM_STB, v); delayMicroseconds(TM_CLK_US); }
void tmWrite(uint8_t b) {
  for (uint8_t i = 0; i < 8; i++) {
    digitalWrite(TM_DIO, (b >> i) & 1); delayMicroseconds(TM_SETUP_US);
    digitalWrite(TM_CLK, HIGH); delayMicroseconds(TM_CLK_US);
    digitalWrite(TM_CLK, LOW);
  }
  delayMicroseconds(TM_CLK_US);
}
void tmCommand(uint8_t c) { tmStb(LOW); tmWrite(c); tmStb(HIGH); }

uint8_t tmReadKeys() {               // S1..S8 = bit 0..7; 0xFF = no answer (no panel)
  uint8_t k[4];
  tmStb(LOW);
  tmWrite(0x42);
  pinMode(TM_DIO, INPUT_PULLUP);
  delayMicroseconds(TM_CLK_US);
  for (uint8_t b = 0; b < 4; b++) {
    uint8_t v = 0;
    for (uint8_t i = 0; i < 8; i++) {
      digitalWrite(TM_CLK, HIGH); delayMicroseconds(TM_CLK_US);
      if (digitalRead(TM_DIO)) v |= (1 << i);
      digitalWrite(TM_CLK, LOW); delayMicroseconds(TM_CLK_US);
    }
    k[b] = v;
  }
  pinMode(TM_DIO, OUTPUT);
  tmStb(HIGH);
  uint8_t raw = 0;
  for (uint8_t b = 0; b < 4; b++) {
    if (k[b] & ~0x11) return 0xFF;
    raw |= k[b] << b;
  }
  return raw;
}

void tmShow(const uint8_t seg[8], uint8_t leds) {
  tmCommand(0x40);
  tmStb(LOW);
  tmWrite(0xC0);
  for (uint8_t i = 0; i < 8; i++) { tmWrite(seg[i]); tmWrite((leds >> i) & 1); }
  tmStb(HIGH);
}

bool displayOn() { return !cfg.ra4 || (long)(ra4PeekUntil - millis()) > 0; }

void panelDisplayControl() {
  if (!displayOn()) tmCommand(0x80);                       // display + LEDs off
  else tmCommand(0x88 | (cfg.ra4 ? 0 : (cfg.bright & 7)));  // RA-4 peek: minimum brightness
}

void panelBegin() {
  pinMode(TM_STB, OUTPUT); pinMode(TM_CLK, OUTPUT); pinMode(TM_DIO, OUTPUT);
  digitalWrite(TM_STB, HIGH); digitalWrite(TM_CLK, LOW);
  uint8_t z[8] = { 0 };
  tmShow(z, 0);
  panelDisplayControl();
}

uint8_t segGlyph(char c) {           // same font as the Rotator
  switch (c) {
    case '0': return 0x3F; case '1': return 0x06; case '2': return 0x5B; case '3': return 0x4F;
    case '4': return 0x66; case '5': return 0x6D; case '6': return 0x7D; case '7': return 0x07;
    case '8': return 0x7F; case '9': return 0x6F;
    case 'A': case 'a': return 0x77; case 'B': case 'b': return 0x7C;
    case 'C': return 0x39; case 'c': return 0x58; case 'D': case 'd': return 0x5E;
    case 'E': case 'e': return 0x79; case 'F': case 'f': return 0x71; case 'G': case 'g': return 0x3D;
    case 'H': return 0x76; case 'h': return 0x74; case 'I': case 'i': return 0x30;
    case 'J': case 'j': return 0x1E; case 'K': case 'k': case 'X': case 'x': return 0x76;
    case 'M': case 'm': return 0x37;
    case 'L': case 'l': return 0x38; case 'N': case 'n': return 0x54;
    case 'O': return 0x3F; case 'o': return 0x5C; case 'P': case 'p': return 0x73;
    case 'Q': case 'q': return 0x67; case 'R': case 'r': return 0x50; case 'S': case 's': return 0x6D;
    case 'T': case 't': return 0x78; case 'U': case 'u': case 'V': case 'v': return 0x3E;
    case 'Y': case 'y': return 0x6E; case 'Z': case 'z': return 0x5B;
    case '-': case '+': return 0x40; case '_': return 0x08;   // no +: 1+50 reads 1-50 (Rotator)
    case '\'': return 0x20; case '*': return 0x63;           // * = degree
    default: return 0x00;
  }
}

// Text into out[0..width): '.' lights the dp of the previous digit
uint8_t segRender(const char* txt, uint8_t* out, uint8_t width) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < width; i++) out[i] = 0;
  for (const char* p = txt; *p && (n < width || *p == '.'); p++) {
    if (*p == '.') { if (n > 0) out[n - 1] |= 0x80; continue; }
    if (*p == 'W' || *p == 'w') { out[n++] = 0x3E; if (n < width) out[n++] = 0x3E; continue; }   // W = UU (Rotator)
    out[n++] = segGlyph(*p);
  }
  return n;
}

// Tenths of a second, right-aligned in digits 4-7: " 9.5", "12.6", "126.0" (up to 999.9)
void renderTenths(uint8_t seg[8], uint32_t tenths) {
  if (tenths > 9999) tenths = 9999;
  char t[8];
  snprintf(t, sizeof(t), "%3lu.%lu", (unsigned long)(tenths / 10), (unsigned long)(tenths % 10));
  segRender(t, seg + 4, 4);
}

void lightApply() {
  if (!LIGHT_PLATE) return;
  uint8_t lvl = cfg.ra4 ? 0 : cfg.light;
  ledcWrite(LIGHT_PIN, LIGHT_DUTY[lvl]);
}

// =================================================================================================
// 5. INPUTS
// =================================================================================================

// ---- encoder: quadrature state machine on both edges; one step per click (rest at A=B=1 and A=B=0) --
volatile uint8_t encState = 3;
volatile int8_t encAcc = 0;
volatile int16_t encSteps = 0;
const int8_t QDEC[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
void IRAM_ATTR encISR() {
  uint32_t in = REG_READ(GPIO_IN_REG);          // direct register read: fast and IRAM-safe
  uint8_t s = (((in >> ENC_A) & 1) << 1) | ((in >> ENC_B) & 1);
  uint8_t idx = ((encState & 3) << 2) | s;
  if ((encState & 3) == s) return;
  encAcc += QDEC[idx];
  encState = s;
  if (s == 3 || (ENC_HALF_CYCLE && s == 0)) {   // a click: 2 transitions since the last one (4 for full-cycle encoders)
    if (encAcc >= 2) encSteps++;
    else if (encAcc <= -2) encSteps--;
    encAcc = 0;
  }
}
int16_t encTake() {
  noInterrupts();
  int16_t s = encSteps;
  encSteps = 0;
  interrupts();
  return ENC_REVERSE ? -s : s;
}
unsigned long knobLastStepMs = 0;   // speed: time between clicks (seconds mode accelerates)
uint32_t knobDt = 1000;             // ms since the click before this one (set by knobTurn)

// ---- knob button ----------------------------------------------------------------------------------
bool knobDown = false;              // debounced
unsigned long knobChangeAt = 0, knobDownAt = 0;
bool knobRaw = false;
bool knobTurned = false;            // turned while held: no tap
bool knobUsed = false;              // the press already did something (stop, focus off)

// ---- pedal ----------------------------------------------------------------------------------------
bool pedalRest = HIGH;              // level at rest, read at boot (NO or NC pedal, or none)
bool pedalDown = false, pedalRaw = false;
unsigned long pedalChangeAt = 0;

// ---- panel keys -----------------------------------------------------------------------------------
uint8_t keysStable = 0, keysRaw = 0;
uint8_t keyMissing[8] = { 0 };
unsigned long keyDownAt[8] = { 0 };
bool panelPresent = false;
// combinations
bool modeCombo = false;             // something else was pressed while MODE was down: no MODE tap on release
uint8_t maSeen = 0;                 // M / A seen down since the first of them went down (both = RA-4)
bool startUsed = false;             // this START press already did something (stop, focus, next strip)
unsigned long startDownAt = 0;
bool resetHeld = false;             // RESET down while something runs (1 s hold to stop)
bool resetUsed = false;
bool focusUsed = false;             // this FOCUS press already did something (sound combo, room light)

// =================================================================================================
// 6. SHELLY
//
// The timer makes its own network; the Shelly joins it (fixed IP). Gen2/3 RPC (Switch.Set with
// toggle_after: the Shelly times the exposure itself) or, for an older Gen1 plug, /relay/0?timer=.
// =================================================================================================

HTTPClient http;
WiFiClient httpClient;

// GET http://ip/path; true on HTTP 200 (body in *body if given)
bool httpGet(IPAddress ip, const char* path, uint16_t timeoutMs, String* body = nullptr) {
  http.setConnectTimeout(timeoutMs);
  http.setTimeout(timeoutMs);
  if (!http.begin(httpClient, ip.toString(), 80, path)) return false;
  int code = http.GET();
  bool ok = code == 200;
  if (ok && body) *body = http.getString();
  http.end();
  return ok;
}

bool httpPost(IPAddress ip, const char* path, const String& json, uint16_t timeoutMs, String* body = nullptr) {
  http.setConnectTimeout(timeoutMs);
  http.setTimeout(timeoutMs);
  if (!http.begin(httpClient, ip.toString(), 80, path)) return false;
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(json);
  bool ok = code == 200;
  if (ok && body) *body = http.getString();
  http.end();
  return ok;
}

// "gen": 2/3/4 in /shelly = RPC; Gen1 has no "gen"
// mac (optional): the "mac" of /shelly ("E4B3233378B4"), its Wi-Fi station address
bool parseMac(const String& b, uint8_t mac[6]) {
  int i = b.indexOf("\"mac\"");
  if (i < 0) return false;
  i = b.indexOf('"', i + 5);
  if (i < 0) return false;
  uint8_t n = 0;
  for (int k = i + 1; k < (int)b.length() && n < 12; k++) {
    char c = b[k];
    int v = (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? c - 'a' + 10 : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1;
    if (v < 0) { if (c == ':') continue; break; }
    if (n % 2 == 0) mac[n / 2] = v << 4; else mac[n / 2] |= v;
    n++;
  }
  return n == 12;
}

uint8_t shellyDetect(IPAddress ip, uint16_t timeoutMs, uint8_t* mac = nullptr, bool* macOk = nullptr) {
  String b;
  if (!httpGet(ip, "/shelly", timeoutMs, &b)) return 0;
  if (mac && macOk) *macOk = parseMac(b, mac);
  return b.indexOf("\"gen\"") >= 0 ? 2 : 1;
}

bool shellyOn(uint32_t ms) {        // the Shelly times it: on for `ms` (to the millisecond since LAG, 26 Nov)
  char path[80];
  String b;
  if (shellyGen == 1) {
    snprintf(path, sizeof(path), "/relay/0?turn=on&timer=%lu.%03lu", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
    return httpGet(shellyIp, path, HTTP_START_TIMEOUT_MS, &b) && b.indexOf("\"ison\":true") >= 0;
  }
  snprintf(path, sizeof(path), "/rpc/Switch.Set?id=0&on=true&toggle_after=%lu.%03lu", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
  return httpGet(shellyIp, path, HTTP_START_TIMEOUT_MS, &b) && b.indexOf("was_on") >= 0;
}

bool shellyOff() {
  return httpGet(shellyIp, shellyGen == 1 ? "/relay/0?turn=off" : "/rpc/Switch.Set?id=0&on=false", HTTP_TIMEOUT_MS);
}

void linkSet(bool ok) {
  if (ok == linkOk) return;
  linkOk = ok;
  if (ok && !shellyPaired) {
    shellyPaired = true;
    prefs.begin("shelly", false); prefs.putBool("paired", true); prefs.end();
  }
  soundPlay(ok ? SND_LINK_ON : SND_LINK_OFF);
  Serial.println(ok ? "Shelly linked" : "Shelly lost");
  panelDirty = true;
}

void shellySaveAddr() {
  prefs.begin("shelly", false);
  prefs.putULong("ip", (uint32_t)shellyIp);
  prefs.putUChar("gen", shellyGen);
  prefs.end();
}

// The Shelly isn't answering at its address: look for it among the stations of our network
bool shellyFind() {
  wifi_sta_list_t sta;
  wifi_sta_mac_ip_list_t ips;
  if (esp_wifi_ap_get_sta_list(&sta) != ESP_OK || esp_wifi_ap_get_sta_list_with_ip(&sta, &ips) != ESP_OK) return false;
  for (int i = 0; i < ips.num; i++) {
    IPAddress ip(ips.sta[i].ip.addr);
    if ((uint32_t)ip == 0 || ip == shellyIp || ip == sh[SLOT_SAFE].ip || ip == sh[SLOT_ROOM].ip) continue;
    uint8_t g = shellyDetect(ip, HTTP_TIMEOUT_MS);
    if (g) {
      shellyIp = ip; shellyGen = g;
      shellySaveAddr();
      Serial.print("Shelly found at "); Serial.println(ip);
      return true;
    }
  }
  return false;
}

// 26 Nov ("ShLY" while the Shelly was fine; START worked even when "lost"): no more questions every few
// seconds. They blocked the timer up to HTTP_TIMEOUT_MS and the Shelly often answers later than that, though it
// is there. Now:
//  - the Shelly says who it is ONCE (hello: /shelly gives its generation and its MAC) when it joins / after a
//    refusal, while the timer is quiet;
//  - from then on "linked" = its MAC is among the stations of our network (asked of the Wi-Fi driver: costs
//    nothing, no traffic), lost after LINK_GONE_MS away;
//  - START still checks for itself: refused at once if the Shelly doesn't confirm, and then hello again.
// Without a MAC (an old Shelly that doesn't give one) "there" = anybody on our network.
void slotSave(uint8_t slot);         // section 6b
void safeApply(bool force = false);
const unsigned long LINK_TICK_MS = 1000, LINK_GONE_MS = 3000, HELLO_RETRY_MS = 5000;

bool stationHere(const uint8_t mac[6]) {
  wifi_sta_list_t sta;
  if (esp_wifi_ap_get_sta_list(&sta) != ESP_OK) return false;
  for (int i = 0; i < sta.num; i++) if (memcmp(sta.sta[i].mac, mac, 6) == 0) return true;
  return false;
}

bool slotHere(uint8_t slot) {
  ShellySlot& s = sh[slot];
  return s.macKnown ? stationHere(s.mac) : WiFi.softAPgetStationNum() > 0;
}

// Asks the Shelly of `slot` who it is (blocks up to HTTP_TIMEOUT_MS, more if the enlarger has to be looked for)
bool slotHello(uint8_t slot) {
  ShellySlot& s = sh[slot];
  if (WiFi.softAPgetStationNum() == 0) return false;
  uint8_t mac[6];
  bool macOk = false;
  uint8_t g = shellyDetect(s.ip, HTTP_TIMEOUT_MS, mac, &macOk);
  if (!g && slot == SLOT_ENL && shellyFind()) g = shellyDetect(s.ip, HTTP_TIMEOUT_MS, mac, &macOk);
  if (!g) { Serial.printf("Shelly %s: no answer to hello\n", slot == SLOT_ENL ? "enlarger" : "safelight"); return false; }
  if (g != s.gen) { s.gen = g; if (slot == SLOT_ENL) shellySaveAddr(); else slotSave(SLOT_SAFE); }
  s.macKnown = macOk && stationHere(mac);           // the MAC it gives must be one of our stations
  if (s.macKnown) memcpy(s.mac, mac, 6);
  Serial.printf("Shelly %s: hello, gen %u, %s\n", slot == SLOT_ENL ? "enlarger" : "safelight", g,
                s.macKnown ? "watched by its MAC" : "no MAC: any station counts");
  return true;
}

// Every LINK_TICK_MS: presence from the Wi-Fi driver; hello only when not linked and the timer is quiet
void linkTask(bool quiet) {
  static unsigned long lastTick = 0, enlAway = 0, safeAway = 0, enlHello = 0, safeHello = 0;
  unsigned long now = millis();
  if (now - lastTick < LINK_TICK_MS) return;
  lastTick = now;

  if (linkOk) {
    if (slotHere(SLOT_ENL)) enlAway = 0;
    else if (!enlAway) enlAway = now;
    else if (now - enlAway >= LINK_GONE_MS) { enlAway = 0; linkSet(false); }
  } else if (quiet && WiFi.softAPgetStationNum() > 0 && now - enlHello >= HELLO_RETRY_MS) {
    enlHello = now;
    if (slotHello(SLOT_ENL)) linkSet(true);
  }

  // room light (26 Nov): ask once what it is, so a light left on blocks START from the start
  static bool roomKnown = false;
  static unsigned long roomAsk = 0;
  ShellySlot& r = sh[SLOT_ROOM];
  if (r.paired && !roomKnown && quiet && WiFi.softAPgetStationNum() > 0 && now - roomAsk >= HELLO_RETRY_MS) {
    roomAsk = now;
    if (!r.gen) r.gen = shellyDetect(r.ip, HTTP_TIMEOUT_MS);
    String b;
    if (r.gen && httpGet(r.ip, r.gen == 1 ? "/relay/0" : "/rpc/Switch.GetStatus?id=0", HTTP_TIMEOUT_MS, &b)) {
      roomKnown = true;
      roomOn = b.indexOf(r.gen == 1 ? "\"ison\":true" : "\"output\":true") >= 0;
      Serial.printf("Shelly room: light %s\n", roomOn ? "on" : "off");
    }
  }

  ShellySlot& s = sh[SLOT_SAFE];
  if (!s.paired) return;
  if (s.ok) {
    if (slotHere(SLOT_SAFE)) safeAway = 0;
    else if (!safeAway) safeAway = now;
    else if (now - safeAway >= LINK_GONE_MS) { safeAway = 0; s.ok = false; flash("SAFE", 1000); soundPlay(SND_LINK_OFF); }
  } else if (quiet && WiFi.softAPgetStationNum() > 0 && now - safeHello >= HELLO_RETRY_MS) {
    safeHello = now;
    if (slotHello(SLOT_SAFE)) { s.ok = true; safeApply(true); }   // back: set it as it should be
  }
}

void networkLoad() {
  prefs.begin("shelly", true);
  shellyIp = IPAddress(prefs.getULong("ip", (uint32_t)IPAddress(192, 168, 4, 2)));
  shellyGen = prefs.getUChar("gen", 0);
  shellyPaired = prefs.getBool("paired", false);
  prefs.end();

  prefs.begin("net", false);
  String s = prefs.getString("ssid", ""), p = prefs.getString("pass", "");
  if (s.length() == 0 || p.length() < 8) {
#if defined(DEVLR_AP_SSID) && defined(DEVLR_AP_PASS)
    s = DEVLR_AP_SSID; p = DEVLR_AP_PASS;                  // development: a known network (secrets.h)
#else
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    char b[33];
    snprintf(b, sizeof(b), "devlr-timer-%02X%02X", mac[4], mac[5]);
    s = b;
    const char* abc = "abcdefghijkmnpqrstuvwxyz23456789";   // no l/o/0/1
    p = "";
    for (uint8_t i = 0; i < 16; i++) p += abc[esp_random() % 32];
#endif
    prefs.putString("ssid", s);
    prefs.putString("pass", p);
  }
  prefs.end();
  strncpy(apSsid, s.c_str(), sizeof(apSsid) - 1);
  strncpy(apPass, p.c_str(), sizeof(apPass) - 1);
}

// 26 Nov ("ShLY" now and then): log the stations joining / leaving our network, with the reason, so the
// serial monitor shows whether the Shelly drops off the Wi-Fi or only answers late
void wifiEvent(arduino_event_id_t ev, arduino_event_info_t info) {
  if (ev == ARDUINO_EVENT_WIFI_AP_STACONNECTED) {
    const uint8_t* m = info.wifi_ap_staconnected.mac;
    Serial.printf("WiFi: station %02X:%02X:%02X:%02X:%02X:%02X joined\n", m[0], m[1], m[2], m[3], m[4], m[5]);
  } else if (ev == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) {
    const uint8_t* m = info.wifi_ap_stadisconnected.mac;
    Serial.printf("WiFi: station %02X:%02X:%02X:%02X:%02X:%02X left (reason %u)\n", m[0], m[1], m[2], m[3], m[4], m[5],
                  (unsigned)info.wifi_ap_stadisconnected.reason);
  }
}

void networkBegin() {
  WiFi.persistent(false);
  WiFi.onEvent(wifiEvent);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  WiFi.softAP(apSsid, apPass, AP_CHANNEL, 0, 4);
  WiFi.setSleep(false);                                    // latency: no power save on the AP
  // 26 Nov: tried 8.5 dBm (the C3 SuperMini's usual cure for flaky Wi-Fi): the Shelly could no longer find the
  // network at all, so back to the default power
  // 26 Nov (to check it): no PMF (802.11w) on our network. The Shelly's protected management frames come
  // with a reserved bit set ("CCMP mgmt frame ... used non-zero reserved bit") and are dropped, which may be
  // what drops it off now and then. The network stays WPA2-encrypted. IDF 5: only between config and start.
  esp_wifi_stop();
  esp_err_t pmf = esp_wifi_disable_pmf_config(WIFI_IF_AP);
  esp_wifi_start();
  Serial.printf("WiFi: PMF off (%s)\n", pmf == ESP_OK ? "ok" : esp_err_to_name(pmf));
  http.setReuse(false);
  Serial.print("Network "); Serial.println(apSsid);
}

// ---- the safelight Shelly (slot 1, .3; optional, film-mode-spec §1.7) -------------------------------
const char* slotNs(uint8_t slot) { return slot == SLOT_ENL ? "shelly" : slot == SLOT_SAFE ? "safe" : "room"; }

void safeLoad() {                    // the optional Shellys: safelight (.3) and room light (.4)
  for (uint8_t slot = SLOT_SAFE; slot <= SLOT_ROOM; slot++) {
    prefs.begin(slotNs(slot), true);
    sh[slot].ip = IPAddress(prefs.getULong("ip", (uint32_t)IPAddress(192, 168, 4, slot + 2)));
    sh[slot].gen = prefs.getUChar("gen", 0);
    sh[slot].paired = prefs.getBool("paired", false);
    prefs.end();
  }
}

void slotSave(uint8_t slot) {
  prefs.begin(slotNs(slot), false);
  prefs.putULong("ip", (uint32_t)sh[slot].ip);
  prefs.putUChar("gen", sh[slot].gen);
  prefs.putBool("paired", sh[slot].paired);
  prefs.end();
}

bool safeSend(bool on) {
  ShellySlot& s = sh[SLOT_SAFE];
  if (!s.paired || !s.gen) return false;
  const char* p = s.gen == 1 ? (on ? "/relay/0?turn=on" : "/relay/0?turn=off")
                             : (on ? "/rpc/Switch.Set?id=0&on=true" : "/rpc/Switch.Set?id=0&on=false");
  bool ok = httpGet(s.ip, p, HTTP_TIMEOUT_MS);
  if (!ok && s.ok) { s.ok = false; flash("SAFE", 1000); soundPlay(SND_LINK_OFF); }
  if (ok) s.ok = true;
  return ok;
}

bool roomSend(bool on) {             // the room light Shelly: on / off (blocks up to HTTP_TIMEOUT_MS)
  ShellySlot& s = sh[SLOT_ROOM];
  if (!s.paired) return false;
  if (!s.gen) s.gen = shellyDetect(s.ip, HTTP_TIMEOUT_MS);
  if (!s.gen) return false;
  const char* p = s.gen == 1 ? (on ? "/relay/0?turn=on" : "/relay/0?turn=off")
                             : (on ? "/rpc/Switch.Set?id=0&on=true" : "/rpc/Switch.Set?id=0&on=false");
  bool ok = httpGet(s.ip, p, HTTP_START_TIMEOUT_MS);
  s.ok = ok;
  if (ok) roomOn = on;
  return ok;
}

// What the safelight should be now (RA-4 = total darkness; focus / exposure as set in setup)
bool safeWanted();
void safeApply(bool force) {
  if (!sh[SLOT_SAFE].paired) return;
  bool want = safeWanted();
  if (!force && want == safeOn) return;
  if (safeSend(want) || force) safeOn = want;
}

// ---- pairing (setup → PAir: EnL / SAFE) -------------------------------------------------------------
// A new (or reset) Shelly makes its own open network "shelly...". We join it as a station (our own network
// stays up), send it our network + the slot's fixed IP (WiFi.SetConfig), let it go, wait for it on our network,
// then switch its own network off. Spec: "Pairing / re-pairing" (fw 1) + film-mode-spec §1.3 / §1.7.
void uiPump();                      // section 10: keeps sound and display alive while pairing
bool pairCancel = false;
bool pairWait(unsigned long ms) {   // waits while keeping sound and display alive; false = cancelled (knob press)
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    uiPump();
    if (digitalRead(ENC_SW) == LOW) pairCancel = true;
    if (pairCancel) return false;
    delay(LOOP_MS);
  }
  return true;
}

bool pairShelly(uint8_t slot) {
  pairCancel = false;
  flash(slot == SLOT_ENL ? "PAir EnL" : slot == SLOT_SAFE ? "PAir SAF" : "PAirrooM", 600000);
  Serial.println("Pairing: looking for a Shelly network");
  WiFi.mode(WIFI_AP_STA);
  String target;
  unsigned long t0 = millis();
  while (target.length() == 0 && millis() - t0 < PAIR_SCAN_TIMEOUT_MS) {
    int n = WiFi.scanNetworks(false, false);
    int best = -1000;
    for (int i = 0; i < n; i++) {
      String s = WiFi.SSID(i);
      String l = s; l.toLowerCase();
      if (l.startsWith("shelly") && WiFi.encryptionType(i) == WIFI_AUTH_OPEN && WiFi.RSSI(i) > best) {
        best = WiFi.RSSI(i); target = s;
      }
    }
    WiFi.scanDelete();
    if (target.length() == 0 && !pairWait(1000)) break;
  }
  bool ok = false;
  IPAddress newIp(192, 168, 4, slot + 2);   // .2 enlarger, .3 safelight, .4 room light
  if (target.length()) {
    Serial.print("Pairing: joining "); Serial.println(target);
    WiFi.begin(target.c_str());
    unsigned long t1 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t1 < 15000 && pairWait(100)) {}
    uint8_t gen = WiFi.status() == WL_CONNECTED ? shellyDetect(SHELLY_FACTORY_IP, 2000) : 0;
    bool sent = false;
    if (gen >= 2) {
      String j = String("{\"config\":{\"sta\":{\"ssid\":\"") + apSsid + "\",\"pass\":\"" + apPass +
                 "\",\"enable\":true,\"ipv4mode\":\"static\",\"ip\":\"" + newIp.toString() +
                 "\",\"netmask\":\"255.255.255.0\",\"gw\":\"" + AP_IP.toString() + "\",\"nameserver\":\"" + AP_IP.toString() + "\"}}}";
      sent = httpPost(SHELLY_FACTORY_IP, "/rpc/WiFi.SetConfig", j, 3000);
      if (sent) httpGet(SHELLY_FACTORY_IP, "/rpc/Shelly.Reboot", 1000);    // applies it for sure
    } else if (gen == 1) {
      String path = String("/settings/sta?enabled=1&ssid=") + apSsid + "&key=" + apPass +
                    "&ipv4_method=static&ip=" + newIp.toString() + "&netmask=255.255.255.0&gateway=" + AP_IP.toString();
      sent = httpGet(SHELLY_FACTORY_IP, path.c_str(), 3000);
    }
    WiFi.disconnect(false, true);
    WiFi.mode(WIFI_AP);
    Serial.println(sent ? "Pairing: config sent, waiting for it on our network" : "Pairing: no answer from the Shelly");
    if (sent) {
      unsigned long t2 = millis();
      while (millis() - t2 < PAIR_JOIN_TIMEOUT_MS) {
        if (!pairWait(1000)) break;
        uint8_t g = shellyDetect(newIp, HTTP_TIMEOUT_MS);
        if (g) {
          sh[slot].ip = newIp; sh[slot].gen = g; sh[slot].paired = true;
          // its own network off: nobody else can get in
          if (g >= 2) httpPost(newIp, "/rpc/WiFi.SetConfig", "{\"config\":{\"ap\":{\"enable\":false}}}", 2000);
          else httpGet(newIp, "/settings/ap?enabled=0", 2000);
          slotSave(slot);
          ok = true;
          break;
        }
      }
    }
  }
  WiFi.mode(WIFI_AP);
  if (ok) {
    if (slot == SLOT_ENL) { linkOk = false; linkSet(true); }   // double beep
    else if (slot == SLOT_SAFE) { sh[SLOT_SAFE].ok = true; soundPlay(SND_LINK_ON); safeApply(true); }
    else { sh[SLOT_ROOM].ok = true; soundPlay(SND_LINK_ON); roomSend(false); }   // room light: paired, left off
    flash("PAir Good", 2500);
    Serial.println("Pairing: done");
  } else {
    soundPlay(SND_ERROR);
    flash("no  ShLY", 2500);
    Serial.println("Pairing: failed, previous Shelly kept");
  }
  return ok;
}

// =================================================================================================
// 7. TIMER
// =================================================================================================

bool metroOn() { return cfg.metro || cfg.ra4; }
bool inMode(uint8_t m) { return cfg.mode == m; }

// The time on the display, in tenths, for the current mode
uint32_t modeTenths() { return inMode(MODE_SEC) ? cfg.secT : idxToTenths(cfg.idx, cfg.baseT); }
uint8_t modeStrips() { return inMode(MODE_SEC) ? cfg.secStrips : cfg.strips; }

bool safeWanted() {
  if (safeHandOff) return false;                     // switched off by hand (M held)
  if (cfg.ra4 || inMode(MODE_FILM)) return false;   // film: developed in the dark (decided 19 Nov)
  if (ui == UI_FOCUS && cfg.safeFoc) return false;
  if ((ui == UI_EXPOSING || ui == UI_STRIP_WAIT) && cfg.safeExp) return false;
  return true;
}

bool linkReady() {                  // there is an enlarger Shelly to talk to (detects it if needed)
  if (WiFi.softAPgetStationNum() == 0) return false;
  if (!shellyGen) {
    shellyGen = shellyDetect(shellyIp, HTTP_TIMEOUT_MS);
    if (!shellyGen) shellyFind();
  }
  return shellyGen != 0;
}

void refuseNoLink() {
  soundPlay(SND_ERROR);
  flash(shellyPaired ? "no  LinK" : "no  ShLY", 1500);
  linkSet(false);
}

// Starts one exposure of `tenths`; false (and the refusal sound) if the Shelly didn't confirm
bool exposureStart(uint32_t tenths) {
  endOffAt = 0;                     // a pending safety "off" must not cut this exposure
  if (!linkReady()) { refuseNoLink(); return false; }
  uint32_t ms = tenths * 100 + cfg.lagMs;   // + the lamp's lag (LAG, 0 = none)
  if (!shellyOn(ms)) {
    shellyOff();                    // in case it did switch on and only the answer was lost
    refuseNoLink();
    return false;
  }
  expStart = millis();
  expMs = (long)ms;
  lampCycleCount();
  linkSet(true);
  ui = UI_EXPOSING;
  beatAt = metroOn() ? nextBeat(expMs, 0, &beatKind) : -1;
  soundNow(SND_START);
  safeApply();
  panelDirty = true;
  return true;
}

uint32_t burnTenths() {               // what START exposes now with burn on
  uint32_t t = idxToTenths(cfg.idx, cfg.baseT);
  if (cfg.idx > 0) return t - idxToTenths(0, cfg.baseT);
  return t > burnDone ? t - burnDone : 0;
}

void burnSet(bool on, bool sound) {
  burnOn = on;
  burnDone = 0;
  burnTarget = 0;
  if (sound) { soundPlay(on ? SND_EDIT_IN : SND_EDIT_OK); flash(on ? "bUrn" : "bUrn OFF", 900); }
  panelDirty = true;
}

// LED 1 linked (26 Nov: to tell it from the bar): a heartbeat — on, with a short off blink every 2.5 s.
// LEDs 2-8 are only ever steady or blinking evenly, so the rhythm says "link", even under the safelight.
const unsigned long LINK_BEAT_MS = 2500, LINK_BEAT_OFF_MS = 150;
bool linkBeat(unsigned long now) { return now % LINK_BEAT_MS >= LINK_BEAT_OFF_MS; }

// LED bar (25 Nov, copied from the Filmomat): LEDs 2-8 = -3 ... 0 ... +3, LED 5 = 0, engraved on the face.
// F-stop strips sit where they fall around the time on the display (0 = the middle strip, n even: one more
// above), so 7 strips = LEDs 2-8, 5 = 3-7, 3 = 4-6, 2 = 5-6; past +-3 (a strip shifted near 1 s / 999 s)
// they pile on the end LED. Seconds strips start at the time on the display: LEDs from 2 as before.
uint8_t barBit(int p) { return 1 << (4 + constrain(p, -3, 3)); }
uint8_t stripLedBit(uint8_t i, int below) { return inMode(MODE_SEC) ? 1 << (1 + i) : barBit((int)i - below); }
int stripBelowNow(uint8_t n) {
  if (inMode(MODE_SEC)) return 0;
  return stripsBelow(cfg.idx, fsStep(cfg.fsDen), n, idxMin(cfg.baseT), idxMax(cfg.baseT));
}

void stripEnd(bool completed) {
  stripRun = false;
  ui = UI_IDLE;
  if (completed) {
    soundPlay(SND_BELLS); flash("  donE", 2000);
    stripEndMask = 0;
    for (uint8_t i = 0; i < stripN; i++) stripEndMask |= stripLedBit(i, stripBelowN);
    stripEndUntil = millis() + 2100;   // all the strip's LEDs blink 3 times
  }
  stripI = 0;
  safeApply();
  panelDirty = true;
}

// Stops at once (START, knob, pedal, RESET held): lamp off
void exposureStop() {
  shellyOff();
  soundNow(SND_STOP);
  endOffAt = 0;
  if (burnTarget && ui == UI_EXPOSING) {   // a piece of the base stopped early: note what the sheet did get
    uint32_t got = (uint32_t)((millis() - expStart) / 100);
    burnDone = min(burnTarget, burnDone + got);
    burnTarget = 0;
  }
  if (stripRun) { stripEnd(false); flash("StoP", 1000); }
  else ui = UI_IDLE;
  safeApply();
  panelDirty = true;
}

void exposureEnded() {
  endOffAt = millis() + END_OFF_MS;  // the Shelly switched off on its own; "off" once more to be sure
  beatAt = -1;
  if (stripRun) {
    if (++stripI >= stripN) { stripEnd(true); return; }
    soundNow(SND_CRI);               // move the card
    ui = UI_STRIP_WAIT;
    stripWaitStart = millis();
  } else {
    soundNow(SND_END);
    ui = UI_IDLE;
    if (burnTarget) { burnDone = burnTarget; burnTarget = 0; }
    safeApply();
  }
  panelDirty = true;
}

// Test strip: plan it (f-stops: F/S apart; seconds: linear) and start the first strip
void stripBegin() {
  uint8_t n = modeStrips();
  bool ok = inMode(MODE_SEC) ? secStripPlan(cfg.secT, SEC_STEPS[cfg.secStepI], n, stripCum, stripInc)
                             : stripPlan(cfg.idx, cfg.fsDen, n, stripCum, stripInc, cfg.baseT);
  if (!ok) { soundPlay(SND_ERROR); flash("rAnGE", 1200); return; }
  // SinG (25 Nov, as the Filmomat's "Single"): every strip gets its whole time; the card covers all the paper
  // but the next strip each time, so nothing adds up
  if (cfg.stripSingle) for (uint8_t i = 0; i < n; i++) stripInc[i] = stripCum[i];
  stripN = n;
  stripI = 0;
  stripBelowN = stripBelowNow(n);
  stripRun = true;
  if (!exposureStart(stripInc[0])) stripEnd(false);
}

void stripNext() {
  if (!exposureStart(stripInc[stripI])) {
    ui = UI_STRIP_WAIT;              // no link: the strip waits where it was, the next START tries again
    stripWaitStart = millis();
  }
}

// ---- focus: the FOCUS key (S2, 27 Nov; was START held 1 s), timer idle (film-mode-spec §1.6) -------------
bool shellyFocusOn() {
  return httpGet(shellyIp, shellyGen == 1 ? "/relay/0?turn=on" : "/rpc/Switch.Set?id=0&on=true", HTTP_START_TIMEOUT_MS);
}
void focusStartNow() {
  if (cfg.ra4) { soundPlay(SND_ERROR); return; }
  if (!linkReady() || !shellyFocusOn()) { refuseNoLink(); return; }
  lampCycleCount();
  linkSet(true);
  ui = UI_FOCUS;
  focusStart = millis();
  soundPlay(SND_EDIT_IN);
  safeApply();
  panelDirty = true;
}
void focusEnd() {
  shellyOff();
  ui = UI_IDLE;
  soundPlay(SND_EDIT_OK);
  lightApply();
  safeApply();
  panelDirty = true;
}

void viewClose(bool sound);        // section 8
void refuse();
// START (on release when idle, so a hold can become focus), pedal (always at once)
void startGo() {
  switch (ui) {
    case UI_EXPOSING: exposureStop(); break;
    case UI_STRIP_WAIT: stripNext(); break;
    case UI_FOCUS: focusEnd(); break;
    case UI_VIEW: viewClose(true); break;   // START / pedal with a view open only confirms it (as the Rotator)
    case UI_IDLE:
      if (roomOn) { refuse(); flash("   rooM", 1200); break; }   // the room light is on: never expose (26 Nov)
      if (stripMode) stripBegin();
      else if (burnOn && inMode(MODE_FSTOP)) {
        uint32_t t = burnTenths();
        if (t == 0) { soundPlay(SND_ERROR); flash("  donE", 900); break; }   // the sheet already has that much
        burnTarget = cfg.idx <= 0 ? idxToTenths(cfg.idx, cfg.baseT) : 0;
        if (!exposureStart(t)) burnTarget = 0;
      }
      else exposureStart(modeTenths());
      break;
    default: break;
  }
}

void timerTask() {
  unsigned long now = millis();
  if (endOffAt && (long)(now - endOffAt) >= 0) { endOffAt = 0; shellyOff(); }
  if (ui == UI_EXPOSING) {
    long el = (long)(now - expStart);
    if (el >= expMs) { exposureEnded(); return; }
    if (beatAt >= 0 && el >= beatAt) {
      soundPlay(beatKind == BEAT_PIP ? SND_PIP : beatKind == BEAT_TICK5 ? SND_TICK5 : SND_TICK);
      beatAt = nextBeat(expMs, beatAt, &beatKind);
    }
    static long lastTenth = -1;      // redraw on every tenth
    if (el / 100 != lastTenth) { lastTenth = el / 100; panelDirty = true; }
  } else if (ui == UI_STRIP_WAIT && stripMode == 'A') {
    if (now - stripWaitStart >= (unsigned long)cfg.pauseS * 1000) stripNext();
  } else if (ui == UI_FOCUS) {
    if (now - focusStart >= (unsigned long)cfg.focMin * 60000UL) { focusEnd(); flash("FOC  OFF", 1500); }
    // light plate blinks slowly while focusing
    static bool lit = true;
    bool want = (now / 500) % 2;
    if (LIGHT_PLATE && want != lit) { lit = want; ledcWrite(LIGHT_PIN, lit ? LIGHT_DUTY[max<uint8_t>(cfg.light, 2)] : 0); }
  }
}

// =================================================================================================
// 8. UI  (film-mode-spec §1.2–1.4b, 1.6)
//
//  START / pedal  idle: start (on press, 27 Nov) | running: stop at once | next strip
//                 a view open (MODE): only confirms it, starts nothing (as the Rotator and film mode)
//                 list: go into the mode shown | setup: save, up to the list | focus: lamp off
//  RESET          view open / strip armed: close / disarm | otherwise: up to the mode list (in the list: back)
//                 running / between strips: stop at once (27 Nov; was held 1 s) | setup: save, up to the list
//  FOCUS (S2)     idle (or a view open): focus on (any key: off) | held 1 s, idle / list: room light on / off
//                 running, film, menus: refused
//  MODE (tap)     views: f-stops base -> F/S step -> strips -> back; seconds step -> strips -> back | setup: next item | RA-4: read out
//  M / A          on release: arm / disarm a manual / auto strip | both together: RA-4 on/off (always)
//                 M held 1 s: safelight off / on by hand
//  FOCUS + RESET  sound on/off (hold FOCUS, press RESET; 27 Nov, was MODE + RESET: no longer side by side)
//  knob turn      the time (seconds: faster turn = bigger step) | in a view / the list / setup: the value
//  knob tap       idle: nothing (RA-4: peek) | view: confirm | list: go in | setup: save (PAir: start pairing)
//  knob press     running: stop | focus: lamp off
//  knob held 1 s  f-stops idle: the time on the display becomes the base (film: Ilford wash)
//  film mode      see section 8b (the Rotator's keys, §3 of film-mode-spec)
// =================================================================================================

// section 8b (film mode)
void filmModeTap();
void filmResetKey();
void filmStartKey();
void filmKnobTurn(int16_t steps);
void filmKnobTap();
void filmPourQuiet();
uint8_t filmView = 0;                // film: 0 = normal, 1 = temperature, 2 = Dev%, 3 = time (as the Rotator)
// section 8c (Bluetooth)
void radioSet(bool film);
void bleNotifyEvent(const char* msg);
bool bleConnected();
void filmDisplay(uint8_t seg[8], uint8_t& leds);

// Back into the current mode (from the list, setup or a menu)
void uiHome() { ui = inMode(MODE_FILM) ? UI_FILM : UI_IDLE; panelDirty = true; }

void saveSoon() { saveAt = millis() + SAVE_DELAY_MS; if (!saveAt) saveAt = 1; }

bool busy() { return ui == UI_EXPOSING || ui == UI_STRIP_WAIT; }

void refuse() { soundPlay(SND_ERROR); }

uint8_t fsIndex(uint8_t den) { for (uint8_t i = 0; i < FS_COUNT; i++) if (FS_DENS[i] == den) return i; return 1; }

// RA-4: values read out in pips (F/S 1/3 -> 3; seconds step 2 s -> 2)
void readOut(uint8_t n) { for (uint8_t i = 0; i < n && i < SOUND_QUEUE; i++) soundPlay(SND_READ); }

// ---- views (MODE tap) -------------------------------------------------------------------------------
void viewClose(bool sound) {
  ui = UI_IDLE;
  viewI = 0;
  settingsSave();
  if (sound) soundPlay(SND_EDIT_OK);
  panelDirty = true;
}

void viewTurn(int16_t steps) {
  int d = steps > 0 ? 1 : -1;
  if (viewI == 3) {                  // base time: 0.1 s per click, faster when turned fast (as the seconds mode)
    uint32_t b = cfg.baseT;           // (knobDt: knobTurn already took this click's time; 19 Nov fix: it jumped 5 s)
    for (int16_t i = 0; i < abs(steps); i++) b = secTurn(b, d, i ? 0 : knobDt);
    b = constrain(b, BASE_MIN, BASE_MAX);
    if (b == cfg.baseT) { soundPlay(SND_ERROR); return; }
    cfg.baseT = b;
    cfg.idx = 0;                     // the time on the display = the new base
    if (burnOn) burnSet(false, false);
    if (!soundBusy()) soundPlay(b % 10 == 0 ? SND_CLICK_STOP : SND_CLICK);
    return;
  }
  if (viewI == 1) {
    if (inMode(MODE_SEC)) cfg.secStepI = constrain((int)cfg.secStepI + d, 0, SEC_STEP_COUNT - 1);
    else cfg.fsDen = FS_DENS[constrain((int)fsIndex(cfg.fsDen) + d, 0, FS_COUNT - 1)];
  } else if (viewI == 4) {           // strip kind: right = SinG, left = InC
    if (cfg.stripSingle == (d > 0)) { soundPlay(SND_ERROR); return; }
    cfg.stripSingle = d > 0;
  } else {
    uint8_t& n = inMode(MODE_SEC) ? cfg.secStrips : cfg.strips;
    n = constrain((int)n + d, STRIPS_MIN, STRIPS_MAX);
  }
  if (!soundBusy()) soundPlay(SND_CLICK);
}

// ---- mode list (the Rotator's recipe screen) ------------------------------------------------------------
const char* const LIST_NAMES[LIST_COUNT] = { "FStP", "SEc.", "FiLM", "SEtt." };   // SEtt: never read as SEc (19 Nov); 26 Nov: the two abbreviations end in a dot

void listOpen() {
  ui = UI_LIST;
  listI = cfg.mode < LIST_COUNT ? cfg.mode : 0;
  soundPlay(SND_EDIT_IN);
  panelDirty = true;
}

void modeEnter(uint8_t m) {
  bool wasFilm = inMode(MODE_FILM), toFilm = m == MODE_FILM;
  if (toFilm && !wasFilm && sh[SLOT_SAFE].paired) { safeSend(false); safeOn = false; }   // safelight off first
  if (toFilm != wasFilm) {
    if (wasFilm) {                   // tell the app before the link drops (§8, MODE:<film|fstop|sec>)
      char ev[16];
      snprintf(ev, sizeof(ev), "MODE:%s", m == MODE_SEC ? "sec" : "fstop");
      bleNotifyEvent(ev);
    }
    if (wasFilm) {                   // leaving film mode: restart, so Bluetooth is really off and the WiFi has
      cfg.mode = m;                  // the radio to itself (stopping Bluedroid is not reliable on the C3)
      settingsSave();
      lampCyclesSave();
      Serial.println("Leaving film mode: restart");
      delay(150);                    // the MODE: event goes out first
      ESP.restart();
    }
    radioSet(toFilm);                // one radio per mode (§7)
  }
  cfg.mode = m;
  filmModeOn = m == MODE_FILM;
  viewI = 0;
  filmView = 0;
  stripMode = 0;
  burnOn = false;
  uiHome();
  settingsSave();
  soundPlay(SND_EDIT_OK);
  flash(LIST_NAMES[m], 1000);        // "SEc" for 1 s: a linear time is never taken for an f-stop one
  safeApply();                       // back from film: set again as soon as the Shelly answers (linkTask hello)
}

// ---- setup (SEt) ------------------------------------------------------------------------------------
enum SetupItem : uint8_t {
  SET_BRIGHT, SET_LEDS, SET_LIGHT, SET_METRO, SET_CLICKS, SET_PAUSE, SET_PEEK, SET_FOC, SET_LAG, SET_SAFE_FOC, SET_SAFE_EXP, SET_PAIR,
  SET_BLE, SET_LOG, SET_CYCLES, SET_VERSION, SET_COUNT
};
const char* const SETUP_NAMES[SET_COUNT] = { "bri", "LEdS", "LiGt", "tic", "CLic", "PAuS", "r4 t", "FOC", "LAG", "SF F", "SF E", "PAir", "bLE", "LoG", "CYC", "uEr" };

void listOpen();
Settings setupUndo;                  // the settings before going into an item (RESET puts them back)
uint8_t pairUndo = SLOT_ENL;

void setupOpen() {
  ui = UI_SETUP;
  setupItem = 0;
  setupEdit = false;
  lastInputMs = millis();
  soundPlay(SND_EDIT_IN);
  panelDirty = true;
}

void setupSave(bool toList) {
  settingsSave();
  soundPlay(SND_EDIT_OK);
  if (toList) { ui = UI_LIST; listI = LIST_SETUP; }
  else uiHome();
  safeApply();                       // SF F / SF E may have changed
  panelDirty = true;
}

void setupMove(int d) {             // the knob in the list: next / previous item (wraps; LiGt hidden without the plate)
  do setupItem = (setupItem + SET_COUNT + d) % SET_COUNT; while ((!LIGHT_PLATE && setupItem == SET_LIGHT) || (!FILM_MODE && (setupItem == SET_BLE || setupItem == SET_LOG)));
}

void lightApply();
void bleDrop();
// knob tap / START in setup: into the item, or confirm it (PAir: start the search; bLE: forget every app)
void setupEnter() {
  if (!setupEdit) {
    if (setupItem == SET_VERSION || setupItem == SET_CYCLES) { soundPlay(SND_ERROR); return; }   // nothing to change
    if (setupItem == SET_BLE && pairCount() == 0) { soundPlay(SND_ERROR); return; }             // nothing to clear
    setupUndo = cfg; pairUndo = pairSlot;
    setupEdit = true;
    soundPlay(SND_EDIT_IN);
  } else {
    setupEdit = false;
    settingsSave();
    soundPlay(SND_EDIT_OK);
    safeApply();                     // SF F / SF E may have changed
    if (setupItem == SET_PAIR) { pairShelly(pairSlot); lastInputMs = millis(); }
    if (setupItem == SET_BLE) {      // "bLE  CLr" confirmed: every paired app must pair again
      pairClearAll();
      bleDrop();                     // an app on the line goes too
      soundPlay(SND_RESET_DONE);
      Serial.println("Bluetooth pairings cleared");
    }
  }
  panelDirty = true;
}

void setupCancel() {                 // RESET while changing an item: as it was
  cfg = setupUndo; pairSlot = pairUndo;
  filmLogOn = cfg.rollLog;
  setupEdit = false;
  panelDisplayControl();
  lightApply();
  soundPlay(SND_RESET_DONE);
  panelDirty = true;
}

void setupTurn(int d) {
  switch (setupItem) {
    case SET_BRIGHT:   cfg.bright = constrain(cfg.bright + d, 0, 7); panelDisplayControl(); break;
    case SET_LEDS:     cfg.leds = !cfg.leds; break;
    case SET_LIGHT:    cfg.light = constrain(cfg.light + d, 0, 5); lightApply(); break;
    case SET_METRO:    cfg.metro = !cfg.metro; break;
    case SET_CLICKS:   cfg.clicks = !cfg.clicks; break;
    case SET_PAUSE:    cfg.pauseS = constrain(cfg.pauseS + d, 1, 9); break;
    case SET_PEEK:     cfg.ra4Peek = !cfg.ra4Peek; break;
    case SET_FOC:      cfg.focMin = constrain(cfg.focMin + d, 1, 10); break;
    case SET_LAG:      cfg.lagMs = constrain((int)cfg.lagMs + d * LAG_STEP_MS, 0, (int)LAG_MAX_MS); break;
    case SET_SAFE_FOC: cfg.safeFoc = !cfg.safeFoc; break;
    case SET_SAFE_EXP: cfg.safeExp = !cfg.safeExp; break;
    case SET_PAIR:     pairSlot = (pairSlot + (d > 0 ? 1 : 2)) % 3; break;   // EnL / SAFE / rooM
    case SET_LOG:      cfg.rollLog = !cfg.rollLog; filmLogOn = cfg.rollLog; break;
    default: break;
  }
}

// ---- RA-4 (M + A, always allowed) ---------------------------------------------------------------------
void ra4Set(bool on) {
  if (on && ui == UI_FOCUS) focusEnd();          // darkness: the focus lamp goes off too
  if (on && roomOn) roomSend(false);             // and the room light
  cfg.ra4 = on;
  if (ui == UI_VIEW) { ui = UI_IDLE; viewI = 0; }
  if (ui == UI_SETUP || ui == UI_LIST) uiHome();
  settingsSave();
  ra4PeekUntil = 0;
  panelDisplayControl();
  lightApply();
  soundPlay(on ? SND_RA4_ON : SND_RA4_OFF);
  safeApply();
  panelDirty = true;
}

// ---- keys -------------------------------------------------------------------------------------------
void tapMode() {
  if (ui == UI_FILM) { filmModeTap(); return; }
  if (busy() || ui == UI_FOCUS || ui == UI_LIST) { refuse(); return; }
  if (cfg.ra4) { readOut(inMode(MODE_SEC) ? SEC_STEPS[cfg.secStepI] / 10 : cfg.fsDen); return; }
  switch (ui) {
    case UI_SETUP: soundPlay(SND_ERROR); break;   // 26 Nov: setup is a list (knob + tap), MODE is for the views
    case UI_IDLE: ui = UI_VIEW; viewI = inMode(MODE_FSTOP) ? 3 : 1; soundPlay(SND_EDIT_IN); break;   // f-stops: base first (19 Nov)
    case UI_VIEW:
      if (viewI == 3) { viewI = 1; soundPlay(SND_EDIT_IN); }        // base -> F/S step
      else if (viewI == 1) { viewI = 2; soundPlay(SND_EDIT_IN); }   // step -> strips
      else if (viewI == 2) { viewI = 4; soundPlay(SND_EDIT_IN); }   // strips -> kind (InC / SinG, 25 Nov)
      else viewClose(true);
      break;
    default: break;
  }
  lastInputMs = millis();
  panelDirty = true;
}

void tapStripKey(char m) {
  if (busy() || ui == UI_LIST || ui == UI_SETUP || ui == UI_FOCUS || ui == UI_FILM) { refuse(); return; }
  if (ui == UI_VIEW) viewClose(false);
  if (burnOn) burnSet(false, false);
  stripMode = (stripMode == m) ? 0 : m;
  soundPlay(stripMode ? SND_EDIT_IN : SND_EDIT_OK);
  panelDirty = true;
}

// RESET on press (not running; running = the 1 s hold in keysProcess)
void resetPress() {
  switch (ui) {
    case UI_VIEW: viewClose(true); break;
    case UI_IDLE:
      if (burnOn) { burnSet(false, true); cfg.idx = 0; }   // the sheet is done: burn off, back on the base
      else if (stripMode) { stripMode = 0; soundPlay(SND_RESET_DONE); }
      else if (cfg.ra4) refuse();    // the list can't be read in the dark
      else listOpen();
      break;
    case UI_LIST: uiHome(); soundPlay(SND_EDIT_OK); break;        // back into the current mode
    case UI_FILM: filmResetKey(); break;
    case UI_SETUP: if (setupEdit) setupCancel(); else setupSave(true); break;
    case UI_FOCUS: focusEnd(); break;
    default: break;
  }
  panelDirty = true;
}

// START pressed (27 Nov: idle starts at once too, focus has its own key)
bool startPress() {                  // true = the press was used
  switch (ui) {
    case UI_EXPOSING: case UI_STRIP_WAIT: case UI_FOCUS: startGo(); return true;
    case UI_LIST:
      if (listI == LIST_SETUP) setupOpen(); else modeEnter(listI);
      return true;
    case UI_SETUP: setupEnter(); return true;
    case UI_VIEW: viewClose(true); return true;       // confirms the view, starts nothing (19 Nov)
    case UI_FILM: filmStartKey(); return true;        // film: on press (no focus)
    default: return false;
  }
}

// ---- knob ---------------------------------------------------------------------------------------------
void knobTurn(int16_t steps) {
  unsigned long now = millis();
  lastInputMs = now;
  uint32_t dt = now - knobLastStepMs;
  knobLastStepMs = now;
  knobDt = dt;
  int d = steps > 0 ? 1 : -1;
  switch (ui) {
    case UI_IDLE: {
      // 26 Nov: with a strip armed the time stays put (turning it moved the whole strip: confusing);
      // disarm (M / A again or RESET), set the time, arm again
      if (stripMode) { soundPlay(SND_ERROR); break; }
      bool changed, whole;
      if (inMode(MODE_SEC)) {
        uint32_t before = cfg.secT;
        for (int16_t i = 0; i < abs(steps); i++) cfg.secT = secTurn(cfg.secT, d, i ? 0 : dt);
        changed = cfg.secT != before;
        whole = cfg.secT % 100 == 0;   // accent on every 10 s
      } else {
        int16_t before = cfg.idx;
        // whole steps only, stopping at the last one inside the range (19 Nov: clamping to the range's edge left
        // the time off the step grid, and the distance from the base never showed again)
        int16_t k = knobStep(cfg.fsDen, fine), lo = idxMin(cfg.baseT), hi = idxMax(cfg.baseT);
        int16_t n = steps;
        while (n && (cfg.idx + n * k < lo || cfg.idx + n * k > hi)) n += n > 0 ? -1 : 1;
        cfg.idx += n * k;
        changed = cfg.idx != before;
        whole = cfg.idx % IDX_PER_STOP == 0;
      }
      if (changed) {
        saveSoon();
        if ((cfg.clicks || cfg.ra4) && !soundBusy()) soundPlay(whole ? SND_CLICK_STOP : SND_CLICK);
      } else soundPlay(SND_ERROR);   // end of the range
      break;
    }
    case UI_VIEW: viewTurn(steps); break;
    case UI_LIST:
      do listI = (listI + LIST_COUNT + d) % LIST_COUNT; while (!FILM_MODE && listI == LIST_FILM);
      if (cfg.clicks && !soundBusy()) soundPlay(SND_CLICK);
      break;
    case UI_SETUP:
      if (setupEdit) setupTurn(d); else setupMove(d);
      if (!soundBusy()) soundPlay(SND_CLICK);
      break;
    case UI_FOCUS: focusEnd(); break;  // any input switches focus off
    case UI_FILM: filmKnobTurn(steps); break;
    default: break;                    // exposing / between strips: the knob changes nothing
  }
  panelDirty = true;
}

// 25 Nov: a knob tap is the pedal (start / next strip; a press while exposing already stops it).
// Only a short tap: a press let go between KNOB_TAP_MAX_MS and the 1 s base hold does nothing, so giving up
// on "hold for the base" halfway never exposes paper. RA-4 with "peek" on keeps the tap for the peek.
void knobTap() {
  bool shortTap = millis() - knobDownAt <= KNOB_TAP_MAX_MS;
  switch (ui) {
    case UI_IDLE:
      if (cfg.ra4 && cfg.ra4Peek) { ra4PeekUntil = millis() + 1000; panelDisplayControl(); panelDirty = true; }
      else if (shortTap) startGo();
      break;
    case UI_STRIP_WAIT: if (shortTap) startGo(); break;
    case UI_VIEW: viewClose(true); break;
    case UI_LIST: startPress(); break;
    case UI_SETUP: setupEnter(); break;
    case UI_FILM: filmKnobTap(); break;
    default: break;
  }
}

// ---- input tasks --------------------------------------------------------------------------------------
void knobTask() {
  unsigned long now = millis();
  int16_t s = encTake();
  if (s) {
    if (knobDown) knobTurned = true;
    knobTurn(s);
  }
  bool raw = digitalRead(ENC_SW) == LOW;
  if (raw != knobRaw) { knobRaw = raw; knobChangeAt = now; }
  if (raw != knobDown && now - knobChangeAt >= KNOB_DEBOUNCE_MS) {
    knobDown = raw;
    if (knobDown) {
      knobDownAt = now; knobTurned = false; knobUsed = false;
      lastInputMs = now;
      if (ui == UI_EXPOSING) { exposureStop(); knobUsed = true; }   // stopping never waits
      else if (ui == UI_FOCUS) { focusEnd(); knobUsed = true; }
      else if (ui == UI_FILM && ilfordWashAvailable()) flash("iLFd", ILFORD_HOLD_MS);
    } else {
      if (!knobUsed && !knobTurned) {
        if (strcmp(flashTxt, "iLFd") == 0) flashUntil = 0;   // let go too soon: nothing happened
        knobTap();
      }
    }
  }
  // f-stops: knob held 1 s, idle = the time on the display becomes the base (19 Nov): found the exposure
  // with a strip, hold the knob, and dodge / burn in steps from there
  if (knobDown && !knobUsed && !knobTurned && ui == UI_IDLE && inMode(MODE_FSTOP) && now - knobDownAt >= BASE_HOLD_MS) {
    knobUsed = true;
    if (burnOn) burnSet(false, false);           // a new base = a new sheet
    if (cfg.idx == 0) soundPlay(SND_EDIT_OK);    // already the base
    else {
      cfg.baseT = constrain(idxToTenths(cfg.idx, cfg.baseT), BASE_MIN, BASE_MAX);
      cfg.idx = 0;
      settingsSave();
      soundPlay(SND_EDIT_OK);
    }
    if (displayOn()) flash("bASE", 900);
    panelDirty = true;
  }
  // film: knob held 1 s in a running wash (H2O, recipe with dEv) = Ilford wash, as the Rotator's > held
  if (knobDown && !knobUsed && !knobTurned && ui == UI_FILM && ilfordWashAvailable() && now - knobDownAt >= ILFORD_HOLD_MS) {
    knobUsed = true;
    flashUntil = 0;
    ilfordWash(now);
    panelDirty = true;
  }
}

void pedalTask() {
  unsigned long now = millis();
  bool raw = digitalRead(PEDAL_PIN) != pedalRest;
  if (raw != pedalRaw) { pedalRaw = raw; pedalChangeAt = now; }
  if (raw != pedalDown && now - pedalChangeAt >= PEDAL_DEBOUNCE_MS) {
    pedalDown = raw;
    static unsigned long pedalActedAt = 0;
    if (pedalDown && pedalActedAt && now - pedalActedAt < PEDAL_LOCKOUT_MS) {
      Serial.println("Pedal: second press within 0.6 s ignored");
    } else if (pedalDown) {
      pedalActedAt = now;
      lastInputMs = now;
      if (ui == UI_FILM) filmStartKey();
      else if (ui == UI_IDLE || ui == UI_VIEW || busy() || ui == UI_FOCUS) startGo();   // at once, never focus
    }
  }
}

uint8_t keysSwallow = 0;             // keys whose release does nothing (their press switched focus off)

void keysProcess(uint8_t prev, uint8_t next) {
  unsigned long now = millis();
  uint8_t pressed = next & ~prev;
  uint8_t released = prev & ~next;
  for (uint8_t b = 0; b < 8; b++) if (pressed & (1 << b)) keyDownAt[b] = now;
  if (pressed || released) { lastInputMs = now; panelDirty = true; }
  bool startNow = next & KEY_START, startWas = prev & KEY_START;

  // focus: any key switches it off, and that press does nothing else
  if (ui == UI_FOCUS && pressed) {
    focusEnd();
    keysSwallow |= next;
    startUsed = true; resetUsed = true; modeCombo = true; maSeen = 0; focusUsed = true;
    return;
  }

  if (ui == UI_FILM && pressed) {
    filmPourQuiet();                 // any key while waiting for the pour: no more reminders
    if (filmDoneAck()) {             // DONE: any key -> recipe screen
      keysSwallow |= next;
      startUsed = true; resetUsed = true; modeCombo = true; maSeen = 0;
      return;
    }
  }

  // MODE held 1 s alone, idle: burn / dodge on / off (f-stops only)
  if ((next & KEY_MODE) && !modeCombo && !(keysSwallow & KEY_MODE) && ui == UI_IDLE && now - keyDownAt[2] >= BURN_HOLD_MS) {
    keysSwallow |= KEY_MODE;
    if (inMode(MODE_FSTOP)) { stripMode = 0; burnSet(!burnOn, true); } else refuse();
  }
  // MODE: tap on release, unless something else was pressed meanwhile
  if (pressed & KEY_MODE) modeCombo = (next & ~KEY_MODE) != 0;
  if ((next & KEY_MODE) && (pressed & ~KEY_MODE)) modeCombo = true;
  if (released & KEY_MODE) {
    if (!modeCombo && !(keysSwallow & KEY_MODE)) tapMode();
    keysSwallow &= ~KEY_MODE;
  }

  // RESET: FOCUS + RESET = sound; running / between strips: stop at once (27 Nov); film running: hold 1 s;
  // otherwise on press
  if (pressed & KEY_RESET) {
    resetUsed = false; resetHeld = false;
    if (next & KEY_FOCUS) { soundSetMute(!cfg.mute); resetUsed = true; focusUsed = true; }
    else if (busy()) { exposureStop(); soundNow(SND_RESET_DONE); flash("StoP", 1000); resetUsed = true; }
    else if (ui == UI_FILM && filmRunning()) { resetHeld = true; soundPlay(SND_RESET_HOLD); }
    else { resetPress(); resetUsed = true; }
  }
  if (resetHeld && (next & KEY_RESET) && now - keyDownAt[0] >= RESET_HOLD_MS) {
    resetHeld = false; resetUsed = true;
    if (ui == UI_FILM && filmRunning()) filmResetKey();
  }
  if (released & KEY_RESET) { resetHeld = false; keysSwallow &= ~KEY_RESET; }

  // START: everything on press (27 Nov: idle too, the focus has its own key now)
  if (startNow && !startWas) {
    startDownAt = now;
    startUsed = startPress();
    if (!startUsed && ui == UI_IDLE) { startGo(); startUsed = true; }
  }
  if (!startNow && startWas) {
    startUsed = false;
    keysSwallow &= ~KEY_START;
  }

  // FOCUS (S2, 27 Nov): on release = focus on (idle, or closing a view); held 1 s alone = room light; with RESET = sound
  if (pressed & KEY_FOCUS) focusUsed = false;
  if ((next & KEY_FOCUS) && !focusUsed && !(keysSwallow & KEY_FOCUS) && !(next & ~KEY_FOCUS)
      && (ui == UI_IDLE || ui == UI_LIST) && now - keyDownAt[1] >= ROOM_HOLD_MS) {
    focusUsed = true;
    if (!sh[SLOT_ROOM].paired) { refuse(); flash("no rooM", 1000); }
    else if (!roomOn && cfg.ra4) { refuse(); flash("r4 rooM", 1000); }
    else if (roomSend(!roomOn)) { soundPlay(roomOn ? SND_EDIT_OK : SND_LINK_OFF); flash(roomOn ? "rooM on" : "rooMoFF", 1000); }
    else { refuse(); flash("rooM --", 1000); }   // didn't answer
  }
  if ((next & KEY_FOCUS) && (pressed & ~KEY_FOCUS)) focusUsed = true;   // another key meanwhile: not a focus tap
  if (released & KEY_FOCUS) {
    if (!focusUsed && !(keysSwallow & KEY_FOCUS)) {
      if (ui == UI_IDLE || ui == UI_VIEW) {
        if (ui == UI_VIEW) viewClose(false);
        if (roomOn) { refuse(); flash("   rooM", 1200); }   // the room light is on: the lamp stays off too
        else focusStartNow();
      } else refuse();               // running, between strips, film, list, setup
    }
    focusUsed = false;
    keysSwallow &= ~KEY_FOCUS;
  }

  // M / A: on release; both = RA-4
  const uint8_t MA = KEY_M | KEY_A;
  if (next & MA) {
    maSeen |= next & MA;
    if (next & KEY_MODE) modeCombo = true;
  }
  // M held 1 s alone, timer idle: safelight off / on by hand (26 Nov); its release then does nothing
  if (maSeen == KEY_M && (next & KEY_M) && !(keysSwallow & KEY_M) && !(next & KEY_MODE)
      && (ui == UI_IDLE || ui == UI_LIST) && now - keyDownAt[3] >= SAFE_HOLD_MS) {
    keysSwallow |= KEY_M;
    if (!sh[SLOT_SAFE].paired) { refuse(); flash("no SAFE", 1000); }
    else {
      safeHandOff = !safeHandOff;
      safeApply();
      soundPlay(safeHandOff ? SND_LINK_OFF : SND_EDIT_OK);
      flash(safeHandOff ? "SF  oFF" : "SF   on", 1000);
    }
  }
  if ((released & MA) && !(next & MA)) {
    if (!(keysSwallow & MA) && !(prev & KEY_MODE)) {
      if (maSeen == MA) ra4Set(!cfg.ra4);
      else if (maSeen == KEY_M) tapStripKey('M');
      else if (maSeen == KEY_A) tapStripKey('A');
    }
    maSeen = 0;
    keysSwallow &= ~MA;
  }
}

void keysTask() {
  static unsigned long lastScan = 0;
  static uint8_t misses = 0;
  unsigned long now = millis();
  if (now - lastScan < KEY_SCAN_MS) return;
  lastScan = now;
  uint8_t raw = tmReadKeys();
  if (raw == 0xFF) {                 // no answer: panel unplugged / not powered
    if (++misses >= 3 && panelPresent) {
      panelPresent = false;
      uint8_t prev = keysStable; keysStable = 0; keysProcess(prev, 0);
      Serial.println("Panel lost");
    }
    return;
  }
  misses = 0;
  if (!panelPresent) { panelPresent = true; panelDisplayControl(); panelDirty = true; Serial.println("Panel found"); }
  uint8_t logical = raw & KEYS_USED;
  uint8_t next = keysStable;
  for (uint8_t b = 0; b < 8; b++) {
    uint8_t bit = 1 << b;
    if (logical & bit) {
      keyMissing[b] = 0;
      if (keysRaw & bit) next |= bit;                 // pressed: read twice in a row
    } else if ((keysStable & bit) && ++keyMissing[b] >= KEY_RELEASE_SCANS) {
      next &= ~bit;
      keyMissing[b] = 0;
    }
  }
  keysRaw = logical;
  uint8_t prev = keysStable;
  keysStable = next;
  keysProcess(prev, next);           // every scan: hold timers
}

// timeouts: a view closes, setup saves, the time is saved a while after the last turn
void uiTimeouts() {
  unsigned long now = millis();
  if (ui == UI_VIEW && now - lastInputMs >= VIEW_TIMEOUT_MS) viewClose(false);
  if (ui == UI_FILM && filmView && now - lastInputMs >= VIEW_TIMEOUT_MS) { filmView = 0; panelDirty = true; }
  if (ui == UI_SETUP && now - lastInputMs >= SETUP_TIMEOUT_MS) setupSave(false);
  if (saveAt && (long)(now - saveAt) >= 0 && ui != UI_EXPOSING) { saveAt = 0; settingsSave(); }
  // the cycle count: only at rest (home screen, or film mode with no program), 1 min after the last cycle and
  // the last key / knob, so an NVS write (a page erase can take a while) never meets an exposure or a turn
  bool atRest = ui == UI_IDLE || (ui == UI_FILM && !filmProgramActive());
  if (lampCycles != lampCyclesSaved && atRest && now - lampCycleAt >= CYCLES_SAVE_IDLE_MS
      && now - lastInputMs >= CYCLES_SAVE_IDLE_MS && !stripRun)
    lampCyclesSave();
  if (ra4PeekUntil && (long)(now - ra4PeekUntil) >= 0) { ra4PeekUntil = 0; panelDisplayControl(); }
}

#include "film_mode_ui.h"      // 8b FILM + 8c BLE, or the public stub (no film mode)

// =================================================================================================
// 9. DISPLAY
//
//  idle f-stops  "-2F.3 6.3"  steps from the base and the F/S (strip armed: "A7F.3"), the time
//  idle seconds  "A5Sc 12.5"   the same with "Sc"; from 1000 s minutes.seconds ("16.40")
//  exposing      "|||| 4.1"    in a strip: one bar per strip still to expose (2 per digit) + time left
//  strip wait    "||| 25.2"    the next strip's bar and the total it will have blink (auto: the bar blinks fast)
//  views         f-stops "bASE 10.0" -> "FStP 1-3" -> "Strp   7"; seconds "StEP 2.0" -> "Strp   7"; value blinking
//  list          "- FStP -"    dashes blinking
//  focus         "FOCUS4.59"   time left before it switches itself off
//  film          section 8b (recipe screen, step screen, "AGit   8"), LEDs 1-8 = the steps; LED 8 = app connected
//                when the recipe has up to 7 steps (Bluetooth icon by it), plus the last dot
//  LEDs          1 = enlarger Shelly, Wi-Fi icon by it (on = linked, slow blink = lost, off = never paired); 2-8 = the strips
// =================================================================================================

// A time right-aligned in digits 4-7 (timer_math.h timeText: "12.5", "999.9", then "16.40")
void renderTime(uint8_t seg[8], uint32_t tenths) {
  char t[16];
  timeText(tenths, t, sizeof(t));
  segRender(t, seg + 4, 4);
}

// Test strip as bars in digits 0-3, two per digit (19 Nov): one "|" per strip still to expose, the
// done ones vanish from the left, as the card moves on. `cur` = show the current strip's bar (for blinking).
void renderStripBars(uint8_t seg[8], bool cur) {
  for (uint8_t i = 0; i < 4; i++) seg[i] = 0;
  for (uint8_t k = stripI; k < stripN && k < 8; k++) {
    if (k == stripI && !cur) continue;
    seg[k / 2] |= (k % 2) ? 0x06 : 0x30;     // right bar (b, c) / left bar (f, e)
  }
}

// F-stops, idle, no strip armed (19 Nov): how far the time is from the base, in F/S steps, in digits 0-1
// ("-2F4" = two 1/4 steps below the base; " 1F3" = one 1/3 step above; no + on 7 segments).
// On the base: just "F4". Off the step grid (the F/S was changed) only "F4".
// More than 9 steps: 9, blinking.
// F/S 1/12 (25 Nov): 12 doesn't fit next to the count, so on the base F.12 and away from it
// the count (up to 99, then 99 blinking) and F. in digit 3: ' -2F. 10.0', '-14F.  8.4'.
void renderBaseOffset12(uint8_t seg[8], bool blink) {
  int16_t s = fsStep(cfg.fsDen), a = abs(cfg.idx);
  if (cfg.idx == 0 || a % s) {                   // on the base (or off the grid): F.12
    seg[1] = segGlyph('F') | 0x80; seg[2] = segGlyph('0' + cfg.fsDen / 10); seg[3] = segGlyph('0' + cfg.fsDen % 10);
    return;
  }
  int16_t n = a / s;
  bool over = n > 99;
  if (over) n = 99;
  if (!over || blink) {
    seg[2] = segGlyph('0' + n % 10);
    if (n >= 10) seg[1] = segGlyph('0' + n / 10);
  }
  if (cfg.idx < 0) seg[n >= 10 ? 0 : 1] = segGlyph('-');
  seg[3] = segGlyph('F') | 0x80;
}

void renderBaseOffset(uint8_t seg[8], bool blink) {
  if (cfg.fsDen >= 10) { renderBaseOffset12(seg, blink); return; }
  if (cfg.idx == 0) return;                      // on the base: just "F.3" (19 Nov: "bASE" only in the MODE view)
  int16_t s = fsStep(cfg.fsDen);
  int16_t a = abs(cfg.idx);
  if (a % s) return;                             // not a whole number of steps (F/S changed): just the F/S
  int16_t n = a / s;
  seg[0] = cfg.idx < 0 ? segGlyph('-') : 0;
  if (n > 9) seg[1] = blink ? segGlyph('9') : 0;
  else seg[1] = segGlyph('0' + n);
}

// Burn on (25 Nov): b above the base, d at / below it, then the steps and the F/S as when idle; the time is
// what START will expose (b: the extra over the base; d / 0: what the base still needs)
void renderBurn(uint8_t seg[8], bool blink) {
  seg[0] = segGlyph(cfg.idx > 0 ? 'b' : 'd');
  int16_t s = fsStep(cfg.fsDen), a = abs(cfg.idx);
  int16_t n = (a % s) ? -1 : a / s;              // -1: off the step grid, no count
  if (cfg.fsDen < 10) {
    if (n > 0) seg[1] = (n > 9) ? (blink ? segGlyph('9') : 0) : segGlyph('0' + n);
    seg[2] = segGlyph('F') | 0x80; seg[3] = segGlyph('0' + cfg.fsDen);
  } else {                                       // 1/12: two digits for the count, then F.
    if (n > 0 && (n <= 99 || blink)) {
      int16_t m = min<int16_t>(n, 99);
      seg[2] = segGlyph('0' + m % 10);
      if (m >= 10) seg[1] = segGlyph('0' + m / 10);
    }
    seg[3] = segGlyph('F') | 0x80;
  }
}

void render() {
  unsigned long now = millis();
  uint8_t seg[8] = { 0 };
  uint8_t leds = 0;
  bool blink = (now / 350) % 2;
  bool quiet = now - lastInputMs < 800;   // steady right after a key/turn
  char b[16];
  uint8_t strips = modeStrips();

  switch (ui) {
    case UI_IDLE: {
      if (!linkOk) {                 // looking for the Shelly: "ShLY" with a running dot
        segRender("ShLY", seg, 4);   // 19 Nov: "ShLY" instead of "Conn" — it is the Shelly it waits for
        seg[(now / 250) % 4] |= 0x80;
      } else {
        if (burnOn && inMode(MODE_FSTOP) && !stripMode) renderBurn(seg, blink);   // "b3F.3 10.0" / "d1F.3  7.9"
        else {
        if (stripMode) { seg[0] = segGlyph(stripMode); seg[1] = segGlyph('0' + strips) | (cfg.stripSingle ? 0x80 : 0); }   // "M7." = SinG
        else if (inMode(MODE_FSTOP)) renderBaseOffset(seg, blink);   // "-2F4"; on the base just "F4"
        if (inMode(MODE_SEC)) { seg[2] = segGlyph('S'); seg[3] = segGlyph('c'); }
        else if (cfg.fsDen < 10) { seg[2] = segGlyph('F') | 0x80;   // "F.3" (19 Nov): the F/S reads apart from the step count
          seg[3] = segGlyph('0' + cfg.fsDen); }
        else if (stripMode) seg[2] = segGlyph('F') | 0x80;           // 1/12 with a strip armed: M7F.
        }
      }
      renderTime(seg, burnOn && inMode(MODE_FSTOP) && !stripMode ? burnTenths() : modeTenths());
      if (stripMode) {               // armed: the strip's places on the bar, the first one (to expose first) blinking
        if (STRIP_LEDS) {
        int below = stripBelowNow(strips);
        if (below < 0) below = (strips - 1) / 2;
        for (uint8_t i = 0; i < strips; i++) if (i > 0 || blink) leds |= stripLedBit(i, below);
        }
      } else if (inMode(MODE_FSTOP)) {   // where the time is from the base: one LED, the end one blinking past +-3 (2 Dec: with or without the Shelly)
        int16_t s = fsStep(cfg.fsDen);
        if (cfg.idx % s == 0) {
          int p = cfg.idx / s;
          if (abs(p) <= 3 || blink) leds |= barBit(p);
        }
      }
      break;
    }
    case UI_EXPOSING: {
      long left = expMs - (long)cfg.lagMs - (long)(now - expStart);   // the nominal time (LAG not shown)
      if (left < 0) left = 0;
      if (stripRun) renderStripBars(seg, true);
      renderTime(seg, (left + 99) / 100);
      break;
    }
    case UI_STRIP_WAIT:              // the next strip's bar blinks (fast while an auto strip counts its pause)
      renderStripBars(seg, stripMode == 'A' ? (now / 150) % 2 : blink);
      if (stripMode == 'A' || blink) renderTime(seg, stripCum[stripI]);
      break;
    case UI_VIEW:
      if (viewI == 1) {
        segRender(inMode(MODE_SEC) ? "StEP" : "FStP", seg, 4);
        if (quiet || blink) {
          if (inMode(MODE_SEC)) renderTime(seg, SEC_STEPS[cfg.secStepI]);
          else { snprintf(b, sizeof(b), "1-%u", cfg.fsDen); segRender(b, seg + 8 - strlen(b), strlen(b)); }   // FStP 1-3 / FStP1-12
        }
      } else if (viewI == 3) {
        segRender("bASE", seg, 4);
        if (quiet || blink) renderTime(seg, cfg.baseT);
      } else if (viewI == 4) {        // "Str  InC" / "Str SinG"
        segRender("Str", seg, 3);
        if (quiet || blink) segRender(cfg.stripSingle ? "SinG" : " InC", seg + 4, 4);
      } else {
        segRender("Strp", seg, 4);
        if (quiet || blink) { snprintf(b, sizeof(b), "%4u", strips); segRender(b, seg + 4, 4); }
      }
      break;
    case UI_LIST:
      segRender(LIST_NAMES[listI], seg + 2, 4);
      if (blink || quiet) { seg[0] = segGlyph('-'); seg[7] = segGlyph('-'); }
      break;
    case UI_SETUP: {
      segRender(SETUP_NAMES[setupItem], seg, 4);
      switch (setupItem) {
        case SET_BRIGHT:   snprintf(b, sizeof(b), "%4u", cfg.bright); break;
        case SET_LEDS:     strcpy(b, cfg.leds ? "  on" : " oFF"); break;
        case SET_LIGHT:    snprintf(b, sizeof(b), "%4u", cfg.light); break;
        case SET_METRO:    strcpy(b, cfg.metro ? "  on" : " oFF"); break;
        case SET_CLICKS:   strcpy(b, cfg.clicks ? "  on" : " oFF"); break;
        case SET_PAUSE:    snprintf(b, sizeof(b), "%4u", cfg.pauseS); break;
        case SET_PEEK:     strcpy(b, cfg.ra4Peek ? "  on" : " oFF"); break;
        case SET_FOC:      snprintf(b, sizeof(b), "%4u", cfg.focMin); break;
        case SET_LAG:      snprintf(b, sizeof(b), "%4u", cfg.lagMs); break;   // ms
        case SET_SAFE_FOC: strcpy(b, cfg.safeFoc ? "  on" : " oFF"); break;
        case SET_SAFE_EXP: strcpy(b, cfg.safeExp ? "  on" : " oFF"); break;
        case SET_PAIR:     strcpy(b, pairSlot == SLOT_ENL ? " EnL" : pairSlot == SLOT_SAFE ? "SAFE" : "rooM"); break;
        case SET_BLE:      if (setupEdit) strcpy(b, " CLr"); else snprintf(b, sizeof(b), "%4u", pairCount()); break;   // apps paired / clear?
        case SET_LOG:      strcpy(b, cfg.rollLog ? "  on" : " oFF"); break;
        default:           snprintf(b, sizeof(b), "%4u", FW_VERSION); break;
      }
      if (!setupEdit || quiet || blink) segRender(b, seg + 4, 4);   // browsing: steady; changing: blinking
      if (setupItem == SET_CYCLES) {   // "CYC" + 5 digits (up to 99999), read only
        snprintf(b, sizeof(b), "%5lu", (unsigned long)min(lampCycles, (uint32_t)99999));
        segRender("CYC", seg, 3);
        segRender(b, seg + 3, 5);
      }
      // paired already? a dot on the last digit
      if (setupItem == SET_PAIR && sh[pairSlot].paired) seg[7] |= 0x80;
      break;
    }
    case UI_FOCUS: {
      long left = (long)cfg.focMin * 60000L - (long)(now - focusStart);
      if (left < 0) left = 0;
      long s = min(599L, (left + 999) / 1000);   // 10 min shows as 9.59 (8 digits)
      snprintf(b, sizeof(b), "FOCUS%ld.%02ld", s / 60, s % 60);
      segRender(b, seg, 8);
      break;
    }
    case UI_FILM: filmDisplay(seg, leds); break;
  }

  // RESET held to stop: "rSt" over the left digits
  if (resetHeld) { seg[0] = segGlyph('r'); seg[1] = segGlyph('S'); seg[2] = segGlyph('t'); seg[3] = 0; }

  // strip LEDs while running: done = on, current = blinking
  if (!STRIP_LEDS) {
    // strips: no LEDs (2 Dec)
  } else if (stripRun) {
    for (uint8_t i = 0; i < stripN; i++)
      if (i < stripI || (i == stripI && (ui == UI_EXPOSING || blink))) leds |= stripLedBit(i, stripBelowN);
  } else if ((long)(stripEndUntil - now) > 0) {
    leds &= ~stripEndMask;
    if ((stripEndUntil - now) % 700 >= 350) leds |= stripEndMask;
  }
  // LED 1: enlarger Shelly (film mode: Bluetooth, or step 1 in an 8-step recipe)
  if (ui != UI_FILM) {
    if (linkOk) { if (linkBeat(now)) leds |= 1 << LED_LINK; }
    else if (shellyPaired && (now / 1000) % 2) leds |= 1 << LED_LINK;
  }

  char pinTxt[12];
  if (filmPinText(pinTxt)) {           // Bluetooth pairing: "P 123456" over everything (film mode)
    segRender(pinTxt, seg, 8);
  } else if ((long)(flashUntil - now) > 0) {
    bool pairing = strcmp(flashTxt, "PAir EnL") == 0 || strcmp(flashTxt, "PAir SAF") == 0;
    if (!pairing || blink) segRender(flashTxt, seg, 8); else memset(seg, 0, 8);
  }
  tmShow(seg, cfg.leds ? leds : 0);   // LEdS oFF: the 8 LEDs stay dark
}

void displayTask() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (!panelPresent) return;
  if (!panelDirty && now - last < PANEL_REFRESH_MS) return;
  panelDirty = false;
  last = now;
  if (displayOn()) render();
}

// =================================================================================================
// 10. MAIN
// =================================================================================================

// What must keep running inside pairing (which waits for the Shelly): sound and display
void uiPump() {
  soundTask();
  displayTask();
}

void setup() {
  buzzerBegin();
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);

  settingsLoad();                    // power-on goes straight into the last mode used
  if (!FILM_MODE && cfg.mode == MODE_FILM) cfg.mode = MODE_FSTOP;
  filmLoad();
  pairLoad();
  if (inMode(MODE_FILM)) ui = UI_FILM;
  panelBegin();
  if (LIGHT_PLATE) ledcAttachChannel(LIGHT_PIN, LIGHT_PWM_HZ, 8, LIGHT_LEDC_CH);
  lightApply();

  pinMode(ENC_A, INPUT_PULLUP);      // the HW-040 has its own 10k pull-ups; these only help
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  encState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encISR, CHANGE);
  pinMode(PEDAL_PIN, INPUT_PULLUP);
  delay(30);
  pedalRest = digitalRead(PEDAL_PIN);   // NO or NC pedal: whatever it reads at rest is "released"

  networkLoad();
  safeLoad();
  radioSet(inMode(MODE_FILM));       // one radio per mode

  Serial.print("Devlr Timer fw "); Serial.print(FW_VERSION); Serial.print(" hw "); Serial.println(HW_VERSION);
  if (cfg.ra4) soundPlay(SND_RA4_ON);   // RA-4 kept: says so, stays dark
  else { soundPlay(SND_BOOT); flash(inMode(MODE_FSTOP) ? "dEuLr" : LIST_NAMES[cfg.mode], 900); }
  Serial.println("Serial: the app's recipe commands (RECIPE_BEGIN ... RECIPE_END, LIST, DEL, LOG), DEMO, STATUS, PLAY:<n>");
}

void loop() {
  keysTask();
  knobTask();
  pedalTask();
  serialTask();
  blePoll();
  timerTask();
  filmTask();
  uiTimeouts();
  soundTask();
  displayTask();
  // hello to a Shelly only while nothing runs (it may block up to HTTP_TIMEOUT_MS); 25 Nov: and not while the
  // knob / keys are in use (a check in the middle of turning the knob froze the display)
  bool quietUi = (ui == UI_IDLE || ui == UI_LIST) && !inMode(MODE_FILM) && !resetHeld && !(keysStable & KEY_START) && !soundBusy()
                 && millis() - lastInputMs >= POLL_AFTER_INPUT_MS;   // millis(): lastInputMs may be newer than now
  if (!inMode(MODE_FILM)) linkTask(quietUi);
  delay(LOOP_MS);
}
