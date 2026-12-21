// Devlr Timer — f-stop arithmetic, kept apart from the hardware so it can be tested on a PC (../devlr_timer_test).
#pragma once
#define TIMER_MATH_VERSION 2      // 2 = fw 2 (seconds mode); the sketch refuses an older copy
#include <math.h>
#include <stdint.h>
#include <stdio.h>

// Times live as an index in 1/24 of a stop around the base time: t = base x 2^(idx/24). The base is 10 s unless
// set in the f-stop MODE views (19 Nov: "um base time ... em intervalos decimais"), 1.0 .. 99.9 s.
// 24 = smallest number divisible by 2, 3, 4, 6, 12 (the F/S steps),
// so 1/2, 1/3, 1/4, 1/6 and 1/12 of a stop are whole numbers of index units: 12, 8, 6, 4, 2.
const int16_t IDX_PER_STOP = 24;
const int16_t IDX_MIN = -79;          // with the 10 s base: 10 x 2^(-79/24) = 1.0 s
const int16_t IDX_HARD_MAX = 159;     // with the 10 s base: 10 x 2^(159/24) = 987 s (the display shows up to 999.9)
const uint32_t BASE_DEFAULT = 100;    // tenths
const uint32_t BASE_MIN = 10, BASE_MAX = 9999;         // 1.0 .. 999.9 s (any f-stop time can become the base)
const uint32_t FSTOP_T_MIN = 10, FSTOP_T_MAX = 9999;   // any f-stop time: 1.0 .. 999.9 s

const uint8_t FS_DENS[] = { 2, 3, 4, 6, 12 };  // F/S: 1/2, 1/3, 1/4, 1/6, 1/12 of a stop (1/12: 25 Nov)
const uint8_t FS_COUNT = sizeof(FS_DENS) / sizeof(FS_DENS[0]);

inline int16_t fsStep(uint8_t den) { return IDX_PER_STOP / den; }            // index units per F/S step
inline int16_t knobStep(uint8_t den, bool fine) { int16_t s = fsStep(den); return fine ? s / 2 : s; }

// Exposure time in tenths of a second, rounded: what the display shows is what the lamp gets
inline uint32_t idxToTenths(int16_t idx, uint32_t base = BASE_DEFAULT) {
  double t = base * pow(2.0, idx / (double)IDX_PER_STOP);   // tenths
  return (uint32_t)floor(t + 0.5);
}

// The index range of a base: every time between 1.0 and 999.9 s
inline int16_t idxMin(uint32_t base = BASE_DEFAULT) {
  int16_t i = (int16_t)floor(IDX_PER_STOP * log2((double)FSTOP_T_MIN / base)) - 1;
  while (idxToTenths(i, base) < FSTOP_T_MIN) i++;
  return i;
}
inline int16_t idxMax(uint32_t base = BASE_DEFAULT) {
  int16_t i = (int16_t)ceil(IDX_PER_STOP * log2((double)FSTOP_T_MAX / base)) + 1;
  while (idxToTenths(i, base) > FSTOP_T_MAX) i--;
  return i;
}

// The knob in f-stops: `steps` clicks of k index units, on the grid of the base (multiples of k from it), stopping at
// the last one inside [lo, hi]. 16 Dec: off the grid (set at 1/6, then F/S 1/3) the first click lands on the
// next grid point in its direction, so the base can always be reached again (before: +1/6, +1/2... never 0).
inline int16_t idxTurn(int16_t idx, int16_t steps, int16_t k, int16_t lo, int16_t hi) {
  if (!steps || k <= 0) return idx;
  int16_t d = steps > 0 ? 1 : -1, n = steps > 0 ? steps : -steps;
  int16_t r = ((idx % k) + k) % k, t = idx;
  if (r) { t = d > 0 ? idx + (k - r) : idx - r; n--; }   // the first click: onto the grid
  t += d * n * k;
  while (t > hi) t -= k;                                   // the last grid point inside the range
  while (t < lo) t += k;
  if ((d > 0 && t < idx) || (d < 0 && t > idx)) return idx; // nothing further that way
  return t;
}

inline int16_t clampIdx(int16_t idx, uint32_t base = BASE_DEFAULT) {
  int16_t lo = idxMin(base), hi = idxMax(base);
  if (idx < lo) return lo;
  if (idx > hi) return hi;
  return idx;
}

// The index whose time is nearest `tenths` on `base` (18 Dec, split grade: the memory not on the display keeps its
// time when the base moves; it lands on the nearest 1/24 stop, at most ~1.5% off)
inline int16_t idxNear(uint32_t tenths, uint32_t base) {
  int16_t i = (int16_t)floor(IDX_PER_STOP * log2((double)tenths / base) + 0.5), best = i;
  long bd = -1;
  for (int16_t k = i - 1; k <= i + 1; k++) {
    long d = (long)idxToTenths(k, base) - (long)tenths;
    if (d < 0) d = -d;
    if (bd < 0 || d < bd) { bd = d; best = k; }
  }
  return clampIdx(best, base);
}

// How many strips go below the time on the display: half of them (centred; n even: one more above), fewer when
// that would go under the shortest time, more when the top would pass the longest (19 Nov: 3 s with 2 s
// steps gave "rAnGE"). The time on the display is always one of the strips. -1 = n strips don't fit at all.
inline int stripsBelow(long t, long step, uint8_t n, long tMin, long tMax) {
  long below = (n - 1) / 2;
  if (t - below * step < tMin) below = (t - tMin) / step;                 // shift up
  if (t + (long)(n - 1 - below) * step > tMax) below = n - 1 - (tMax - t) / step;   // shift down
  if (below < 0 || t - below * step < tMin || t + (long)(n - 1 - below) * step > tMax) return -1;
  return (int)below;
}

// Test strip of n strips, F/S step 1/den, around idx (centred when it fits, see stripsBelow).
// Strip i gets cum[i] tenths in total; the lamp is on inc[i] = cum[i] - cum[i-1] for it (the card covers
// one more strip each time, so the strips already covered keep what they had).
// Returns false if a strip would fall outside the time range (nothing is written then).
const uint8_t STRIPS_MIN = 2;
const uint8_t STRIPS_MAX = 7;         // LED 1 is the Shelly link, LEDs 2-8 the strips
inline bool stripPlan(int16_t idx, uint8_t den, uint8_t n, uint32_t cum[], uint32_t inc[], uint32_t base = BASE_DEFAULT) {
  if (n < STRIPS_MIN || n > STRIPS_MAX) return false;
  int16_t s = fsStep(den);
  int below = stripsBelow(idx, s, n, idxMin(base), idxMax(base));
  if (below < 0) return false;
  int16_t first = idx - (int16_t)below * s;
  uint32_t prev = 0;
  for (uint8_t i = 0; i < n; i++) {
    cum[i] = idxToTenths(first + i * s, base);
    if (cum[i] <= prev) return false;   // can't happen with s >= 4, but never send a zero exposure
    inc[i] = cum[i] - prev;
    prev = cum[i];
  }
  return true;
}

// Beats during an exposure of totalMs (metronome): a tick on every whole second since the lamp went on
// (accented every 5th), except in the last 3 s, where pips at T-3, T-2 and T-1 take their place.
// nextBeat() returns the time (ms since the lamp went on) of the first beat after `afterMs`, and its kind;
// -1 when there are none left.
enum BeatKind : uint8_t { BEAT_TICK, BEAT_TICK5, BEAT_PIP };
const long BEAT_MIN_GAP_MS = 350;     // no beat closer than this to the start, the end or a pip
inline long nextBeat(long totalMs, long afterMs, BeatKind* kind) {
  long best = -1;
  // ticks
  for (long k = afterMs / 1000 + 1; k * 1000 < totalMs; k++) {
    long t = k * 1000;
    if (t <= afterMs) continue;
    if (t > totalMs - 3000 - BEAT_MIN_GAP_MS) break;     // the pips take over
    best = t;
    if (kind) *kind = (k % 5 == 0) ? BEAT_TICK5 : BEAT_TICK;
    break;
  }
  // pips
  for (int p = 3; p >= 1; p--) {
    long t = totalMs - p * 1000L;
    if (t < BEAT_MIN_GAP_MS || t <= afterMs) continue;
    if (best < 0 || t < best) { best = t; if (kind) *kind = BEAT_PIP; }
    break;
  }
  return best;
}

// ---- seconds mode (fw 2, film-mode-spec §1.4b): linear time in tenths -------------------------------
const uint32_t SEC_MIN = 1;           // 0.1 s
const uint32_t SEC_MAX = 59990;       // 99:59 (15 Dec: was 59:00; long UV exposures for alternative processes)
const uint8_t SEC_STEPS[] = { 10, 20, 30, 50, 100 };   // strip step: 1 · 2 · 3 · 5 · 10 s (tenths)
const uint8_t SEC_STEP_COUNT = sizeof(SEC_STEPS) / sizeof(SEC_STEPS[0]);

// Knob with acceleration: the step follows the time between clicks
// 19 Nov ("acelera muito rápido"): halved, now that every click counts (was 150 / 60 ms with one step per 2 clicks)
const uint16_t ACC_SLOW_MS = 70, ACC_FAST_MS = 30;
inline uint32_t secKnobStep(uint32_t tenths, uint32_t dtMs) {
  if (tenths >= 6000) {                             // from 10 min (15 Dec): 10 s · 30 s · 1 min, so 99 min is reachable
    if (dtMs > ACC_SLOW_MS) return 100;
    return dtMs >= ACC_FAST_MS ? 300 : 600;
  }
  bool high = tenths >= 600;                        // from 60 s the steps are 10× bigger
  if (dtMs > ACC_SLOW_MS) return high ? 10 : 1;     // slow: 0.1 s (1 s above 60 s)
  if (dtMs >= ACC_FAST_MS) return high ? 100 : 10;  // medium: 1 s (10 s)
  return high ? 300 : 50;                           // fast: 5 s (30 s)
}
// One knob click of `dir` (+1/-1); after a step > 0.1 s the value snaps to that step's grid
inline uint32_t secTurn(uint32_t tenths, int dir, uint32_t dtMs) {
  uint32_t st = secKnobStep(tenths, dtMs);
  int64_t v = (int64_t)tenths;
  if (st > 1) {
    int64_t snapped = (v / st) * st;                // down to the grid
    if (dir > 0) v = snapped + st;
    else v = (snapped == v) ? v - st : snapped;
  } else v += dir;
  if (v < (int64_t)SEC_MIN) v = SEC_MIN;
  if (v > (int64_t)SEC_MAX) v = SEC_MAX;
  return (uint32_t)v;
}
// Linear test strip (19 Nov: "6 strips at 3 s = 3 s each"): the 1st strip gets the time on the display,
// each next one `step` tenths more (3 s, 3 s steps, 6 strips -> 3 6 9 12 15 18 s; the lamp is on 3 s each time).
// Cumulative, as the f-stop strips. False if the last strip would pass the longest time.
inline bool secStripPlan(uint32_t t, uint8_t step, uint8_t n, uint32_t cum[], uint32_t inc[]) {
  if (n < STRIPS_MIN || n > STRIPS_MAX || t < SEC_MIN) return false;
  if (t + (uint32_t)(n - 1) * step > SEC_MAX) return false;
  uint32_t prev = 0;
  for (uint8_t i = 0; i < n; i++) {
    cum[i] = t + (uint32_t)i * step;
    inc[i] = cum[i] - prev;
    prev = cum[i];
  }
  return true;
}
// Text of a time: "  12.5" up to 999.9 s, then minutes.seconds "16.40" (the dot is the colon)
// 15 Dec ("reading seconds past a certain point is hard for slow humans"): the seconds mode goes to minutes
// at 2 min; f-stops only when the seconds no longer fit. Counting down, a time that began in minutes stays in
// minutes down to 1 min, so it reads 2.00, 1.59 ... 1.00, 59.9 and doesn't jump back to 119.9.
const uint32_t MIN_FROM = 10000;       // tenths: from here on a time reads minutes.seconds
const uint32_t MIN_FROM_SEC = 1200;    // seconds mode
const uint32_t MIN_FROM_DOWN = 600;    // seconds mode, counting down from 2 min or more
inline void timeText(uint32_t tenths, char* out, uint8_t size, uint32_t minFrom = MIN_FROM) {
  if (tenths < minFrom) snprintf(out, size, "%3lu.%lu", (unsigned long)(tenths / 10), (unsigned long)(tenths % 10));
  else { uint32_t s = (tenths + 5) / 10; snprintf(out, size, "%2lu.%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60)); }
}
