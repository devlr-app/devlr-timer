// Host test of timer_math.h:  make   (g++ only, no Arduino)
#include <cstdio>
#include <cassert>
#include <cstring>
#include "../devlr_timer/timer_math.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

int main() {
  // times: 10 s at 0, a stop doubles, thirds as on any f-stop table
  CHECK(idxToTenths(0) == 100);
  CHECK(idxToTenths(24) == 200);
  CHECK(idxToTenths(-24) == 50);
  CHECK(idxToTenths(8) == 126);     // +1/3 stop = 12.6
  CHECK(idxToTenths(16) == 159);    // +2/3 = 15.9
  CHECK(idxToTenths(IDX_MIN) == 10);
  // 16 Dec: the knob on the base's grid; off it (+1/6 = 4, now F/S 1/3 = 8) the first click snaps
  CHECK(idxTurn(4, +1, 8, -200, 200) == 8 && idxTurn(4, -1, 8, -200, 200) == 0);
  CHECK(idxTurn(4, -2, 8, -200, 200) == -8 && idxTurn(-4, +1, 8, -200, 200) == 0);
  CHECK(idxTurn(0, +3, 8, -200, 200) == 24 && idxTurn(16, -2, 8, -200, 200) == 0);
  CHECK(idxTurn(16, +5, 8, -200, 30) == 24);          // stops at the last grid point inside the range
  CHECK(idxTurn(24, +1, 8, -200, 30) == 24);          // nothing further: stays (the caller beeps)
  CHECK(idxTurn(28, +1, 8, -200, 30) == 28 && idxTurn(28, -1, 8, -200, 30) == 24);
  CHECK(idxToTenths(IDX_HARD_MAX) <= 9999);
  CHECK(knobStep(3, false) == 8 && knobStep(3, true) == 4 && knobStep(4, true) == 3 && knobStep(6, true) == 2);

  // strip of 7 at 1/3 around 10 s: 5.0 6.3 7.9 10.0 12.6 15.9 20.0
  uint32_t cum[STRIPS_MAX], inc[STRIPS_MAX];
  CHECK(stripPlan(0, 3, 7, cum, inc));
  uint32_t want[] = { 50, 63, 79, 100, 126, 159, 200 };
  uint32_t sum = 0;
  for (int i = 0; i < 7; i++) { CHECK(cum[i] == want[i]); sum += inc[i]; CHECK(inc[i] > 0); }
  CHECK(sum == 200);                // the last strip gets the full total
  printf("strip 7 x 1/3 @10s:"); for (int i = 0; i < 7; i++) printf(" +%u.%u", inc[i] / 10, inc[i] % 10); printf("\n");
  CHECK(stripPlan(0, 2, 4, cum, inc) && cum[0] == 71 && cum[3] == 200);   // even: one more above
  CHECK(stripPlan(IDX_MIN, 3, 7, cum, inc) && cum[0] == 10);   // at the shortest time: the strip goes up from it
  CHECK(stripPlan(IDX_HARD_MAX, 3, 7, cum, inc) && cum[6] == idxToTenths(IDX_HARD_MAX));   // at the longest: down
  CHECK(!stripPlan(0, 3, 8, cum, inc));          // too many strips
  // base time (19 Nov): the scale goes around it
  CHECK(idxMin() <= IDX_MIN && idxToTenths(idxMin()) == 10 && idxMax() == IDX_HARD_MAX);
  CHECK(idxToTenths(0, 125) == 125 && idxToTenths(24, 125) == 250 && idxToTenths(8, 125) == 157);
  CHECK(idxToTenths(idxMin(125), 125) >= 10 && idxToTenths(idxMin(125) - 1, 125) < 10);
  CHECK(idxToTenths(idxMax(125), 125) <= 9999 && idxToTenths(idxMax(125) + 1, 125) > 9999);
  CHECK(clampIdx(-500, 999) == idxMin(999) && clampIdx(500, 10) == idxMax(10));
  CHECK(stripPlan(0, 3, 7, cum, inc, 125) && cum[3] == 125 && cum[6] == 250);

  // metronome: 10 s -> ticks 1..6, pips at 7 8 9; 5th tick accented
  BeatKind k; long t = 0; int ticks = 0, pips = 0, acc = 0;
  printf("beats 10 s:");
  while ((t = nextBeat(10000, t, &k)) >= 0) {
    printf(" %ld%s", t, k == BEAT_PIP ? "p" : k == BEAT_TICK5 ? "*" : "");
    if (k == BEAT_PIP) pips++; else ticks++;
    if (k == BEAT_TICK5) acc++;
  }
  printf("\n");
  CHECK(ticks == 6 && pips == 3 && acc == 1);
  // 3.5 s: no ticks, pips at 0.5 1.5 2.5
  t = 0; ticks = pips = 0;
  while ((t = nextBeat(3500, t, &k)) >= 0) { if (k == BEAT_PIP) pips++; else ticks++; }
  CHECK(ticks == 0 && pips == 3);
  // 2.2 s: pips at 0.2 (too close to start: skipped), 1.2 -> 1 pip... and 0.2 skipped
  t = 0; pips = 0; while ((t = nextBeat(2200, t, &k)) >= 0) pips++;
  CHECK(pips == 1);
  // 12.6 s: ticks 1..9 (9.0 is 3.6 before the end), pips 9.6 10.6 11.6
  t = 0; ticks = pips = 0; printf("beats 12.6 s:");
  while ((t = nextBeat(12600, t, &k)) >= 0) { printf(" %ld%s", t, k == BEAT_PIP ? "p" : ""); if (k == BEAT_PIP) pips++; else ticks++; }
  printf("\n");
  CHECK(pips == 3 && ticks == 9);

  // ---- seconds mode ----
  CHECK(secTurn(100, +1, 500) == 101);              // slow: 0.1 s
  CHECK(secTurn(100, +1, 100) == 101);              // 100 ms between clicks is still slow (19 Nov)
  CHECK(secTurn(123, +1, 50) == 130);              // medium: snaps up to the next 1 s
  CHECK(secTurn(123, -1, 50) == 120);              // ...and down
  CHECK(secTurn(130, +1, 20) == 150);               // fast: 5 s grid
  CHECK(secTurn(600, +1, 500) == 610);              // above 60 s slow = 1 s
  CHECK(secTurn(615, +1, 50) == 700);              // medium above 60 s = 10 s grid
  CHECK(secTurn(1, -1, 500) == 1 && secTurn(SEC_MAX, +1, 20) == SEC_MAX);
  { uint32_t t = 100; for (int i = 0; i < 7; i++) t = secTurn(t, +1, 20); CHECK(t == 450); }   // 10 -> 45 s in 7 fast clicks
  CHECK(secStripPlan(80, 20, 5, cum, inc) && cum[0] == 80 && cum[4] == 160 && inc[0] == 80 && inc[1] == 20);
  // 19 Nov: 3 s, 3 s steps, 6 strips = 3 6 9 12 15 18 s, the lamp on 3 s each time
  CHECK(secStripPlan(30, 30, 6, cum, inc) && cum[0] == 30 && cum[5] == 180);
  { bool same = true; for (int i = 0; i < 6; i++) same &= inc[i] == 30; CHECK(same); }
  CHECK(secStripPlan(1, 10, 7, cum, inc) && cum[0] == 1 && cum[6] == 61);
  CHECK(!secStripPlan(SEC_MAX, 100, 5, cum, inc));                                            // past 99:59
  CHECK(secTurn(6000, +1, 500) == 6100 && secTurn(6000, +1, 50) == 6300 && secTurn(6000, +1, 20) == 6600);   // from 10 min: 10 s / 30 s / 1 min
  CHECK(secTurn(59900, +1, 20) == SEC_MAX);
  char b[12];
  timeText(125, b, sizeof(b)); CHECK(strcmp(b, " 12.5") == 0);
  timeText(10000, b, sizeof(b)); CHECK(strcmp(b, "16.40") == 0);
  timeText(35400, b, sizeof(b)); CHECK(strcmp(b, "59.00") == 0);
  timeText(SEC_MAX, b, sizeof(b)); CHECK(strcmp(b, "99.59") == 0);
  printf(fails ? "%d FAILED\n" : "all ok\n", fails);
  // 18 Dec, split grade: a memory keeps its time when the base moves
  CHECK(idxNear(200, 100) == 24 && idxNear(100, 200) == -24 && idxNear(126, 100) == 8);
  CHECK(idxToTenths(idxNear(141, 157), 157) >= 139 && idxToTenths(idxNear(141, 157), 157) <= 143);
  CHECK(idxNear(5, 100) == idxMin(100) && idxNear(20000, 100) == idxMax(100));   // out of range: the end
  for (int16_t i = -79; i <= 150; i++) CHECK(idxNear(idxToTenths(i, 100), 100) == i || idxToTenths(idxNear(idxToTenths(i, 100), 100), 100) == idxToTenths(i, 100));
  return fails ? 1 : 0;
}
