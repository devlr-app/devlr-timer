// Devlr Timer — film mode: not in this build (see film_mode.h).
// The timer runs on Wi-Fi only: f-stops, seconds, test strips and the Shelly plugs.
#pragma once

void filmModeTap() {}
void filmResetKey() {}
void filmStartKey() {}
void filmKnobTurn(int16_t) {}
void filmKnobTap() {}
void filmPourQuiet() {}
void filmLoad() {}
void pairLoad() {}
void filmTask() {}
void blePoll() {}
void bleNotifyEvent(const char*) {}
bool bleConnected() { return false; }
void bleDrop() {}
bool filmPinText(char*) { return false; }
void filmDisplay(uint8_t*, uint8_t&) {}

void radioSet(bool) {                // Wi-Fi only
  networkBegin();
  Serial.println("Radio: WiFi (Shelly)");
}

// Serial: only VERSION in this build (FW:<n>, then HW:<n>)
void serialTask() {
  static char line[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (!len) continue;
      line[len] = 0; len = 0;
      if (strcmp(line, "VERSION") == 0) { Serial.print("> FW:"); Serial.println(FW_VERSION); Serial.print("> HW:"); Serial.println(HW_VERSION); }
      else Serial.println("> ERR:UNKNOWN");
    } else if (len < sizeof(line) - 1) line[len++] = c;
  }
}
