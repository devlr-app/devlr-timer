// Devlr Timer — film mode: not in this build.
// Film mode (Devlr film-development recipes over Bluetooth) is part of the official firmware only, flashed
// from devlr.app/timer. This stub keeps the sketch compiling as an f-stop / seconds timer.
#pragma once
#define FILM_MODE 0

bool filmModeOn = false;
bool filmLogOn = false;

inline uint8_t pairCount() { return 0; }
inline void pairClearAll() {}
inline bool filmProgramActive() { return false; }
inline bool ilfordWashAvailable() { return false; }
inline void ilfordWash(unsigned long) {}
inline bool filmRunning() { return false; }
inline bool filmDoneAck() { return false; }
