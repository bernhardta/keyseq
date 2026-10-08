#pragma once
#include <Arduino.h>

// Initialize MT-240 B scan sensing, row outputs, and interrupts.
void scanSetup();

// Service a pending COL0 interrupt and schedule scan start.
// Returns true if a pending scan-start event was consumed.
bool scanStartPending();

// True when COL10 has been reached and end-of-cycle cleanup is pending.
bool scanEndPending();

// Finish the current scan cycle once COL10 has fully elapsed.
// Returns true when cleanup completed.
bool scanFinishCycle();

uint8_t* scanBuildFrame();
void scanCommitFrame();
bool scanIsActive();