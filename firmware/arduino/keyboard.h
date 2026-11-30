// Keyboard: scans the separate keyboard into keyNotes.
// One octave is selected at a time and its 13 keys are read through an mcp23017 (i2c)
// With debounce.

#pragma once
#include <Arduino.h>

void keyboardSetup(); // Octave select outputs and mcp23017 config. Needs Wire.begin() first.
void keyboardStep();   // Called from loop() when idle. Steps to the next octave or reads the current one.

// Note mask of the keys currently held (bit 0 = C1 ... bit 60 = C6). Written by Keyboard, read by Output.
extern volatile uint64_t keyNotes;