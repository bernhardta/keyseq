#pragma once
#include <Arduino.h>

// Initialize the I2C connection to the primary Arduino.
void linkSetup();

// Copies the most recently received note mask into notes.
// Returns true only when a new note mask has arrived.
bool linkReadNotes(uint64_t& notes);