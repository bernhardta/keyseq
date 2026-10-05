#pragma once
#include <Arduino.h>

void keyboardSetup();
void keyscanStep();

extern volatile uint64_t keyNotes;