#pragma once
#include <Arduino.h>

void scanSetup();

bool scanStartPending();
bool scanInterruptPending();
bool scanIsActive();
bool scanEndPending();
bool scanFinishCycle();

// Frame-buffer
uint8_t* scanBuildFrame();
void scanCommitFrame();