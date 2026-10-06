#pragma once
#include <Arduino.h>

//used for keyboard.cpp
extern volatile bool interrupt_colcycleFlag;
extern volatile bool active_colcycleFlag;

// Setup
void scanSetup();

// Scan-cycle servicing
bool scanStartPending();
bool scanEndPending();
bool scanFinishCycle();

// Frame-buffer interface
uint8_t* scanBuildFrame();
void scanCommitFrame();