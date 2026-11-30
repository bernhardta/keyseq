// Scan: follows the MT-240's column strobes and drives the row lines to emulate key presses.
// The loop starts and finishes each scan cycle, and Output supplies the next frame.

#pragma once
#include <Arduino.h>

void scanSetup();            // Row outputs off, column sense inputs and interrupts attached.

// Scan cycle state machine, polled from loop().
bool scanInterruptPending(); // True if a scan-start flag is raised and not yet picked up.
bool scanStartPending();     // True if a scan-start flag was picked up and the pre-pulse timeout started.
bool scanIsActive();         // True from the confirmed start of the scan cycle until the last column begins.
bool scanEndPending();       // True once the last column has begun, until scanFinishCycle() succeeds.
bool scanFinishCycle();      // True once the last column has ended, clears the rows and the flag.

// Frame buffers: 11 column bytes each, bits 0 to 5 are the rows.
uint8_t* scanBuildFrame();   // The frame not being driven, safe to write.
void scanCommitFrame();      // Swaps the built frame in as the active frame.