// Relay: switches the relay outputs (currently one, the drone switch).
// temporarily disabled

#pragma once
#include <Arduino.h>

void relaySetup();               // Relay pins as outputs, all off.
void relayToggle(uint8_t index); // Toggles one relay.