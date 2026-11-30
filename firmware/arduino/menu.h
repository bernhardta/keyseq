// Menu: rotary encoder, enter and clear buttons, and 7-segment display for entering 3-digit commands.
// The encoder picks a digit and enter commits it. The third enter hands the command to Commands.

#pragma once
#include <Arduino.h>

void menuSetup();   // Encoder, button, and display pins.
void menuService(); // Called from loop() when idle. Polls the encoder and buttons, updates the display when it changes.

// Last entered command, one digit per nibble (0x123 = digits 1, 2, 3). 0xFFF = none.
extern uint16_t menuSelection;

// True when menuSelection holds a new command. Set by Menu, cleared by Commands.
extern volatile bool menuSelectionFlag;