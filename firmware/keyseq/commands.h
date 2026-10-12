// Commands: decodes the 3-digit commands entered in Menu.
// 00X selects song X, 
// 1XX sets the tempo (00 = slowest ... 99 = fastest)
// 20X sets the routing.

#pragma once
#include <Arduino.h>

// Called from loop() when idle. Handles a newly entered command, if there is one, and clears it.
void commandService(); 