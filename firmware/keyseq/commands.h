// Commands: decodes the 3-digit commands entered in Menu.
// 0XX selects song XX,
// 1XX sets the tempo (00 = slowest ... 99 = fastest)
// 20X sets the routing.
// 21X disables (0) or enables (1, default) the song's LOOP_SONG events.

#pragma once
#include <Arduino.h>

// Called from loop() when idle. Handles a newly entered command, if there is one, and clears it.
void commandService(); 