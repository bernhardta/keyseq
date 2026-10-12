// Output: Combines the keyboard and sequencer note masks and applies Routing, 
// renders the primary MT-240's frame for Scan and queues the secondary MT-240's mask for Link.

#pragma once
#include <Arduino.h>

void outputUpdate(); // Called from loop() once per scan cycle, after the last column.