// Link: sends the secondary MT-240's note mask to the secondary Arduino over i2c.
// Output queues the mask at the end of each scan cycle, and the loop sends it during idle time.

#pragma once
#include <Arduino.h>

void secondaryLinkQueueNotes(uint64_t notes); // Stores the note mask (bit 0 = C1 ... bit 60 = C6) to be sent.
void secondaryLink();                         // Called from loop() when idle. Sends each queued mask once, as 8 bytes, lsb first.