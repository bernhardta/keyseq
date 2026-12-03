// Link: receives the secondary MT-240's note mask from the primary Arduino over i2c.
// The receive handler stores each completed mask, and Output picks it up between scan cycles.

#pragma once
#include <Arduino.h>

void linkSetup();                    // Joins the i2c bus and attaches the receive handler.
bool linkReadNotes(uint64_t& notes); // Copies the latest note mask (bit 0 = C1 ... bit 60 = C6) into notes. True only if it is new.
