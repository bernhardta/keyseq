// Routing: selects which MT-240 receives the notes.
// A is the primary MT-240 (driven by Scan), B is the secondary MT-240 (sent over Link).

#pragma once
#include <Arduino.h>

enum KeySeqRoute : uint8_t {
    KEYSEQ_ROUTE_NONE = 0b00, // both off
    KEYSEQ_ROUTE_A    = 0b01, // primary on
    KEYSEQ_ROUTE_B    = 0b10, // secondary on
    KEYSEQ_ROUTE_BOTH = 0b11  // both on
};

void routingSetRoute(KeySeqRoute route); // Sets the active route. Default is both.

// Splits the note mask into one mask per MT-240. An MT-240 that is not routed gets 0 (no notes).
void routingApply(
    uint64_t notes,
    uint64_t& notesA,
    uint64_t& notesB
);