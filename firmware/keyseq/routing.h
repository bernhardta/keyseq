#pragma once

#include <Arduino.h>

enum KeySeqRoute : uint8_t {
    KEYSEQ_ROUTE_NONE = 0b00,
    KEYSEQ_ROUTE_A    = 0b01,
    KEYSEQ_ROUTE_B    = 0b10,
    KEYSEQ_ROUTE_BOTH = 0b11
};

void routingSetRoute(KeySeqRoute route);

void routingApply(
    uint64_t notes,
    uint64_t& notesA,
    uint64_t& notesB
);