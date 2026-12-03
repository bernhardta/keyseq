#include "routing.h"

// Route bits: each bit of a KeySeqRoute switches one MT-240 on.
constexpr uint8_t CASIO_A_BIT = 0b01;  // Primary MT-240.
constexpr uint8_t CASIO_B_BIT = 0b10;  // Secondary MT-240.

static volatile KeySeqRoute activeRoute = KEYSEQ_ROUTE_BOTH;  // Set by Commands, read by Output once per scan cycle.

// Sets the active route, called from Commands (20X).
void routingSetRoute(KeySeqRoute route) {
    activeRoute = route;
}

// Gives each MT-240 the full note mask if its route bit is set, otherwise 0 (no notes).
void routingApply(
    uint64_t notes,
    uint64_t& notesA,
    uint64_t& notesB
) {
    KeySeqRoute route = activeRoute;  // Read once, so both masks use the same route.

    notesA = (route & CASIO_A_BIT) ? notes : 0;
    notesB = (route & CASIO_B_BIT) ? notes : 0;
}
