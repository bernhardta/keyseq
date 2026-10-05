#include "routing.h"

constexpr uint8_t CASIO_A_BIT = 0b01;
constexpr uint8_t CASIO_B_BIT = 0b10;

static volatile KeySeqRoute activeRoute = KEYSEQ_ROUTE_BOTH;

void routingSetRoute(KeySeqRoute route) {
    activeRoute = route;
}

void routingApply(
    uint64_t notes,
    uint64_t& notesA,
    uint64_t& notesB
) {
    KeySeqRoute route = activeRoute;

    notesA = (route & CASIO_A_BIT) ? notes : 0;
    notesB = (route & CASIO_B_BIT) ? notes : 0;
}