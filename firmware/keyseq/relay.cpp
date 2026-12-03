#include "relay.h"

// Relay outputs: each relay has a pin and remembers its current state.
struct Relay {
    uint8_t relay_pin;
    bool relay_state;  // True = on.
};

static Relay relays[] = {
    {24, false},       // relays[0]: drone switch.
};

// Sets every relay pin as an output and switches it off.
void relaySetup(){
  for (auto &r : relays) {
    pinMode(r.relay_pin, OUTPUT);
    digitalWrite(r.relay_pin, LOW);
  }
}

// Switches one relay to the opposite state.
void relayToggle(uint8_t index)
{
    relays[index].relay_state = !relays[index].relay_state;

    digitalWrite(
        relays[index].relay_pin,
        relays[index].relay_state ? HIGH : LOW
    );
}
