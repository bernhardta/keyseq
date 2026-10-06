#include "commands.h"
#include "menu.h"
#include "sequencer.h"
#include "routing.h"

volatile uint32_t tempo = 255;            // user set, range 0 to 255. (255 - tempo) ranges from 255 to 0

uint32_t commandGetTempo() {
    return tempo;
}

//*** menu: command handler ***
void commandService() {
  uint16_t command = menuSelection;
  if (!menuSelectionFlag) return;   // no event
  menuSelectionFlag = false;        // consume event

  uint8_t A = (command >> 8) & 0xF; // extract digits
  uint8_t B = (command >> 4) & 0xF;
  uint8_t C = command & 0xF;

  // song select
if (command <= 6) {
    sequencerSelectSong((uint8_t)command);
}

// tempo
else if (A == 0 && B == 3) {
    tempo = 255 - (18 - (C * 2));
}

  // tempo
  else if (A == 0 && B == 3) {      // 0 3 x
    tempo = 255 - (18-(C*2));
  }

  // keyboard routing
  if (command == 0x020) routingSetRoute(KEYSEQ_ROUTE_NONE);
  else if (command == 0x021) routingSetRoute(KEYSEQ_ROUTE_A);
  else if (command == 0x022) routingSetRoute(KEYSEQ_ROUTE_B);
  else if (command == 0x023) routingSetRoute(KEYSEQ_ROUTE_BOTH);

  // drone-mode relay (temporarily disabled)
  //if (command == 0x010) relayToggle(0); // relays[0]

  // end of menu handler
  menuSelection =  0xFFF;           // reset menu selection
  return;
}