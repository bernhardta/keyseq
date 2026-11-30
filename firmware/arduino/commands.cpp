#include <Arduino.h>

#include "commands.h"
#include "menu.h"
#include "sequencer.h"
#include "routing.h"

// Decodes and runs the command entered in Menu, then resets the selection.
// The command is encoded as one BCD digit per nibble, e.g. 0x123 for 123.
void commandService() {
  uint16_t command = menuSelection;   // Menu: the last entered command.
  if (!menuSelectionFlag) return;     // Menu: no new command entered.
  menuSelectionFlag = false;          // Menu: consume the event.

  uint8_t A = (command >> 8) & 0xF;   // Hundreds
  uint8_t B = (command >> 4) & 0xF;   // Tens
  uint8_t C = command & 0xF;          // Ones

  // Song select: 0XX, for songs 0 to 99. Unknown song numbers are ignored by Sequencer.
  if (A == 0) {
    sequencerSelectSong((B * 10) + C); // Sequencer: switch to song XX.
  }

  // Tempo: 1XX, where 100 is the slowest and 199 is the fastest (default).
  else if (A == 1) {
    uint32_t level = (B * 10) + C;   // 0 to 99.
    sequencerSetTempo(156 + level);  // Sequencer: tempo 156 to 255, each step down adds one scan cycle per tick.
  }

  // Routing: 20X selects which MT-240 receives the notes.
  if (command == 0x200) routingSetRoute(KEYSEQ_ROUTE_NONE);       // Routing: no MT-240.
  else if (command == 0x201) routingSetRoute(KEYSEQ_ROUTE_A);     // Routing: primary MT-240 only.
  else if (command == 0x202) routingSetRoute(KEYSEQ_ROUTE_B);     // Routing: secondary MT-240 only.
  else if (command == 0x203) routingSetRoute(KEYSEQ_ROUTE_BOTH);  // Routing: both MT-240s.

  // Song loop: 21X, 0 = ignore LOOP_SONG events, 1 = follow them (default).
  else if (command == 0x210) sequencerSetSongLoop(false);         // Sequencer: play through to the end of the song.
  else if (command == 0x211) sequencerSetSongLoop(true);          // Sequencer: jump back to the start at LOOP_SONG.

  menuSelection = 0xFFF;              // Menu: reset the selection to "no command".
  return;
}
