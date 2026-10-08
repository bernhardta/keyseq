// Cryptwarbler KeySeq — Primary Controller
// Top-level coordinator for the MT-240 scan follower, keyboard, sequencer,
// menu/command system, secondary MT-240 link, and note rendering and output.

// Notes are held as 64-bit masks (bit 0 = C1 ... bit 60 = C6).
// The keyboard mask comes from scanning a separate keyboard, and the sequencer mask
// from a list of note events clocked by the MT-240 scan cycle.
// Once per scan cycle, the two masks are combined and rendered into a frame (11 columns x 6 rows).
// As the MT-240 strobes each column line, interrupts drive the row lines with that column's notes,
// emulating key presses.
// The combined note mask is optionally routed to a secondary Arduino via an i2c link,
// which independently emulates key presses on a secondary MT-240.
// A 3-digit menu (encoder, buttons, 7-segment display) selects the song, tempo, and routing.

#include <Arduino.h>
#include <Wire.h> // i2c

#include "scan.h"       // Scan: column interrupts, row outputs, frame buffers.
#include "keyboard.h"   // Keyboard: reads the separate keyboard (via i2c) into keyNotes.
#include "sequencer.h"  // Sequencer: plays the selected song into seqNotes, clocked by the scan cycle.
#include "menu.h"       // Menu: encoder, buttons, and 7-segment display for entering 3-digit commands.
#include "link.h"       // Link: sends the secondary MT-240's note mask to the secondary Arduino.
#include "output.h"     // Output: combines and routes the note masks, renders the next frame.

#include "commands.h"   // Commands: decodes menu commands (song select, tempo, routing).

// Note: order matters (rows off before sequencer reset, i2c before mcp config).
void setup() {
  scanSetup();           // Scan: row outputs off, column sense inputs + interrupts.
  sequencerReset();      // Sequencer: clear seqNotes, go to start of default song.
  Wire.begin();          // I2C init at 400khz.
  Wire.setClock(400000);
  keyboardSetup();       // Keyboard: octave outputs + mcp23017 config.
  menuSetup();           // Menu: encoder, buttons, 7-seg.
}

// Ordered by priority, returning early so the scan follower is always checked first.
void loop() {

  // 1. Start of scan cycle.
  // The col0 isr only raises a flag (it cannot start a timer itself),
  // so the loop picks the flag up here and starts the pre-pulse timeout for it.
  if (scanStartPending()){ // Scan: col0 flag raised, starts the pre-pulse timeout.
    return;
  }

  // 2. End of scan cycle.
  // The last column isr (col10) raises a flag. The rows must stay driven until col10 is over.
  // Loop waits it out here, then advances the sequencer and prepares the next frame.
  if (scanEndPending()){     // Scan: col10 flag raised.
    if (!scanFinishCycle()){ // Scan: still inside col10, otherwise clears the rows and the flag.
      return;
    }
    sequencerClockStep();    // Sequencer: clock step, once per scan cycle.
    outputUpdate();          // Output: combine + route notes, render and commit the next frame.
    return;
  }

  // 3. Idle-time services.
  // Slower polling and i2c work, kept out of the scan cycle so it cannot delay the row outputs.
  if (!scanIsActive()) {     // Scan: no scan cycle running.
    keyscanStep();           // Keyboard: step to / read one octave of the separate keyboard.
    menuService();           // Menu: poll encoder + buttons, update 7-seg.
    commandService();        // Commands: handle a completed menu command.
    secondaryLink();         // Link: send the secondary MT-240's notes, once per scan cycle.
  }
}
