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

// The column interrupts (in Scan) do the time-critical work: driving the row lines as the
// MT-240 strobes each column. The rest is handed to the loop by raising flags, which the loop
// services in three parts ordered by priority. Parts 1 and 2 return early, so every pass
// re-checks the scan flags before any idle-time work.
void loop() {

// 1. Start of scan cycle: After a short pre-pulse timer to verify a real scan cycle, 
//    lets the interrupts in Scan follow the MT240 column strobe and drive the current frame.
  if (scanStartPending()){ // Scan: start-pending flag raised, starts the pre-pulse timeout.
    return;
  }

// 2. End of scan cycle: waits out the last column and releases the rows, then clocks the
//    sequencer one step and renders the next frame from the keyboard and sequencer notes.
  if (scanEndPending()){     // Scan: end-pending flag raised, indicating last column.
    if (!scanFinishCycle()){ // Scan: still inside last column, otherwise clears the rows and the flag.
      return;
    }
    sequencerClockStep();    // Sequencer: clock step, once per scan cycle.
    outputUpdate();          // Output: combine + route notes, render and commit the next frame.
    return;
  }

  // 3. Idle-time services.
  // Slower polling and i2c work, kept out of the scan cycle so it cannot delay the row outputs.
  if (!scanIsActive()) {     // Scan: no scan cycle running.
    keyboardStep();           // Keyboard: step to / read one octave of the separate keyboard.
    menuService();           // Menu: poll encoder + buttons, update 7-seg.
    commandService();        // Commands: handle a completed menu command.
    secondaryLink();         // Link: send the secondary MT-240's notes, once per scan cycle.
  }
}
