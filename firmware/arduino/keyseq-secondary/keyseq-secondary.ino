// Cryptwarbler KeySeq — Secondary Controller
// Top-level coordinator for the secondary MT-240's scan follower, the link from the
// primary Arduino, and note rendering and output.

// The primary Arduino sends the secondary MT-240's notes over i2c as a 64-bit mask
// (bit 0 = C1 ... bit 60 = C6). Each new mask is rendered into a frame (11 columns x 6 rows).
// As the MT-240 strobes each column line, interrupts drive the row lines with that column's notes,
// emulating key presses.

#include <Arduino.h>

#include "link.h"    // Link: receives the note mask from the primary Arduino over i2c.
#include "scan.h"    // Scan: column interrupts, row outputs, frame buffers.
#include "output.h"  // Output: renders each new note mask into the next frame.

void setup() {
  linkSetup();  // Link: join the i2c bus, attach the receive handler.
  scanSetup();  // Scan: row outputs off, column sense inputs + interrupts.
}

// The column interrupts (in Scan) do the time-critical work: driving the row lines as the
// MT-240 strobes each column. The rest is handed to the loop by raising flags, which the loop
// services in three parts ordered by priority. Part 1 returns early, and part 2 returns while
// the last column is still active, so every pass re-checks the scan flags before rendering.
void loop() {

  // 1. Start of scan cycle: after a short pre-pulse timer to verify a real scan cycle,
  //    lets the interrupts in Scan follow the MT-240 column strobe and drive the current frame.
  if (scanStartPending()) {   // Scan: start-pending flag raised, starts the pre-pulse timeout.
    return;
  }

  // 2. End of scan cycle: waits out the last column and releases the rows.
  if (scanEndPending()) {     // Scan: end-pending flag raised, indicating last column.
    if (!scanFinishCycle()) { // Scan: still inside last column, otherwise clears the rows and the flag.
      return;
    }
  }

  // 3. Rendering: kept out of the scan cycle so it cannot disrupt the row outputs.
  outputUpdate();             // Output: render and commit the next frame, if new notes have arrived.
}
