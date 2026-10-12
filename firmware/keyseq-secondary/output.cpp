#include <Arduino.h>

#include "output.h"
#include "link.h"
#include "scan.h"

static uint64_t currentNotes = 0; // Note mask last received from the primary Arduino.

// Renders a note mask into a frame (11 columns x 6 rows): note i goes to column i / 6, row i % 6.
static void renderNotesToFrame(uint64_t notes, uint8_t Frame[11]) {
  for (int c = 0; c < 11; c++) Frame[c] = 0; // Clear the old frame left in this buffer.

  for (int i = 0; i < 60; i++) {             // Notes 0 to 59 fill columns 0 to 9.
    if (notes & (1ULL << i)) {
      int col = i / 6;
      int row = i % 6;
      Frame[col] |= (1U << row);
    }
  }
  if (notes & (1ULL << 60)) Frame[10] |= 0b000001; // Note 60 (C6) is the only key in column 10, on row 0.
}

void outputUpdate(){
  if (scanIsActive()) {               // Scan: a scan cycle is running, so the frames are not swapped.
    return;
  }
  if (!linkReadNotes(currentNotes)) { // Link: no new notes from the primary Arduino.
    return;
  }
  renderNotesToFrame(currentNotes, scanBuildFrame()); // Scan: render into the build frame.
  scanCommitFrame();                                  // Scan: swap it in for the next scan cycle.
}
