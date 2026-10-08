// Cryptwarbler KeySeq — Secondary Note Output
// Receives the current MT-240 B note state, renders it into the local
// 11x6 scan-frame representation, and commits it for the next scan cycle.

#include "output.h"
#include "link.h"
#include "scan.h"

#include <Arduino.h>

static uint64_t currentNotes = 0;

// renderer function: takes the 64b seqNotes and outputs it as a frame: 8b 11x6 array
static void renderNotesToFrame(uint64_t notes, uint8_t Frame[11]) {  // input is currentNotes,  
  for (int c = 0; c < 11; c++) Frame[c] = 0; // clear last rendered Frame

  for (int i = 0; i < 60; i++) { //cycles thru all currentNotes, if there is a note in bit position i, compute and or-mask it into col/row
    if (notes & (1ULL << i)) { 
      int col = i / 6;
      int row = i % 6;
      Frame[col] |= (1U << row);
    }
  }
  if (notes & (1ULL << 60)) Frame[10] |= 0b000001; // special case: final single key (index 60) -> column 10 row 0
}

void outputUpdate(){
// Never rebuild/swap frames during an active MT-240 scan.
    if (scanIsActive()) {
        return;
    }

    // Nothing to do unless the primary sent a new note state.
    if (!linkReadNotes(currentNotes)) {
        return;
    }

    // Render into the inactive frame.
    renderNotesToFrame(
        currentNotes,
        scanBuildFrame()
    );

    // Make the completed frame active for the next scan.
    scanCommitFrame();
}