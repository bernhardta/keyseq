#include <Arduino.h>

#include "output.h"
#include "keyboard.h"
#include "sequencer.h"
#include "routing.h"
#include "scan.h"
#include "link.h"

// Renders a note mask into a frame (11 columns x 6 rows): note i goes to column i / 6, row i % 6.
static void renderNotesToFrame(uint64_t notes, uint8_t Frame[11]) {
  for (int c = 0; c < 11; c++) Frame[c] = 0; // Clear the old frame left in this buffer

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
uint64_t snapshot_seqNotes;
    uint64_t snapshot_keyNotes;
    noInterrupts();                  // Interrupts off, so each 64-bit read is atomic.
      snapshot_seqNotes = seqNotes;  // Sequencer: notes held by the song.
      snapshot_keyNotes = keyNotes;  // Keyboard: keys held on the separate keyboard.
    interrupts();
    uint64_t currentNotes = snapshot_seqNotes | snapshot_keyNotes; // Merged key mask
    uint64_t notesA; // Primary MT-240
    uint64_t notesB; // Secondary MT-240
    routingApply(currentNotes, notesA, notesB);   // Routing: split the notes by the active route.
    renderNotesToFrame(notesA, scanBuildFrame()); // Scan: render into the build frame.
    scanCommitFrame();                            // Scan: swap it in for the next scan cycle.
    secondaryLinkQueueNotes(notesB);              // Link: queue the secondary MT-240's notes
}