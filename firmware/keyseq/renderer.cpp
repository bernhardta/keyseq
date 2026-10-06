#include "renderer.h"

// renderer: takes a 64b note mask and outputs it as a frame (11 cols x 6 rows)
void renderNotesToFrame(uint64_t notes, uint8_t Frame[11]) {
  for (int c = 0; c < 11; c++) Frame[c] = 0; // clear last rendered frame

  for (int i = 0; i < 60; i++) {             // for every note bit set, compute and or-mask it into col/row
    if (notes & (1ULL << i)) {
      int col = i / 6;
      int row = i % 6;
      Frame[col] |= (1U << row);
    }
  }
  if (notes & (1ULL << 60)) Frame[10] |= 0b000001; // special case: final single key (index 60) -> col 10 row 0
}