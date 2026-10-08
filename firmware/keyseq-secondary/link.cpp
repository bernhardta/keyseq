// Cryptwarbler KeySeq — Secondary Controller Link
// Receives the 64-bit MT-240 B note state from the primary controller
// over I2C and exposes completed note updates to the secondary firmware.

#include "link.h"
#include <Wire.h>

static constexpr uint8_t U2_I2CADDR = 0x12;

static volatile uint64_t receivedNotes = 0;
static volatile bool receivedFlag = false;

static void receiveEvent(int byteCount);

void linkSetup(){
  Wire.begin(U2_I2CADDR);
  Wire.onReceive(receiveEvent);
}

void receiveEvent(int byteCount) { //I2C, works like interrupt
  if (byteCount == 8) {
    uint64_t newNotes = 0;
    for (uint8_t i=0; i<8; i++) {
      uint8_t receivedByte = Wire.read();
      newNotes |= ((uint64_t) receivedByte << (8*i));
    }
    receivedNotes = newNotes;
    receivedFlag = true;
  }

  // Discard any unexpected remaining bytes.
  while (Wire.available()) {
    Wire.read();
  }
}

bool linkReadNotes(uint64_t& notes){
  if (!receivedFlag) {
    return false;
  } 
  noInterrupts();
    notes = receivedNotes;
    receivedFlag = false;
  interrupts();
  return true;
}