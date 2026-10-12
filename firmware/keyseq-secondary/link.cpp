#include <Arduino.h>

#include "link.h"
#include <Wire.h>

static void receiveEvent(int byteCount);

// Primary Arduino link: the note mask for the secondary MT-240, received over i2c.
static constexpr uint8_t U2_I2CADDR = 0x12;   // I2c address of this (secondary) Arduino.
static volatile uint64_t receivedNotes = 0;   // Latest complete note mask from the primary Arduino.
static volatile bool receivedFlag = false;    // True once a new mask has arrived, until linkReadNotes() takes it.

void linkSetup(){
  Wire.begin(U2_I2CADDR);
  Wire.onReceive(receiveEvent);
}

// Receive handler: called by Wire when the primary Arduino has sent a message (works like an interrupt).
// A note mask is 8 bytes, lsb first. A message of any other length is ignored.
void receiveEvent(int byteCount) {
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

// Copies the received note mask and clears the flag. Interrupts are off in case the receive handler would disrupt it.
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
