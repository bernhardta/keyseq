#include <Arduino.h>

#include "link.h"
#include <Wire.h>

// Secondary Arduino link: the note mask for the secondary MT-240 sent over i2c.
static const uint8_t U2_I2CADDR = 0x12; // I2c address of the secondary Arduino.
static volatile uint64_t notesSend = 0; // Secondary MT-240's note mask, waiting to be sent.
static volatile bool send_Flag = false; // True once notesSend has been sent for this scan cycle.

// Sends the queued note mask (8 bytes, lsb first) once per scan cycle.
void secondaryLink() {
  if (!send_Flag){
    Wire.beginTransmission(U2_I2CADDR);
    for (uint8_t i=0; i<8; i++) {
      uint8_t sendByte = (notesSend >> (8*i)) & 0xFF;
      Wire.write(sendByte);
    }
    uint8_t err = Wire.endTransmission();
    send_Flag = true;
  }
}

// Stores the note mask and marks it as unsent. Interrupts are off in case a isr would disrupt it.
void secondaryLinkQueueNotes(uint64_t notes) {
    noInterrupts();

    notesSend = notes;
    send_Flag = false;

    interrupts();
}
