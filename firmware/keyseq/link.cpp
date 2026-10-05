#include "link.h"
#include <Wire.h>

//*** secondary arduino link (casio b, i2c) ***
static const uint8_t U2_I2CADDR = 0x12;
static volatile uint64_t notesSend = 0;          // casio b note mask, waiting for i2c transmission
static volatile bool send_Flag = false;          // true once notesSend has been sent for this cycle

//*** secondary arduino link functions ***
// sends casio b's note mask (8 bytes, lsb first) once per col cycle
void secondaryLink() {
  if (!send_Flag){
    Wire.beginTransmission(U2_I2CADDR);
    for (uint8_t i=0; i<8; i++) {
      uint8_t sendByte = (notesSend >> (8*i)) & 0xFF;
      Wire.write(sendByte);
      //Serial.print(sendByte);
    }

    uint8_t err = Wire.endTransmission();
    //Serial.println(err);

    send_Flag = true;
  }
}

void secondaryLinkQueueNotes(uint64_t notes) {
    noInterrupts();

    notesSend = notes;
    send_Flag = false;

    interrupts();
}
