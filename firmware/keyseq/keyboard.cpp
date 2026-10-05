#include "keyboard.h"
#include <Wire.h>
#include "scan.h"

//*** keyscan: pins & mcp23017 ***
const uint8_t KEYSCAN_OCT_PINS[5] = {9, 10, 11, 12, 13};

const uint8_t MCP_I2CADDR = 0x20;

const uint8_t MCP_IODIR_A = 0x00;
const uint8_t MCP_IODIR_B = 0x01;
const uint8_t MCP_GPPU_A  = 0x0C;
const uint8_t MCP_GPPU_B  = 0x0D;
const uint8_t MCP_REG_A   = 0x12;
const uint8_t MCP_REG_B   = 0x13;

//*** keyscan: timing & state ***
const uint32_t KEYSCAN_TIME_US = 200;
const uint32_t DEBOUNCE_TIME_MS = 5;

static int keyscanOct = 0;
static uint32_t lastKeyscanTime_US = 0;
static uint32_t octSettleUntil_US = 0;

volatile uint64_t keyNotes = 0;

static uint32_t keyscanDebounce_lastPress_ms[5][13] = {{0}};
static uint32_t keyscanDebounce_lastRelease_ms[5][13] = {{0}};

static const char* keyNames[13] = {
    "C*", "C#", "D", "D#", "E", "F", "F#",
    "G", "G#", "A", "A#", "B", "C"
};

//*** keyscan: mcp23017 functions ***
// diagnostic ping: returns true if the device acks at MCP_I2CADDR
bool mcpPing() {
  Wire.beginTransmission(MCP_I2CADDR);  // address the mcp23017
  uint8_t err = Wire.endTransmission(); // 0 means ack
  return (err == 0);
}

// write a single byte to an mcp23017 register (used to set up initial pin configurations)
void mcpWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MCP_I2CADDR);  // begin i2c transmission
  Wire.write(reg);                      // register address
  Wire.write(val);                      // register value
  Wire.endTransmission();               // end transaction
}

// read a single byte from an mcp23017 register
uint8_t mcpReadReg(uint8_t reg) {
  Wire.beginTransmission(MCP_I2CADDR);  // begin transmission to set register pointer
  Wire.write(reg);                      // register address to read
  if (Wire.endTransmission(false) != 0) { // diagnostic: not 0 means the device did not ack (address/bus problem)
    return 0xFF;
  }
  uint8_t n = Wire.requestFrom(MCP_I2CADDR, (uint8_t)1); // request 1 byte
  if (n != 1) {
    return 0xFF;                        // diagnostic: no data received
  }
  return Wire.read();                   // return the byte
}

//*** keyscan functions ***
static inline void writeKeyscanOctave(uint8_t oct) {
  for (uint8_t i = 0; i < 5; i++) {
    digitalWrite(KEYSCAN_OCT_PINS[i], (i == oct) ? HIGH : LOW);
  }
}

void keyboardSetup() {
    // octave outputs
    for (uint8_t i = 0; i < 5; i++) {
        pinMode(KEYSCAN_OCT_PINS[i], OUTPUT);
        digitalWrite(KEYSCAN_OCT_PINS[i], LOW);
    }

    writeKeyscanOctave(0);
    keyscanOct = 0;

    // configure MCP23017
    mcpWriteReg(MCP_IODIR_A, 0xFF);
    mcpWriteReg(MCP_IODIR_B, 0xFF);
    mcpWriteReg(MCP_GPPU_A,  0x00);
    mcpWriteReg(MCP_GPPU_B,  0x00);
}

void keyscanStep() {
  uint32_t keyscanTime_US = micros();
  if (keyscanTime_US - lastKeyscanTime_US >= KEYSCAN_TIME_US) { // next octave once KEYSCAN_TIME_US has passed
    lastKeyscanTime_US = keyscanTime_US;  // reset keyscan time
    keyscanOct++;
    if (keyscanOct >= 5) keyscanOct = 0;
    writeKeyscanOctave(keyscanOct);
    octSettleUntil_US = keyscanTime_US + 100; // settle time after octave switch (us)
    return;                                   // don't read in the same call we switched
  }

  // recently switched: wait for settle
  if ((int32_t)(keyscanTime_US - octSettleUntil_US) < 0) return;

  // only read when idle
  if (active_colcycleFlag) return;

  if (interrupt_colcycleFlag) return;
  uint8_t portA = mcpReadReg(MCP_REG_A);  // read port a (keys C*-G)
  if (interrupt_colcycleFlag) return;
  uint8_t portB = mcpReadReg(MCP_REG_B);  // read port b (keys G#-C)
  if (interrupt_colcycleFlag) return;
  if (portA == 0xFF || portB == 0xFF) return;
  uint16_t keyscanOct_presses = 0;                     // 13b mask of pressed keys in this octave
  keyscanOct_presses |= (uint16_t)portA;               // GPA0..GPA7 into bits 0..7
  keyscanOct_presses |= ((uint16_t)portB & 0x1F) << 8; // GPB0..GPB4 into bits 8..12

  uint8_t keyscanOct_shift = (uint8_t)(keyscanOct * 12);

  uint64_t snapshot_keyNotes;             // atomic snapshot, prevents interrupt from chopping 64b
  noInterrupts();
    snapshot_keyNotes = keyNotes;
  interrupts();

  // extract the held notes from this octave
  uint16_t keyscanOct_currentPresses = (snapshot_keyNotes >> keyscanOct_shift) & 0x0FFF; // bits 0-11: normal notes in this octave

  // bit 12: the octave's top C comes from the next octave's bottom C
  if ( (keyscanOct_shift + 12) <= 60 && (snapshot_keyNotes & (1ULL << (keyscanOct_shift + 12))) ) keyscanOct_currentPresses |= (1U << 12);

  uint16_t keyscanOct_rawPresses  =  keyscanOct_presses & ~keyscanOct_currentPresses; // new presses: rising edges, pre-debounce
  uint16_t keyscanOct_rawReleases = ~keyscanOct_presses &  keyscanOct_currentPresses; // new releases: falling edges, pre-debounce

  if (keyscanOct > 0) {                   // delete bit0 that isn't C*1 (C*2-5)
    keyscanOct_rawPresses  &= ~(1U << 0);
    keyscanOct_rawReleases &= ~(1U << 0);
  }

  uint16_t keyscanOct_newPresses  = 0;    // post-debounce new presses in octave
  uint16_t keyscanOct_newReleases = 0;    // post-debounce new releases in octave
  uint32_t keyscanDebounce_ms  = millis(); // ms timer for debounce

  // for each key in octave: ignore jitter unless longer than DEBOUNCE_TIME_MS, then register a valid new press / release
  for (int i = 0; i < 13; i++) {
    if (interrupt_colcycleFlag) return;
    if (keyscanOct_rawPresses & (1u << i)) {
      if (keyscanDebounce_ms - keyscanDebounce_lastPress_ms[keyscanOct][i] > DEBOUNCE_TIME_MS) {
        keyscanOct_newPresses |= (1u << i);                                 // register valid new press
        keyscanDebounce_lastPress_ms[keyscanOct][i] = keyscanDebounce_ms;   // store press time
  //      Serial.print(keyNames[i]); // diagnostic printing (remove if loop too slow)
  //      Serial.print(keyscanOct+1);
  //      Serial.println(" o");
      }
    }
    if (keyscanOct_rawReleases & (1u << i)) {
      if (keyscanDebounce_ms - keyscanDebounce_lastRelease_ms[keyscanOct][i] > DEBOUNCE_TIME_MS) {
        keyscanOct_newReleases |= (1u << i);                                // register valid new release
        keyscanDebounce_lastRelease_ms[keyscanOct][i] = keyscanDebounce_ms; // store release time
   //     Serial.print(keyNames[i]); // diagnostic printing (remove if loop too slow)
   //     Serial.print(keyscanOct+1);
   //     Serial.println(" x");
      }
    }
  }

  if (keyscanOct > 0) {                   // safety: delete bit0 that isn't C*1 (C*2-5)
    keyscanOct_newPresses  &= ~(1U << 0);
    keyscanOct_newReleases &= ~(1U << 0);
  }

  // presses: bits 0..11 shift by keyscanOct_shift, bit 12 maps to shift+12
  uint64_t keyscan_pressMask = ((uint64_t)(keyscanOct_newPresses & 0x0FFF)) << keyscanOct_shift;
  if (keyscanOct_newPresses & (1U << 12)) {
    if ((keyscanOct_shift + 12) <= 60) keyscan_pressMask |= (1ULL << (keyscanOct_shift + 12));
  }

  // releases: bits 0..11 shift by keyscanOct_shift, bit 12 maps to shift+12
  uint64_t keyscan_releaseMask = ((uint64_t)(keyscanOct_newReleases & 0x0FFF)) << keyscanOct_shift;
  if (keyscanOct_newReleases & (1U << 12)) {
    if ((keyscanOct_shift + 12) <= 60) keyscan_releaseMask |= (1ULL << (keyscanOct_shift + 12));
  }

  uint64_t newMask;
  noInterrupts();
    newMask = keyNotes;
    newMask |= keyscan_pressMask;
    newMask &= ~keyscan_releaseMask;
    keyNotes = newMask;
  interrupts();
}