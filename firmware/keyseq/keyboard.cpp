#include <Arduino.h>
#include <Wire.h>

#include "keyboard.h"
#include "scan.h"

// Octave select outputs: one pin per octave, driven high while that octave is read.
const uint8_t OCT_PINS[5] = {9, 10, 11, 12, 13};

// MCP23017 i2c port expander: reads the 13 keys of the selected octave.
const uint8_t MCP_I2CADDR = 0x20;

// Mcp23017 register addresses (IOCON.BANK = 0).
const uint8_t MCP_IODIR_A = 0x00;  // Pin direction, 1 = input.
const uint8_t MCP_IODIR_B = 0x01;
const uint8_t MCP_GPPU_A  = 0x0C;  // Internal pull-ups, 1 = on.
const uint8_t MCP_GPPU_B  = 0x0D;
const uint8_t MCP_REG_A   = 0x12;  // Port levels (GPIOA, GPIOB).
const uint8_t MCP_REG_B   = 0x13;

// Timing: each octave is selected for OCT_TIME_US, and read after it has settled.
const uint32_t OCT_TIME_US = 200;
const uint32_t DEBOUNCE_TIME_MS = 5;   // Minimum time between two accepted presses (or releases) of a key.

static int currentOct = 0;                  // Octave currently selected, 0 to 4.
static uint32_t lastOctSwitch_US = 0;     // Time of the last octave switch.
static uint32_t octSettleUntil_US = 0;      // No read before this time, while the octave line settles.

volatile uint64_t keyNotes = 0;             // Shared with Output through keyboard.h.

// Debounce: time of the last accepted press and release, per octave and key.
static uint32_t lastPress_ms[5][13] = {{0}};
static uint32_t lastRelease_ms[5][13] = {{0}};

// Key names for diagnostic printing. C is the top C of an octave (C* is the bottom C of Octave 0)
static const char* keyNames[13] = {
    "C*", "C#", "D", "D#", "E", "F", "F#",
    "G", "G#", "A", "A#", "B", "C"
};

// Diagnostic ping: returns true if the mcp23017 acks at MCP_I2CADDR.
bool mcpPing() {
  Wire.beginTransmission(MCP_I2CADDR);
  uint8_t err = Wire.endTransmission(); // 0 = ack.
  return (err == 0);
}

// Writes one byte to an MCP23017 register. Used for the pin configuration in keyboardSetup().
void mcpWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MCP_I2CADDR);
  Wire.write(reg);                      // Register address.
  Wire.write(val);                      // Register value.
  Wire.endTransmission();
}

// Reads one byte from an MCP23017 register. Returns 0xFF if the device does not respond.
uint8_t mcpReadReg(uint8_t reg) {
  Wire.beginTransmission(MCP_I2CADDR);
  Wire.write(reg);                        // Set the register pointer.
  if (Wire.endTransmission(false) != 0) { // Repeated start. Not 0 = no ack (address or bus problem).
    return 0xFF;
  }
  uint8_t n = Wire.requestFrom(MCP_I2CADDR, (uint8_t)1);
  if (n != 1) {
    return 0xFF;                          // No data received.
  }
  return Wire.read();
}

// Drives the selected octave line high and all the others low.
static inline void selectOctave(uint8_t oct) {
  for (uint8_t i = 0; i < 5; i++) {
    digitalWrite(OCT_PINS[i], (i == oct) ? HIGH : LOW);
  }
}

// Sets up the octave outputs, selects the first octave, and configures the mcp23017.
void keyboardSetup() {
    // Octave outputs, all low.
    for (uint8_t i = 0; i < 5; i++) {
        pinMode(OCT_PINS[i], OUTPUT);
        digitalWrite(OCT_PINS[i], LOW);
    }

    selectOctave(0);
    currentOct = 0;

    // Mcp23017: all 16 pins inputs, internal pull-ups off.
    mcpWriteReg(MCP_IODIR_A, 0xFF);
    mcpWriteReg(MCP_IODIR_B, 0xFF);
    mcpWriteReg(MCP_GPPU_A,  0x00);
    mcpWriteReg(MCP_GPPU_B,  0x00);
}

// Each call either A) steps to the next octave, or B) reads the current one and updates keyNotes.
// Each octave reads 13 keys, C to C. The shared C belongs to the lower octave's bit 12,
// so bit 0 is ignored in every octave except the first (C*).
// The read is abandoned whenever a scan cycle starts, so it never delays Scan.
void keyboardStep() {
  uint32_t now_US = micros();
  if (now_US - lastOctSwitch_US >= OCT_TIME_US) { // Next octave once OCT_TIME_US has passed.
    lastOctSwitch_US = now_US;
    currentOct++;
    if (currentOct >= 5) currentOct = 0;
    selectOctave(currentOct);
    octSettleUntil_US = now_US + 100; // Settle time after the octave switch (us).
    return;                                   // Don't read in the same call as the switch.
  }

  // Recently switched: wait for the octave line to settle.
  if ((int32_t)(now_US - octSettleUntil_US) < 0) return;
  if (scanIsActive()) return;         // Scan: a scan cycle is running.
  if (scanInterruptPending()) return; // Scan: a scan cycle is starting.

  uint8_t portA = mcpReadReg(MCP_REG_A);  // Port A: keys C* to G.
  if (scanInterruptPending()) return;
  uint8_t portB = mcpReadReg(MCP_REG_B);  // Port B: keys G# to C.
  if (scanInterruptPending()) return;
  if (portA == 0xFF || portB == 0xFF) return;       // Read failed.

  uint16_t oct_presses = 0;                     // 13-bit mask of the keys held in this octave.
  oct_presses |= (uint16_t)portA;               // GPA0..GPA7 into bits 0..7.
  oct_presses |= ((uint16_t)portB & 0x1F) << 8; // GPB0..GPB4 into bits 8..12.

  uint8_t oct_shift = (uint8_t)(currentOct * 12); // Position of this octave's bottom C in keyNotes.

  uint64_t snapshot_keyNotes; // Copied with interrupts off, in case an isr disrupts it.
  noInterrupts();
    snapshot_keyNotes = keyNotes;
  interrupts();

  // The keys of this octave that keyNotes currently holds, in the same 13-bit layout.
  uint16_t oct_currentPresses = (snapshot_keyNotes >> oct_shift) & 0x0FFF; // Bits 0-11.

  // Bit 12: the top C, which is the next octave's bottom C in keyNotes.
  if ( (oct_shift + 12) <= 60 && (snapshot_keyNotes & (1ULL << (oct_shift + 12))) ) oct_currentPresses |= (1U << 12);

  uint16_t oct_rawPresses  =  oct_presses & ~oct_currentPresses; // New presses, before debounce.
  uint16_t oct_rawReleases = ~oct_presses &  oct_currentPresses; // New releases, before debounce.

  if (currentOct > 0) { // Ignore bit 0 above the first octave (it belongs to the octave below).
    oct_rawPresses  &= ~(1U << 0);
    oct_rawReleases &= ~(1U << 0);
  }

  uint16_t oct_newPresses  = 0;    // New presses in this octave, after debounce.
  uint16_t oct_newReleases = 0;    // New releases in this octave, after debounce.
  uint32_t now_ms  = millis();

  // Debounce: duration DEBOUNCE_TIME_MS, for new key presses and releases
  for (int i = 0; i < 13; i++) {
    if (scanInterruptPending()) return;   // Scan: a scan cycle is starting.
    if (oct_rawPresses & (1u << i)) {
      if (now_ms - lastPress_ms[currentOct][i] > DEBOUNCE_TIME_MS) {
        oct_newPresses |= (1u << i);
        lastPress_ms[currentOct][i] = now_ms;
      }
    }
    if (oct_rawReleases & (1u << i)) {
      if (now_ms - lastRelease_ms[currentOct][i] > DEBOUNCE_TIME_MS) {
        oct_newReleases |= (1u << i);
        lastRelease_ms[currentOct][i] = now_ms;
      }
    }
  }

  if (currentOct > 0) { // Safety: ignore bit 0 again, as above.
    oct_newPresses  &= ~(1U << 0);
    oct_newReleases &= ~(1U << 0);
  }

  // Moves the presses into keyNotes positions: bits 0..11 shift by oct_shift, bit 12 to shift + 12.
  uint64_t pressMask = ((uint64_t)(oct_newPresses & 0x0FFF)) << oct_shift;
  if (oct_newPresses & (1U << 12)) {
    if ((oct_shift + 12) <= 60) pressMask |= (1ULL << (oct_shift + 12));
  }

  // Same for releases.
  uint64_t releaseMask = ((uint64_t)(oct_newReleases & 0x0FFF)) << oct_shift;
  if (oct_newReleases & (1U << 12)) {
    if ((oct_shift + 12) <= 60) releaseMask |= (1ULL << (oct_shift + 12));
  }

  // Applies the presses and releases to keyNotes, with interrupts off in case of isr.
  uint64_t newMask;
  noInterrupts();
    newMask = keyNotes;
    newMask |= pressMask;
    newMask &= ~releaseMask;
    keyNotes = newMask;
  interrupts();
}
