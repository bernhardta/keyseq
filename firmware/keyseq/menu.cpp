#include <Arduino.h>
#include <debounce.h>

#include "menu.h"

// Display pins: the three 7-segment digits share one BCD bus (A to D).
// Each digit has its own latch enable.
#define BCD_A   23
#define BCD_B   25
#define BCD_C   27
#define BCD_D   29

#define BCD_en1 31
#define BCD_en2 33
#define BCD_en3 35

// Input pins: encoder channels A and B, enter and clear buttons. All active low.
#define ENC_A      39
#define ENC_B      37
#define BTN_ENTER  41
#define BTN_CLEAR  43

// Input polling interval
const uint32_t MENU_POLL_US = 500;
static uint32_t lastMenuPollUs = 0;

// Menu state: the digit being edited, and the digits committed so far.
static int digit = 0;               // Digit currently selected with the encoder, 0 to 9.

static int encoderCount = 5;        // Encoder step counter.
static int lastEncA = HIGH;         // Channel A level at the last poll.

static int committedDigits = 0;     // Number of digits committed (0 to 2).
static int hundreds = 10;           // Committed digits, 10 = not entered yet.
static int tens = 10;
static int ones = 10;

// Shared with Commands through menu.h.
uint16_t menuSelection = 0xFFF;
volatile bool menuSelectionFlag = false;

// Display state: the display is only rewritten when displayDirty is set.
static volatile bool displayDirty = true;

// Last values written to the pins, 0xFF = nothing written yet.
static uint8_t lastBCDValue = 0xFF;    
static uint8_t lastEnableMask = 0xFF;

static void buttonHandler(uint8_t btnId, uint8_t btnState);
static void pollInputs();

void readEncoder();
void menuEnter();
void menuClear();

void updateDisplay();
void writeBCD(uint8_t value);
void setEnablePins(bool en1, bool en2, bool en3);

// Debounced buttons: both report to buttonHandler().
static Button enterButton(0, buttonHandler);
static Button clearButton(1, buttonHandler);

// Runs the enter or clear action when a debounced button is pressed.
static void buttonHandler(uint8_t btnId, uint8_t btnState) {
  if (btnState == BTN_PRESSED) {
    if (btnId == 0) menuEnter();
    if (btnId == 1) menuClear();
  } 
}

// Polls the inputs every MENU_POLL_US, and redraws the display only after a change.
void menuService() {
  uint32_t now = micros();

  if ((uint32_t)(now - lastMenuPollUs) >= MENU_POLL_US) {
    lastMenuPollUs = now;
    pollInputs();
  }

  if (displayDirty) {
    updateDisplay();
    displayDirty = false;
  }
}

// Feeds the buttons to the debouncer, and handles the encoder on any change of channel A.
static void pollInputs() {
  enterButton.update(digitalRead(BTN_ENTER));
  clearButton.update(digitalRead(BTN_CLEAR));

  if (digitalRead(ENC_A) != lastEncA) {
    readEncoder();
  }
}

// Steps the selected digit up or down.
// Each edge on channel A moves encoderCount by one. For debouncing, the digit only changes once encoderCount
// is two steps away from 5. Digit wraps from 9 to 0.
void readEncoder() {
  int encA = digitalRead(ENC_A);

  if (digitalRead(ENC_B) != encA) encoderCount++; // B differs from A: clockwise.
  else encoderCount--;                            // Otherwise counter-clockwise.

  bool digitChanged = false;

  if (encoderCount >= 7) {
    digit++;
    if (digit == 10) digit = 0;
    encoderCount = 5;
    digitChanged = true;
  }

  if (encoderCount <= 3) {
    digit--;
    if (digit == -1) digit = 9;
    encoderCount = 5;
    digitChanged = true;
  }

  if (digitChanged) {
    displayDirty = true;
  }
  
  lastEncA = encA;
}

// Commits the selected digit, freezes it on the display, and moves on to the next digit.
// The third enter packs the three digits into menuSelection for Commands.
void menuEnter() {
  int enteredDigit = digit;

  writeBCD((uint8_t)enteredDigit);  // Make sure the bus shows the digit before it is frozen.

  if (committedDigits == 0) {
    hundreds = enteredDigit;

    digitalWrite(BCD_en1, HIGH);      // Freeze the first digit, the second one now follows the bus.

    committedDigits = 1;
    digit = 0;                        // The next digit starts at 0.
    displayDirty = true;
    return;
  }

  if (committedDigits == 1) {
    tens = enteredDigit;

    digitalWrite(BCD_en2, HIGH);      // Freeze the second digit, the third one now follows the bus.

    committedDigits = 2;
    digit = 0;
    displayDirty = true;
    return;
  }

  if (committedDigits == 2) {
    ones = enteredDigit;

    menuSelection = (hundreds << 8) | (tens << 4) | ones; // One digit per nibble.
    menuSelectionFlag = true;                            // Picked up by commandService().

    displayDirty = true;

    return;
  }
}

// Discards the digits entered so far, unfreezes the display, and starts over at the first digit.
void menuClear() {
  committedDigits = 0;
  digit = 0;

  hundreds = 10;
  tens = 10;
  ones = 10;

  menuSelection = 0xFFF;
  menuSelectionFlag = false;

  digitalWrite(BCD_en1, LOW);
  digitalWrite(BCD_en2, LOW);
  digitalWrite(BCD_en3, LOW);

  displayDirty = true;
}

// Shows the selected digit on the bus, and freezes one display digit per committed digit:
// en1 high after the first digit, en2 after the second.
void updateDisplay() {
  writeBCD((uint8_t)digit);

  bool en1 = false;
  bool en2 = false;
  bool en3 = false;

  if (committedDigits >= 1) en1 = true;
  if (committedDigits >= 2) en2 = true;

  setEnablePins(en1, en2, en3);
}

// Writes a digit (0 to 9) to the BCD bus. Skips the write if the value has not changed.
void writeBCD(uint8_t value) {
  if (value > 9) return;

  if (value == lastBCDValue) return;
  lastBCDValue = value;

  digitalWrite(BCD_A, (value >> 0) & 0x01);
  digitalWrite(BCD_B, (value >> 1) & 0x01);
  digitalWrite(BCD_C, (value >> 2) & 0x01);
  digitalWrite(BCD_D, (value >> 3) & 0x01);
}

// Writes the three latch enables (bit 0 = en1, bit 1 = en2, bit 2 = en3). Skips the write if they have not changed.
void setEnablePins(bool en1, bool en2, bool en3) {
  uint8_t newMask = (en1 ? 0x01 : 0x00) |
                    (en2 ? 0x02 : 0x00) |
                    (en3 ? 0x04 : 0x00);

  if (newMask == lastEnableMask) return;
  lastEnableMask = newMask;

  digitalWrite(BCD_en1, en1 ? HIGH : LOW);
  digitalWrite(BCD_en2, en2 ? HIGH : LOW);
  digitalWrite(BCD_en3, en3 ? HIGH : LOW);
}

// Sets up the display and input pins, and shows the starting digit.
void menuSetup() {
  // Display outputs.
  pinMode(BCD_A, OUTPUT);
  pinMode(BCD_B, OUTPUT);
  pinMode(BCD_C, OUTPUT);
  pinMode(BCD_D, OUTPUT);
  pinMode(BCD_en1, OUTPUT);
  pinMode(BCD_en2, OUTPUT);
  pinMode(BCD_en3, OUTPUT);

  // Encoder and button inputs.
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(BTN_ENTER, INPUT_PULLUP);
  pinMode(BTN_CLEAR, INPUT_PULLUP);

  // All display outputs low: bus at 0, no digit frozen.
  digitalWrite(BCD_A, LOW);
  digitalWrite(BCD_B, LOW);
  digitalWrite(BCD_C, LOW);
  digitalWrite(BCD_D, LOW);
  digitalWrite(BCD_en1, LOW);
  digitalWrite(BCD_en2, LOW);
  digitalWrite(BCD_en3, LOW);

  lastEncA = digitalRead(ENC_A);  // Start from the encoder's current position.
  displayDirty = true;
  updateDisplay();
}
