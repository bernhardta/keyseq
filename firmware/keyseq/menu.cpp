#include "menu.h"
#include <debounce.h>

//*** menu / 7-seg: pins ***

#define BCD_A   23
#define BCD_B   25
#define BCD_C   27
#define BCD_D   29

#define BCD_en1 31
#define BCD_en2 33
#define BCD_en3 35

#define incr_inA    39
#define incr_inB    37
#define incr_Enter  41
#define incr_Clear  43


//*** menu / 7-seg: timing ***

const uint32_t MENU_POLL_US = 500;
static uint32_t lastMenuPollUs = 0;


//*** menu / 7-seg: state ***

static int digit = 0;

static int incrementer = 5;
static int incr_a = HIGH;
static int incr_a_prev = HIGH;

static int menu_flag = 0;
static int menuA = 10;
static int menuB = 10;
static int menuC = 10;


// these are intentionally public through menu.h

uint16_t menuSelection = 0xFFF;
volatile bool menuSelectionFlag = false;


// display state

static volatile bool displayDirty = true;

static uint8_t lastBCDValue = 0xFF;
static uint8_t lastEnableMask = 0xFF;

static void buttonHandler(uint8_t btnId, uint8_t btnState);
static void pollButtons();

void incremental_encoder();
void incremental_enter();
void incremental_clear();

void updateDisplay();
void writeBCD(uint8_t value);
void setEnablePins(bool en1, bool en2, bool en3);

//*** menu / 7-seg: debounced buttons ***
static Button btn_incremental_enter(0, buttonHandler);
static Button btn_incremental_clear(1, buttonHandler);

//*** menu: button handler ***
static void buttonHandler(uint8_t btnId, uint8_t btnState) {
  if (btnState == BTN_PRESSED) {
    if (btnId == 0) incremental_enter();
    if (btnId == 1) incremental_clear();
  } else {
        //Serial.println("Released");
  }
}

//*** menu: non-blocking service ***
void menuService() {
  uint32_t now = micros();

  // poll inputs on a timed basis instead of using delay()
  if ((uint32_t)(now - lastMenuPollUs) >= MENU_POLL_US) {
    lastMenuPollUs = now;
    pollButtons();
  }

  // push display updates only when state changed
  if (displayDirty) {
    updateDisplay();
    displayDirty = false;
  }
}

//*** menu: poll inputs ***
static void pollButtons() {
  btn_incremental_enter.update(digitalRead(incr_Enter));
  btn_incremental_clear.update(digitalRead(incr_Clear));

  // encoder is edge-driven off a, like original
  if (digitalRead(incr_inA) != incr_a_prev) {
    incremental_encoder();
  }
}

//*** menu: encoder handler ***
// keeps the threshold/hysteresis logic intentionally. only updates state and marks displayDirty.
void incremental_encoder() {
  incr_a = digitalRead(incr_inA);

  // if b != a => cw, else ccw
  if (digitalRead(incr_inB) != incr_a) {
    incrementer++;
  } else {
    incrementer--;
  }

  bool digitChanged = false;

  if (incrementer >= 7) {
    digit++;
    if (digit == 10) digit = 0;
    incrementer = 5;
    digitChanged = true;
  }

  if (incrementer <= 3) {
    digit--;
    if (digit == -1) digit = 9;
    incrementer = 5;
    digitChanged = true;
  }

  if (digitChanged) {
    displayDirty = true;
  }

  /* kept for debugging
  Serial.print("Position: ");
  Serial.println(incrementer);
  Serial.print("Digit: ");
  Serial.println(digit); */

  incr_a_prev = incr_a;
}

//*** menu: enter button ***
// state transitions only, display update deferred by dirty flag
void incremental_enter() {
  //Serial.println("Incr. Enter");

  if (menu_flag == 3) {
    incremental_clear();
    return;
  }

  int committedDigit = digit;

  // make sure the bcd bus is showing the digit we want to freeze/latch
  writeBCD((uint8_t)committedDigit);

  if (menu_flag == 0) {
    menuA = committedDigit;

    // freeze a, enable b
    digitalWrite(BCD_en1, HIGH);

    menu_flag = 1;
    digit = 0;              // next editable digit starts at 0
    displayDirty = true;

    //Serial.print("Selection: ");
    //Serial.println(menuA);
    return;
  }

  if (menu_flag == 1) {
    menuB = committedDigit;

    // freeze b, enable c
    digitalWrite(BCD_en2, HIGH);

    menu_flag = 2;
    digit = 0;
    displayDirty = true;

    //Serial.print("Selection: ");
    //Serial.print(menuA);
    //Serial.print(":");
    //Serial.println(menuB);
    return;
  }

  if (menu_flag == 2) {
    menuC = committedDigit;

    // freeze c / finalize
    //digitalWrite(BCD_en3, HIGH); disable freeze:

    //menu_flag = 3;

    menuSelection = (menuA << 8) | (menuB << 4) | menuC; // pack
    menuSelectionFlag = true;                            // flag

    displayDirty = true;

    return;
  }
}

//*** menu: clear button ***
void incremental_clear() {
  //Serial.println("Incr. Clear");

  menu_flag = 0;
  digit = 0;

  menuA = 10;
  menuB = 10;
  menuC = 10;

  menuSelection = 0xFFF;
  menuSelectionFlag = false;

  digitalWrite(BCD_en1, LOW);
  digitalWrite(BCD_en2, LOW);
  digitalWrite(BCD_en3, LOW);

  displayDirty = true;
}

//*** 7-seg: display update ***
// bcd output always reflects the current editable digit.
// enable pins reflect how many menu digits have been committed:
// - en1 high after a entered
// - en2 high after b entered
// - en3 high after c entered
void updateDisplay() {
  writeBCD((uint8_t)digit);

  bool en1 = false;
  bool en2 = false;
  bool en3 = false;

  if (menu_flag >= 1) en1 = true;
  if (menu_flag >= 2) en2 = true;
  if (menu_flag >= 3) en3 = true;

  setEnablePins(en1, en2, en3);
}

//*** 7-seg: bcd writer ***
// replaces digitchange() plus zero()...nine(). uses cached state to avoid redundant digitalWrites.
void writeBCD(uint8_t value) {
  if (value > 9) return;

  if (value == lastBCDValue) return;
  lastBCDValue = value;

  digitalWrite(BCD_A, (value >> 0) & 0x01);
  digitalWrite(BCD_B, (value >> 1) & 0x01);
  digitalWrite(BCD_C, (value >> 2) & 0x01);
  digitalWrite(BCD_D, (value >> 3) & 0x01);
}

//*** 7-seg: enable pin writer ***
// cached state. bit0 -> en1, bit1 -> en2, bit2 -> en3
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

void menuSetup() {
 // menu / 7-seg
  pinMode(BCD_A, OUTPUT);
  pinMode(BCD_B, OUTPUT);
  pinMode(BCD_C, OUTPUT);
  pinMode(BCD_D, OUTPUT);
  pinMode(BCD_en1, OUTPUT);
  pinMode(BCD_en2, OUTPUT);
  pinMode(BCD_en3, OUTPUT);

  pinMode(incr_inA, INPUT_PULLUP);
  pinMode(incr_inB, INPUT_PULLUP);
  pinMode(incr_Enter, INPUT_PULLUP);
  pinMode(incr_Clear, INPUT_PULLUP);

  digitalWrite(BCD_A, LOW);
  digitalWrite(BCD_B, LOW);
  digitalWrite(BCD_C, LOW);
  digitalWrite(BCD_D, LOW);
  digitalWrite(BCD_en1, LOW);
  digitalWrite(BCD_en2, LOW);
  digitalWrite(BCD_en3, LOW);

  incr_a_prev = digitalRead(incr_inA);
  displayDirty = true;
  updateDisplay();
}