#include <Arduino.h>

#include "scan.h"
#include "mbed.h"
#include "stm32h7xx_hal_gpio.h"

static inline void writeRowsMask(uint8_t rowsmask);
static void scanStart();
static void col0_ISR();
static void col1_ISR();
static void col2_ISR();
static void col3_ISR();
static void col4_ISR();
static void col5_ISR();

// Column sense inputs: one pin per column line of the MT-240, active low.
// P_col1 to P_col5 each carry two columns (colN and colN+5), so 6 pins cover the 11 columns.
static const int P_col0 = 2;
static const int P_col1 = 3;
static const int P_col2 = 4;
static const int P_col3 = 5;
static const int P_col4 = 6;
static const int P_col5 = 7;

// Row outputs: all six rows share one port and are set in a single direct register write,
// for minimum delay after the column strobe.
static GPIO_TypeDef* const ROW_PORT = GPIOK;

static const uint32_t ROW0_BIT = GPIO_PIN_0;  // D48.
static const uint32_t ROW1_BIT = GPIO_PIN_2;  // D52.
static const uint32_t ROW2_BIT = GPIO_PIN_3;  // D30.
static const uint32_t ROW3_BIT = GPIO_PIN_4;  // D32.
static const uint32_t ROW4_BIT = GPIO_PIN_5;  // D34.
static const uint32_t ROW5_BIT = GPIO_PIN_6;  // D36.

static const uint32_t ROW_ALL_MASK =
  ROW0_BIT |
  ROW1_BIT |
  ROW2_BIT |
  ROW3_BIT |
  ROW4_BIT |
  ROW5_BIT;

// Pre-pulse filter: the MT-240 regularly puts a short pulse on col0 that is not part of a scan cycle.
// After the duration of PREPULSE_US, scanStart() checks the line again.
// The pre-pulse is over by then, while a real col0 strobe is still active.
static mbed::Timeout scanStartTimeout;       // One-shot hardware timer, calls scanStart().
static constexpr uint32_t PREPULSE_US = 20;  // Duration longer than the pre-pulse, shorter than the col0 strobe.

static volatile uint32_t col10end_US = 0;    // Timestamp (micros) of the start of the last column.

// Scan cycle state machine: the flags are raised in this order through a scan cycle.
// They stop a new cycle from being armed while one is pending or in progress.
static volatile bool interrupt_colcycleFlag = false; // Col0 edge seen by the isr, not yet picked up by loop().
static volatile bool pending_colcycleFlag = false;   // Picked up by loop(), waiting PREPULSE_US to rule out the pre-pulse.
static volatile bool active_colcycleFlag = false;    // Confirmed scan cycle, from col0 until col10 begins.
static volatile bool ended_colcycleFlag = false;     // Col10 has begun, waiting for loop() to finish the cycle.

static volatile uint8_t current_col = 0;             // Next column expected.

// Frame buffers (ping-pong): the isrs only read activeFrame and Output only writes buildFrame.
// The two pointers are swapped whenever Output commits a new frame.
static uint8_t frameA[11];
static uint8_t frameB[11];
static volatile uint8_t* activeFrame = frameA;
static uint8_t* buildFrame = frameB;

// Writes the 6 row outputs, which switch the npn/pnp row drivers.
// BSRR sets and clears in one write, so all rows change at the same instant.
static inline void writeRowsMask(uint8_t rowsmask) {
  uint32_t setMask = 0;

  if (rowsmask & (1U << 0)) setMask |= ROW0_BIT;
  if (rowsmask & (1U << 1)) setMask |= ROW1_BIT;
  if (rowsmask & (1U << 2)) setMask |= ROW2_BIT;
  if (rowsmask & (1U << 3)) setMask |= ROW3_BIT;
  if (rowsmask & (1U << 4)) setMask |= ROW4_BIT;
  if (rowsmask & (1U << 5)) setMask |= ROW5_BIT;

  uint32_t clearMask = ROW_ALL_MASK & ~setMask;

  ROW_PORT->BSRR = (clearMask << 16) | setMask;
}

// Called by scanStartTimeout, after a duration of PREPULSE_US. Checks if the line on col0 is high,
// indicating a false positive and cancelling the cycle.
// If low, initiates the scan-cycle follower isr state machine.
static void scanStart() {
  scanStartTimeout.detach();

  if (digitalRead(P_col0) == HIGH) { // False positive (pre-pulse), cancel.
    writeRowsMask(0b000000);         // Clear rows.
    pending_colcycleFlag = false;
    return;
  }
  pending_colcycleFlag = false;
  active_colcycleFlag = true;

  // Pin still low: a real scan cycle.
  // Drive the row note mask for col0, and the isrs take over from col1.
  current_col = 0;
  writeRowsMask(activeFrame[0] & 0x3F);
  current_col++;
}

// Col0 isr: only raises a flag (no timer or digitalWrite is allowed inside the isr).
// Loop() starts the pre-pulse timeout for it (see scanStartPending()).
static void col0_ISR() {
  if (active_colcycleFlag || pending_colcycleFlag) return; // Ignore col0 edges once a cycle is pending or active.
  interrupt_colcycleFlag = true;
  return;
}

// Col1 to col5 isrs: each pin fires twice per scan cycle (colN, then colN+5).
// Value of current_col distinguishes between the two.
static void col1_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 1) writeRowsMask(activeFrame[1] & 0x3F);
  else if (current_col == 6) writeRowsMask(activeFrame[6] & 0x3F);
  else return;
  current_col++;
}
static void col2_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 2) writeRowsMask(activeFrame[2] & 0x3F);
  else if (current_col == 7) writeRowsMask(activeFrame[7] & 0x3F);
  else return;
  current_col++;
}
static void col3_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 3) writeRowsMask(activeFrame[3] & 0x3F);
  else if (current_col == 8) writeRowsMask(activeFrame[8] & 0x3F);
  else return;
  current_col++;
}
static void col4_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 4) writeRowsMask(activeFrame[4] & 0x3F);
  else if (current_col == 9) writeRowsMask(activeFrame[9] & 0x3F);
  else return;
  current_col++;
}
static void col5_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 5) {
    writeRowsMask(activeFrame[5] & 0x3F);
    current_col++;
  }
  else if (current_col == 10) {     // Last column: hand the rest of the cycle over to loop().
    writeRowsMask(activeFrame[10] & 0x3F);
    active_colcycleFlag = false;
    ended_colcycleFlag = true;
    col10end_US = micros();         // Timestamp of col10, used by scanFinishCycle() to wait it out.
  }
  else return;
}

void scanSetup(){
  // Row outputs (D48, D52, D30, D32, D34, D36).
  pinMode(48, OUTPUT);
  pinMode(52, OUTPUT);
  pinMode(30, OUTPUT);
  pinMode(32, OUTPUT);
  pinMode(34, OUTPUT);
  pinMode(36, OUTPUT);
  // Column sense inputs and interrupts.
  pinMode(P_col0, INPUT_PULLUP);  // Fed by a schmitt trigger: normally high, low while the column is strobed.
  pinMode(P_col1, INPUT_PULLUP);
  pinMode(P_col2, INPUT_PULLUP);
  pinMode(P_col3, INPUT_PULLUP);
  pinMode(P_col4, INPUT_PULLUP);
  pinMode(P_col5, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(P_col0), col0_ISR, FALLING); // Falling edge = start of the column strobe.
  attachInterrupt(digitalPinToInterrupt(P_col1), col1_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col2), col2_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col3), col3_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col4), col4_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col5), col5_ISR, FALLING);
  writeRowsMask(0b000000);        // All rows off.
}

// Picks up the col0 flag and starts the pre-pulse timeout.
bool scanStartPending(){
  if (interrupt_colcycleFlag && !active_colcycleFlag && !pending_colcycleFlag) {
    interrupt_colcycleFlag = false;
    pending_colcycleFlag = true;
    scanStartTimeout.detach();                                      // Safety
    scanStartTimeout.attach_us(&scanStart, (uint32_t)PREPULSE_US);  // Timeout to the midpoint of col0, calls scanStart().
    return true;
  }
  return false;
}

// Checks if the final column (col10) of the scan cycle is still active,
// then turns all rows off until the next scan cycle and resets state variables.
bool scanFinishCycle() {
  if (!ended_colcycleFlag) {                      // No cycle waiting to be finished.
    return false;
  }
  if ((uint32_t)(micros() - col10end_US) < 130) { // Keep the rows driven for 130 us (the duration of the column strobe).
    return false;
  }
  writeRowsMask(0);
  current_col = 0;
  ended_colcycleFlag = false;
  return true;
}

// Returns true while a confirmed scan cycle is running.
bool scanIsActive() {
  return active_colcycleFlag;
}

// Returns true once col10 has begun and the cycle is waiting for scanFinishCycle().
bool scanEndPending() {
  return ended_colcycleFlag;
}

// Returns the frame buffer that Output writes the next scan cycle's row masks into.
uint8_t* scanBuildFrame() {
  return buildFrame;
}

// Swaps the two frame pointers. Interrupts are off so a column isr cannot disrupt the swap.
void scanCommitFrame() {
  noInterrupts();
  volatile uint8_t* swapPointer = activeFrame;
  activeFrame = buildFrame;
  buildFrame = (uint8_t*)swapPointer;
  interrupts();
}
