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

//*** scan follower: column sense inputs ***
const int P_col0 = 2;  
const int P_col1 = 3;
const int P_col2 = 4;
const int P_col3 = 5;
const int P_col4 = 6;
const int P_col5 = 7;

//*** scan follower: row outputs ***
GPIO_TypeDef* const ROW_PORT = GPIOK;

const uint32_t ROW0_BIT = GPIO_PIN_0;  // d48
const uint32_t ROW1_BIT = GPIO_PIN_2;  // d52
const uint32_t ROW2_BIT = GPIO_PIN_3;  // d30
const uint32_t ROW3_BIT = GPIO_PIN_4;  // d32
const uint32_t ROW4_BIT = GPIO_PIN_5;  // d34
const uint32_t ROW5_BIT = GPIO_PIN_6;  // d36

const uint32_t ROW_ALL_MASK =
  ROW0_BIT |
  ROW1_BIT |
  ROW2_BIT |
  ROW3_BIT |
  ROW4_BIT |
  ROW5_BIT;

//*** scan follower: timing ***
mbed::Timeout scanStartTimeout;       // hardware "timeout" timer
constexpr uint32_t PREPULSE_US = 20;  // col0 false positive timeout
volatile uint32_t col10end_US  = 0;   // interrupt timestamp

//*** scan follower: colcycle state machine (prevents re-arming / overlap) ***
static volatile bool interrupt_colcycleFlag = false; // interrupt detected
static volatile bool pending_colcycleFlag = false; // interrupt to be serviced + delay in loop (for prepulse)
static volatile bool active_colcycleFlag = false; // col0 - col10
static volatile bool ended_colcycleFlag = false; // col10 -> end-of-scan work in loop (rendering next frame)

static volatile uint8_t current_col = 0;

//*** scan follower: frame buffers (ping-pong) ***
static uint8_t frameA[11];
static uint8_t frameB[11];
static volatile uint8_t* activeFrame = frameA;     // pointers to current / next frame
static uint8_t* buildFrame = frameB;

// gpio write to 6 rows -> npn/pnp switching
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

// called by scanStartTimeout at the midpoint of col0
static void scanStart() {
  scanStartTimeout.detach();

  if (digitalRead(P_col0) == HIGH) { // pin inactive at col0 midpoint: it was the short pre-pulse (or a false positive), cancel
    writeRowsMask(0b000000);         // clear rows
    pending_colcycleFlag = false;
    return;
  }
  pending_colcycleFlag = false;
  active_colcycleFlag = true;

  // col 0
  current_col = 0;
  writeRowsMask(activeFrame[0] & 0x3F);
  current_col++;
}

//*** scan follower: column interrupts ***
// col0 isr: must only flag/timestamp, no timer or digitalWrite allowed
void col0_ISR() {
  if (active_colcycleFlag || pending_colcycleFlag) return;
  interrupt_colcycleFlag = true;    // interrupt flag
  return;
}

// col1-col5 isrs: each pin handles two columns (colN and colN+5)
void col1_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 1) writeRowsMask(activeFrame[1] & 0x3F);
  else if (current_col == 6) writeRowsMask(activeFrame[6] & 0x3F);
  else return;
  current_col++;
}
void col2_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 2) writeRowsMask(activeFrame[2] & 0x3F);
  else if (current_col == 7) writeRowsMask(activeFrame[7] & 0x3F);
  else return;
  current_col++;
}
void col3_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 3) writeRowsMask(activeFrame[3] & 0x3F);
  else if (current_col == 8) writeRowsMask(activeFrame[8] & 0x3F);
  else return;
  current_col++;
}
void col4_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 4) writeRowsMask(activeFrame[4] & 0x3F);
  else if (current_col == 9) writeRowsMask(activeFrame[9] & 0x3F);
  else return;
  current_col++;
}
void col5_ISR() {
  if (!active_colcycleFlag) return;
  if (current_col == 5) {
    writeRowsMask(activeFrame[5] & 0x3F);
    current_col++;
  }
  else if (current_col == 10) {     // end of cycle flag
    writeRowsMask(activeFrame[10] & 0x3F);
    active_colcycleFlag = false;
    ended_colcycleFlag = true;
    col10end_US = micros();         // wait until end of col 10 in loop
  }
  else return;
}

void scanSetup(){
  // scan follower: row outputs (d48, d52, d30, d32, d34, d36)
  pinMode(48, OUTPUT);
  pinMode(52, OUTPUT);
  pinMode(30, OUTPUT);
  pinMode(32, OUTPUT);
  pinMode(34, OUTPUT);
  pinMode(36, OUTPUT);
  // scan follower: column sense inputs + interrupts
  pinMode(P_col0, INPUT_PULLUP);  // normally high colsense pin <- schmitt trigger, active low
  pinMode(P_col1, INPUT_PULLUP);
  pinMode(P_col2, INPUT_PULLUP);
  pinMode(P_col3, INPUT_PULLUP);
  pinMode(P_col4, INPUT_PULLUP);
  pinMode(P_col5, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(P_col0), col0_ISR, FALLING); // interrupt on falling edge, calls col0_ISR
  attachInterrupt(digitalPinToInterrupt(P_col1), col1_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col2), col2_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col3), col3_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col4), col4_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col5), col5_ISR, FALLING);
  writeRowsMask(0b000000);        // initial off
}

bool scanStartPending(){
  // high priority: start scanStartTimeout from col0 interrupt
  if (interrupt_colcycleFlag && !active_colcycleFlag && !pending_colcycleFlag) {
    interrupt_colcycleFlag = false;
    pending_colcycleFlag = true;
    scanStartTimeout.detach();                                      // safety
    scanStartTimeout.attach_us(&scanStart, (uint32_t)PREPULSE_US);  // timeout to midpoint of col0, calls scanStart()
    return true;
  }
  return false;
}

bool scanInterruptPending() {
  return interrupt_colcycleFlag;
}

bool scanIsActive(){
  return active_colcycleFlag;
}

bool scanEndPending() {
    return ended_colcycleFlag;
}

bool scanFinishCycle() {
    if ((uint32_t)(micros() - col10end_US) < 130) {
        return false;
    }
    writeRowsMask(0);
    current_col = 0;
    ended_colcycleFlag = false;
    return true;
}


uint8_t* scanBuildFrame() {
    return buildFrame;
}

void scanCommitFrame() {
    noInterrupts();
    volatile uint8_t* swapPointer = activeFrame;
    activeFrame = buildFrame;
    buildFrame = (uint8_t*)swapPointer;
    interrupts();
}