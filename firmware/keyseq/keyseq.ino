//*** keyseq primary ***
// keyboard scan follower + sequencer for two casio mt-240s (primary arduino).
// follows casio a's column scan and drives its row lines directly; keyboard/sequencer notes
// routed to casio b are sent over i2c to the secondary arduino.

//*** libraries ***
#include <Arduino.h>
#include "mbed.h"
#include <Wire.h> // arduino i2c library, used for the mcp23017 and the secondary arduino
#include "stm32h7xx_hal_gpio.h"
#include <debounce.h>   

#include "keyboard.h"
#include "sequencer.h"
#include "menu.h"



//*** forward declarations ***
void keyscanStep();
void sendNotes();
void menuSelHandler(uint16_t command);

//*** scan follower: column sense inputs ***
const int P_col0 = 2;             // col0 interrupt pin
const int P_col1 = 3;
const int P_col2 = 4;
const int P_col3 = 5;
const int P_col4 = 6;
const int P_col5 = 7;
//const int P_col7 = 22;
//const int P_col7 = 26; //24x
//const int P_col8 = 40;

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

constexpr uint32_t PREPULSE_US = 20;
volatile uint32_t col10end_US  = 0;   // interrupt timestamp

//*** scan follower: colcycle state machine (prevents re-arming / overlap) ***
volatile bool interrupt_colcycleFlag = false;      // interrupt detected
volatile bool pending_colcycleFlag = false;        // interrupt to be serviced + delay in loop (for prepulse)
volatile bool active_colcycleFlag = false;  // col0 - col10
static volatile bool ended_colcycleFlag = false;   // col10 -> end-of-scan work in loop (rendering next frame)

volatile uint8_t current_col = 0;
volatile uint32_t colcycle_counter = 0;            // increments every col cycle

//*** scan follower: frame buffers (ping-pong) ***
static uint8_t frameA[11];
static uint8_t frameB[11];
static volatile uint8_t* activeFrame = frameA;     // pointers to current / next frame
static uint8_t* buildFrame = frameB;

#include "songs.h" //songs library

//*** sequencer: state ***
volatile uint32_t tempo = 255;            // user set, range 0 to 255. (255 - tempo) ranges from 255 to 0

//*** keyscan: pins & mcp23017 ***
const uint8_t KEYSCAN_OCT_PINS[5] = {9, 10, 11, 12, 13}; // output pins for dx7 key scan

const uint8_t MCP_I2CADDR = 0x20;         // mcp23017 i2c address: a0, a1, a2 all tied to gnd

// mcp23017 internal register addresses (IOCON.BANK=0 default)
const uint8_t MCP_IODIR_A = 0x00;         // i/o direction register for port a / b
const uint8_t MCP_IODIR_B = 0x01;
const uint8_t MCP_GPPU_A = 0x0C;          // pull-up configuration for port a / b
const uint8_t MCP_GPPU_B = 0x0D;
const uint8_t MCP_REG_A = 0x12;           // gpio register for port a / b
const uint8_t MCP_REG_B = 0x13;

//*** keyscan: timing & state ***
const uint32_t KEYSCAN_TIME_US = 200;     // keyscan max time per octave (us)
const uint32_t DEBOUNCE_TIME_MS = 5;      // debounce max time (ms)

static int keyscanOct = 0;                // keyscan octave cycler (0-4)
static uint32_t lastKeyscanTime_US = 0;   // keyscan octave timer
static uint32_t octSettleUntil_US = 0;    // octave switch settle deadline

static uint32_t keyscanDebounce_lastPress_ms[5][13] = {{0}};   // debounce timers for individual keys, press / release
static uint32_t keyscanDebounce_lastRelease_ms[5][13] = {{0}};

const char* keyNames[13] = {"C*", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B", "C"}; // diagnostic print note names


//*** note routing: keyboardABmode ***
enum KeySeqRoute : uint8_t {
  KEYSEQ_ROUTE_NONE = 0b00,
  KEYSEQ_ROUTE_A    = 0b01,
  KEYSEQ_ROUTE_B    = 0b10,
  KEYSEQ_ROUTE_BOTH = 0b11
};

constexpr uint8_t CASIO_A_BIT = 0b01;
constexpr uint8_t CASIO_B_BIT = 0b10;

volatile KeySeqRoute active_keyseqRoute = KEYSEQ_ROUTE_BOTH;

uint64_t currentNotes = 0;                // merged sequencer + keyboard notes

//*** secondary arduino link (casio b, i2c) ***
const uint8_t U2_I2CADDR = 0x12;
volatile uint64_t notesSend = 0;          // casio b note mask, waiting for i2c transmission
volatile bool send_Flag = false;          // true once notesSend has been sent for this cycle


//*** relays ***
struct Relay {
    uint8_t relay_pin;
    bool relay_state;
};

Relay relays[] = {                        // relay pins
    {24, false},                          // relays[0], drone sw
};




//*** active song selection ***
const SeqEvent* activeSequencerEvents = sequencerEvents_song0; // default
uint16_t activeEventCount = eventCount_song0;

//*** scan follower functions ***
// renderer: takes a 64b note mask and outputs it as a frame (11 cols x 6 rows)
void renderNotesToFrame(uint64_t notes, uint8_t Frame[11]) {
  for (int c = 0; c < 11; c++) Frame[c] = 0; // clear last rendered frame

  for (int i = 0; i < 60; i++) {             // for every note bit set, compute and or-mask it into col/row
    if (notes & (1ULL << i)) {
      int col = i / 6;
      int row = i % 6;
      Frame[col] |= (1U << row);
    }
  }
  if (notes & (1ULL << 60)) Frame[10] |= 0b000001; // special case: final single key (index 60) -> col 10 row 0
}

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
void scanStart() {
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




//*** secondary arduino link functions ***
// sends casio b's note mask (8 bytes, lsb first) once per col cycle
void sendNotes() {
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


//*** relay functions ***
void toggleRelay(int index)
{
    relays[index].relay_state = !relays[index].relay_state;

    digitalWrite(
        relays[index].relay_pin,
        relays[index].relay_state ? HIGH : LOW
    );
}


//*** menu: command handler ***
void menuSelHandler(uint16_t command) {
  if (!menuSelectionFlag) return;   // no event
  menuSelectionFlag = false;        // consume event

  uint8_t A = (command >> 8) & 0xF; // extract digits
  uint8_t B = (command >> 4) & 0xF;
  uint8_t C = command & 0xF;

  // song select
if (command <= 6) {
    sequencerSelectSong((uint8_t)command);
}

// tempo
else if (A == 0 && B == 3) {
    tempo = 255 - (18 - (C * 2));
}

  // tempo
  else if (A == 0 && B == 3) {      // 0 3 x
    tempo = 255 - (18-(C*2));
  }

  // keyboardABmode test
  if (command == 0x020) active_keyseqRoute = KEYSEQ_ROUTE_NONE;
  else if (command == 0x021) active_keyseqRoute = KEYSEQ_ROUTE_A;
  else if (command == 0x022) active_keyseqRoute = KEYSEQ_ROUTE_B;
  else if (command == 0x023) active_keyseqRoute = KEYSEQ_ROUTE_BOTH;

  // drone-mode relay
  if (command == 0x010) toggleRelay(0); // relays[0]

  // end of menu handler
  menuSelection =  0xFFF;           // reset menu selection
  return;
}




//*** setup ***
// note: order matters here (rows off before sequencer reset, i2c before mcp config)
void setup() {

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
  //pinMode(P_col6, INPUT_PULLUP);
  //pinMode(P_col7, INPUT_PULLUP);
  //pinMode(P_col8, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(P_col0), col0_ISR, FALLING); // interrupt on falling edge, calls col0_ISR
  attachInterrupt(digitalPinToInterrupt(P_col1), col1_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col2), col2_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col3), col3_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col4), col4_ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(P_col5), col5_ISR, FALLING);
  //attachInterrupt(digitalPinToInterrupt(P_col6), col6_ISR, FALLING);
  //attachInterrupt(digitalPinToInterrupt(P_col7), col7_ISR, FALLING);
  //attachInterrupt(digitalPinToInterrupt(P_col8), col8_ISR, FALLING);
  writeRowsMask(0b000000);        // initial off

  // sequencer
  sequencerReset();

  // relays
  for (auto &r : relays) {        // range-based for loop
    pinMode(r.relay_pin, OUTPUT);
    digitalWrite(r.relay_pin, LOW);
  }

  // i2c init
  Wire.begin();
  Wire.setClock(400000);          // 400 khz

  keyboardSetup();

  menuSetup();

  /*
  // keyscan: mcp23017 boot diagnostics
  Serial.println("BOOT: Ping MCP23017 at 0x");               // acknowledge
  Serial.print(MCP_I2CADDR, HEX);
  Serial.print(" ... ");
  Serial.println(mcpPing() ? "ACK" : "NO ACK");             // pass / fail
  uint8_t MCP_IODIR_A_readback = mcpReadReg(MCP_IODIR_A);   // read back MCP_IODIR_A
  Serial.print("MCP_IODIR_A readback: 0x");
  Serial.println(MCP_IODIR_A_readback, HEX);
  */
}


//*** loop ***
void loop() {
  // high priority: start scanStartTimeout from col0 interrupt
  if (interrupt_colcycleFlag && !active_colcycleFlag && !pending_colcycleFlag) {

    interrupt_colcycleFlag = false;
    pending_colcycleFlag = true;

    scanStartTimeout.detach();                                      // safety
    scanStartTimeout.attach_us(&scanStart, (uint32_t)PREPULSE_US);  // timeout to midpoint of col0, calls scanStart()
    return;
  }

  // end of scan
  if (ended_colcycleFlag) {

    if ((uint32_t)(micros() - col10end_US) < 130) return; // col10 hasn't finished yet

    // end-of-cycle
    writeRowsMask(0);
    current_col = 0;
    ended_colcycleFlag = false;

    // sequencer: tick every tempo division
    colcycle_counter++;
    if (colcycle_counter >= (255 - tempo)) {
      colcycle_counter = 0;
      sequencerTick();
    }

    // merge sequencer + keyboard notes
    uint64_t snapshot_seqNotes;
    uint64_t snapshot_keyNotes;
    uint64_t snapshot_keyseqRoute;
    noInterrupts();
      snapshot_seqNotes = seqNotes;
      snapshot_keyNotes = keyNotes;
      snapshot_keyseqRoute = active_keyseqRoute;
    interrupts();

    currentNotes = snapshot_seqNotes | snapshot_keyNotes;

    // keyboardABmode: route notes to casio a and/or b
    uint64_t notesA = (snapshot_keyseqRoute & CASIO_A_BIT) ? currentNotes : 0;
    uint64_t notesB = (snapshot_keyseqRoute & CASIO_B_BIT) ? currentNotes : 0;

    renderNotesToFrame(notesA, buildFrame); // renderer: fills buildFrame[0..10] with new notes

    noInterrupts();                         // swap frames using pointers, readies activeFrame[0..10] for next cycle
      volatile uint8_t* swapPointer = activeFrame;
      activeFrame = buildFrame;
      buildFrame = (uint8_t*)swapPointer;
    interrupts();

    // save casio b's note mask for later i2c transmission
    noInterrupts();
      notesSend = notesB;
    interrupts();

    send_Flag = false;
    return;
  }

  // idle-time services, only when colcycle is not running
  if (!active_colcycleFlag) {
    keyscanStep();
    menuService();
    menuSelHandler(menuSelection);
    sendNotes();
  }
}
