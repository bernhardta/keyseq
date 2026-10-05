//*** keyseq primary ***
// keyboard scan follower + sequencer for two casio mt-240s (primary arduino).
// follows casio a's column scan and drives its row lines directly; keyboard/sequencer notes
// routed to casio b are sent over i2c to the secondary arduino.

//*** libraries ***
#include <Arduino.h>
#include "mbed.h"
#include <Wire.h>                 // arduino i2c library, used for the mcp23017 and the secondary arduino
#include "stm32h7xx_hal_gpio.h"
#include <debounce.h>

//*** forward declarations ***
void keyscanStep();
void sendNotes();
void menuSelHandler(uint16_t command);

static void buttonHandler(uint8_t btnId, uint8_t btnState);
static void pollButtons();
void menuService();

void incremental_encoder();
void incremental_enter();
void incremental_clear();

void updateDisplay();
void writeBCD(uint8_t value);
void setEnablePins(bool en1, bool en2, bool en3);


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
static volatile bool active_colcycleFlag = false;  // col0 - col10
static volatile bool ended_colcycleFlag = false;   // col10 -> end-of-scan work in loop (rendering next frame)

volatile uint8_t current_col = 0;
volatile uint32_t colcycle_counter = 0;            // increments every col cycle

//*** scan follower: frame buffers (ping-pong) ***
static uint8_t frameA[11];
static uint8_t frameB[11];
static volatile uint8_t* activeFrame = frameA;     // pointers to current / next frame
static uint8_t* buildFrame = frameB;


//*** sequencer: types ***
enum onOff : uint8_t { NOTE_OFF = 0, NOTE_ON = 1 }; // type with two possible states

struct SeqEvent {                 // one sequencer event:
  uint16_t    eventTicks;         // wait time before applying this event
  onOff       eventType;          // NOTE_ON / NOTE_OFF
  uint8_t     eventNote;          // note (0..60)
};

//*** sequencer: state ***
volatile uint32_t tempo = 255;            // user set, range 0 to 255. (255 - tempo) ranges from 255 to 0
static uint16_t waitTicks = 0;            // how many ticks to wait until next SeqEvent
static uint16_t eventIndex = 0;           // index of sequencerEvents

volatile uint64_t seqNotes = 0;           // 64b mask produced by sequencer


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

volatile uint64_t keyNotes = 0;           // 64b mask produced by keyboard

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


//*** menu / 7-seg: pins ***
// bcd outputs
#define BCD_A   23
#define BCD_B   25
#define BCD_C   27
#define BCD_D   29
#define BCD_en1 31
#define BCD_en2 33
#define BCD_en3 35

// encoder / button inputs
#define incr_inA    39
#define incr_inB    37
#define incr_Enter  41
#define incr_Clear  43

//*** menu / 7-seg: timing ***
const uint32_t MENU_POLL_US = 500;        // non-blocking menu poll interval. start conservative, can reduce later if needed
uint32_t lastMenuPollUs = 0;

//*** menu / 7-seg: state ***
int digit = 0;

// encoder state / thresholding
int incrementer = 5;                      // kept from original logic intentionally
int incr_a = HIGH;
int incr_a_prev = HIGH;

// menu state (10 = off / unset)
int menu_flag = 0;
int menuA = 10;
int menuB = 10;
int menuC = 10;

uint16_t menuSelection = 0xFFF;
volatile bool menuSelectionFlag = false;

// dirty / event flags
volatile bool displayDirty = true;

// cached output state to avoid redundant digitalWrites
uint8_t lastBCDValue = 0xFF;
uint8_t lastEnableMask = 0xFF;

//*** menu / 7-seg: debounced buttons ***
static Button btn_incremental_enter(0, buttonHandler);
static Button btn_incremental_clear(1, buttonHandler);


//*** songs ***
// note mapping: 0 = C1 ... 60 = C6
// eventTicks = col cycles (x tempo) to wait before the event. 0 = simultaneous (chord).

//*** song 0: silence (all notes off, used as stop) ***
const SeqEvent sequencerEvents_song0[] = {
{64, NOTE_OFF, 0},
{0, NOTE_OFF, 1},
{0, NOTE_OFF, 2},
{0, NOTE_OFF, 3},
{0, NOTE_OFF, 4},
{0, NOTE_OFF, 5},
{0, NOTE_OFF, 6},
{0, NOTE_OFF, 7},
{0, NOTE_OFF, 8},
{0, NOTE_OFF, 9},
{0, NOTE_OFF, 10},
{0, NOTE_OFF, 11},
{0, NOTE_OFF, 12},
{0, NOTE_OFF, 13},
{0, NOTE_OFF, 14},
{0, NOTE_OFF, 15},
{0, NOTE_OFF, 16},
{0, NOTE_OFF, 17},
{0, NOTE_OFF, 18},
{0, NOTE_OFF, 19},
{0, NOTE_OFF, 20},
{0, NOTE_OFF, 21},
{0, NOTE_OFF, 22},
{0, NOTE_OFF, 23},
{0, NOTE_OFF, 24},
{0, NOTE_OFF, 25},
{0, NOTE_OFF, 26},
{0, NOTE_OFF, 27},
{0, NOTE_OFF, 28},
{0, NOTE_OFF, 29},
{0, NOTE_OFF, 30},
{0, NOTE_OFF, 31},
{0, NOTE_OFF, 32},
{0, NOTE_OFF, 33},
{0, NOTE_OFF, 34},
{0, NOTE_OFF, 35},
{0, NOTE_OFF, 36},
{0, NOTE_OFF, 37},
{0, NOTE_OFF, 38},
{0, NOTE_OFF, 39},
{0, NOTE_OFF, 40},
{0, NOTE_OFF, 41},
{0, NOTE_OFF, 42},
{0, NOTE_OFF, 43},
{0, NOTE_OFF, 44},
{0, NOTE_OFF, 45},
{0, NOTE_OFF, 46},
{0, NOTE_OFF, 47},
{0, NOTE_OFF, 48},
{0, NOTE_OFF, 49},
{0, NOTE_OFF, 50},
{0, NOTE_OFF, 51},
{0, NOTE_OFF, 52},
{0, NOTE_OFF, 53},
{0, NOTE_OFF, 54},
{0, NOTE_OFF, 55},
{0, NOTE_OFF, 56},
{0, NOTE_OFF, 57},
{0, NOTE_OFF, 58},
{0, NOTE_OFF, 59},
{0, NOTE_OFF, 60},
};
const uint16_t eventCount_song0 = sizeof(sequencerEvents_song0) / sizeof(sequencerEvents_song0[0]);

//*** song 1: chromatic scale up ***
const SeqEvent sequencerEvents_song1[] = {
{0, NOTE_ON, 0},
{1, NOTE_OFF, 0},
{0, NOTE_ON, 1},
{1, NOTE_OFF, 1},
{0, NOTE_ON, 2},
{1, NOTE_OFF, 2},
{0, NOTE_ON, 3},
{1, NOTE_OFF, 3},
{0, NOTE_ON, 4},
{1, NOTE_OFF, 4},
{0, NOTE_ON, 5},
{1, NOTE_OFF, 5},
{0, NOTE_ON, 6},
{1, NOTE_OFF, 6},
{0, NOTE_ON, 7},
{1, NOTE_OFF, 7},
{0, NOTE_ON, 8},
{1, NOTE_OFF, 8},
{0, NOTE_ON, 9},
{1, NOTE_OFF, 9},
{0, NOTE_ON, 10},
{1, NOTE_OFF, 10},
{0, NOTE_ON, 11},
{1, NOTE_OFF, 11},
{0, NOTE_ON, 12},
{1, NOTE_OFF, 12},
{0, NOTE_ON, 13},
{1, NOTE_OFF, 13},
{0, NOTE_ON, 14},
{1, NOTE_OFF, 14},
{0, NOTE_ON, 15},
{1, NOTE_OFF, 15},
{0, NOTE_ON, 16},
{1, NOTE_OFF, 16},
{0, NOTE_ON, 17},
{1, NOTE_OFF, 17},
{0, NOTE_ON, 18},
{1, NOTE_OFF, 18},
{0, NOTE_ON, 19},
{1, NOTE_OFF, 19},
{0, NOTE_ON, 20},
{1, NOTE_OFF, 20},
{0, NOTE_ON, 21},
{1, NOTE_OFF, 21},
{0, NOTE_ON, 22},
{1, NOTE_OFF, 22},
{0, NOTE_ON, 23},
{1, NOTE_OFF, 23},
{0, NOTE_ON, 24},
{1, NOTE_OFF, 24},
{0, NOTE_ON, 25},
{1, NOTE_OFF, 25},
{0, NOTE_ON, 26},
{1, NOTE_OFF, 26},
{0, NOTE_ON, 27},
{1, NOTE_OFF, 27},
{0, NOTE_ON, 28},
{1, NOTE_OFF, 28},
{0, NOTE_ON, 29},
{1, NOTE_OFF, 29},
{0, NOTE_ON, 30},
{1, NOTE_OFF, 30},
{0, NOTE_ON, 31},
{1, NOTE_OFF, 31},
{0, NOTE_ON, 32},
{1, NOTE_OFF, 32},
{0, NOTE_ON, 33},
{1, NOTE_OFF, 33},
{0, NOTE_ON, 34},
{1, NOTE_OFF, 34},
{0, NOTE_ON, 35},
{1, NOTE_OFF, 35},
{0, NOTE_ON, 36},
{1, NOTE_OFF, 36},
{0, NOTE_ON, 37},
{1, NOTE_OFF, 37},
{0, NOTE_ON, 38},
{1, NOTE_OFF, 38},
{0, NOTE_ON, 39},
{1, NOTE_OFF, 39},
{0, NOTE_ON, 40},
{1, NOTE_OFF, 40},
{0, NOTE_ON, 41},
{1, NOTE_OFF, 41},
{0, NOTE_ON, 42},
{1, NOTE_OFF, 42},
{0, NOTE_ON, 43},
{1, NOTE_OFF, 43},
{0, NOTE_ON, 44},
{1, NOTE_OFF, 44},
{0, NOTE_ON, 45},
{1, NOTE_OFF, 45},
{0, NOTE_ON, 46},
{1, NOTE_OFF, 46},
{0, NOTE_ON, 47},
{1, NOTE_OFF, 47},
{0, NOTE_ON, 48},
{1, NOTE_OFF, 48},
{0, NOTE_ON, 49},
{1, NOTE_OFF, 49},
{0, NOTE_ON, 50},
{1, NOTE_OFF, 50},
{0, NOTE_ON, 51},
{1, NOTE_OFF, 51},
{0, NOTE_ON, 52},
{1, NOTE_OFF, 52},
{0, NOTE_ON, 53},
{1, NOTE_OFF, 53},
{0, NOTE_ON, 54},
{1, NOTE_OFF, 54},
{0, NOTE_ON, 55},
{1, NOTE_OFF, 55},
{0, NOTE_ON, 56},
{1, NOTE_OFF, 56},
{0, NOTE_ON, 57},
{1, NOTE_OFF, 57},
{0, NOTE_ON, 58},
{1, NOTE_OFF, 58},
{0, NOTE_ON, 59},
{1, NOTE_OFF, 59},
{0, NOTE_ON, 60},
{1, NOTE_OFF, 60},
};
const uint16_t eventCount_song1 = sizeof(sequencerEvents_song1) / sizeof(sequencerEvents_song1[0]);

//*** song 2: chromatic scale down ***
const SeqEvent sequencerEvents_song2[] = {
{0, NOTE_ON, 60},
{1, NOTE_OFF, 60},
{0, NOTE_ON, 59},
{1, NOTE_OFF, 59},
{0, NOTE_ON, 58},
{1, NOTE_OFF, 58},
{0, NOTE_ON, 57},
{1, NOTE_OFF, 57},
{0, NOTE_ON, 56},
{1, NOTE_OFF, 56},
{0, NOTE_ON, 55},
{1, NOTE_OFF, 55},
{0, NOTE_ON, 54},
{1, NOTE_OFF, 54},
{0, NOTE_ON, 53},
{1, NOTE_OFF, 53},
{0, NOTE_ON, 52},
{1, NOTE_OFF, 52},
{0, NOTE_ON, 51},
{1, NOTE_OFF, 51},
{0, NOTE_ON, 50},
{1, NOTE_OFF, 50},
{0, NOTE_ON, 49},
{1, NOTE_OFF, 49},
{0, NOTE_ON, 48},
{1, NOTE_OFF, 48},
{0, NOTE_ON, 47},
{1, NOTE_OFF, 47},
{0, NOTE_ON, 46},
{1, NOTE_OFF, 46},
{0, NOTE_ON, 45},
{1, NOTE_OFF, 45},
{0, NOTE_ON, 44},
{1, NOTE_OFF, 44},
{0, NOTE_ON, 43},
{1, NOTE_OFF, 43},
{0, NOTE_ON, 42},
{1, NOTE_OFF, 42},
{0, NOTE_ON, 41},
{1, NOTE_OFF, 41},
{0, NOTE_ON, 40},
{1, NOTE_OFF, 40},
{0, NOTE_ON, 39},
{1, NOTE_OFF, 39},
{0, NOTE_ON, 38},
{1, NOTE_OFF, 38},
{0, NOTE_ON, 37},
{1, NOTE_OFF, 37},
{0, NOTE_ON, 36},
{1, NOTE_OFF, 36},
{0, NOTE_ON, 35},
{1, NOTE_OFF, 35},
{0, NOTE_ON, 34},
{1, NOTE_OFF, 34},
{0, NOTE_ON, 33},
{1, NOTE_OFF, 33},
{0, NOTE_ON, 32},
{1, NOTE_OFF, 32},
{0, NOTE_ON, 31},
{1, NOTE_OFF, 31},
{0, NOTE_ON, 30},
{1, NOTE_OFF, 30},
{0, NOTE_ON, 29},
{1, NOTE_OFF, 29},
{0, NOTE_ON, 28},
{1, NOTE_OFF, 28},
{0, NOTE_ON, 27},
{1, NOTE_OFF, 27},
{0, NOTE_ON, 26},
{1, NOTE_OFF, 26},
{0, NOTE_ON, 25},
{1, NOTE_OFF, 25},
{0, NOTE_ON, 24},
{1, NOTE_OFF, 24},
{0, NOTE_ON, 23},
{1, NOTE_OFF, 23},
{0, NOTE_ON, 22},
{1, NOTE_OFF, 22},
{0, NOTE_ON, 21},
{1, NOTE_OFF, 21},
{0, NOTE_ON, 20},
{1, NOTE_OFF, 20},
{0, NOTE_ON, 19},
{1, NOTE_OFF, 19},
{0, NOTE_ON, 18},
{1, NOTE_OFF, 18},
{0, NOTE_ON, 17},
{1, NOTE_OFF, 17},
{0, NOTE_ON, 16},
{1, NOTE_OFF, 16},
{0, NOTE_ON, 15},
{1, NOTE_OFF, 15},
{0, NOTE_ON, 14},
{1, NOTE_OFF, 14},
{0, NOTE_ON, 13},
{1, NOTE_OFF, 13},
{0, NOTE_ON, 12},
{1, NOTE_OFF, 12},
{0, NOTE_ON, 11},
{1, NOTE_OFF, 11},
{0, NOTE_ON, 10},
{1, NOTE_OFF, 10},
{0, NOTE_ON, 9},
{1, NOTE_OFF, 9},
{0, NOTE_ON, 8},
{1, NOTE_OFF, 8},
{0, NOTE_ON, 7},
{1, NOTE_OFF, 7},
{0, NOTE_ON, 6},
{1, NOTE_OFF, 6},
{0, NOTE_ON, 5},
{1, NOTE_OFF, 5},
{0, NOTE_ON, 4},
{1, NOTE_OFF, 4},
{0, NOTE_ON, 3},
{1, NOTE_OFF, 3},
{0, NOTE_ON, 2},
{1, NOTE_OFF, 2},
{0, NOTE_ON, 1},
{1, NOTE_OFF, 1},
{0, NOTE_ON, 0},
{1, NOTE_OFF, 0},
};
const uint16_t eventCount_song2 = sizeof(sequencerEvents_song2) / sizeof(sequencerEvents_song2[0]);

//*** song 3 ***
const SeqEvent sequencerEvents_song3[] = {
    
//4+
  {0, NOTE_ON, 40}, 	//E4+

//chr.m1.1
  {2, NOTE_OFF, 40}, 	//E4x
  {0, NOTE_ON, 44},	//G#4+
  {0, NOTE_ON, 4},      //E1+

//1+
  {2, NOTE_OFF, 44},	//G#4x
  {0, NOTE_ON, 47},	//B4+
			//(E1)

//2
  {2, NOTE_OFF, 47},	//B4x
  {0, NOTE_ON, 52},	//E5+
			//(E1)

//2+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 54},	//F#5+
			//(E1)

//3
  {2, NOTE_OFF, 54},	//F#5x
  {0, NOTE_ON, 52},	//E5+
			//(E1)

//3+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 51},	//D#5+
			//(E1)

//4
  {2, NOTE_OFF, 4},      //E1x
			//(D#5)
  {0, NOTE_ON, 3},	//D#1+

//4+
  {2, NOTE_OFF, 51},	//D#5x
  {0, NOTE_ON, 47},	//B4+
			//(D#1)

//chr.m2.1
  {2, NOTE_OFF, 47},	//B4x
  {0, NOTE_OFF, 3},	//D#1x
  {0, NOTE_ON, 51},	//D#5+
  {0, NOTE_ON, 1},	//C#1+

//1+
  {2, NOTE_OFF, 51},	//D#5x
  {0, NOTE_ON, 52},	//E5+
			//(C#1)

//2
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 44},	//G#4+
			//(C#1)

//2+
  {2, NOTE_OFF, 44}, 	//G#4x
  {0, NOTE_ON, 49}, 	//C#5+
			//(C#1)

//3+
  {4, NOTE_OFF, 49},	//C#5x
  {0, NOTE_ON, 47},	//B4+
			//(C#1)

//4
  {2, NOTE_OFF, 47},	//B4-
  {0, NOTE_OFF, 1},	//C#1x
  {0, NOTE_ON, 44},	//G#4+
  {0, NOTE_ON, 3},	//D#1+

//4+
  {2, NOTE_OFF, 44},	//G#4x
  {0, NOTE_ON, 42},	//F#4+
  			//(D#1)

//chr.m3.1
  {2, NOTE_OFF, 42}, 	//F#4x
  {0, NOTE_OFF, 3},	//D#1x
  {0, NOTE_ON, 44},	//G#4+
  {0, NOTE_ON, 4},      //E1+

//1+
  {2, NOTE_OFF, 44},	//G#4x
  {0, NOTE_ON, 47},	//B4+
			//(E1)

//2
  {2, NOTE_OFF, 47},	//B4x
  {0, NOTE_ON, 52},	//E5+
			//(E1)

//2+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 54},	//F#5+
			//(E1)

//3
  {2, NOTE_OFF, 54},	//F#5x
  {0, NOTE_ON, 52},	//E5+
			//(E1)

//3+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 51},	//D#5+
			//(E1)

//4
  {2, NOTE_OFF, 4},      //E1x
			//(D#5)
  {0, NOTE_ON, 3},	//D#1+

//4+
  {2, NOTE_OFF, 51},	//D#5x
  {0, NOTE_ON, 47},	//B4+
			//(D#1)

//chr.m4.1
  {2, NOTE_OFF, 47},	//B4x
  {0, NOTE_OFF, 3},	//D#1x
  {0, NOTE_ON, 52},	//E5+
  {0, NOTE_ON, 1},	//C#1+

//1+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 51},	//D#5+
			//(C#1)

//2
  {2, NOTE_OFF, 51},	//D#5x
  {0, NOTE_ON, 52},	//E5+
			//(C#1)

//2+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 59},	//B5+
			//(C#1)

//3
  {2, NOTE_OFF, 1}, 	//C#1x
  {0, NOTE_OFF, 59},    //B5x
  {0, NOTE_ON, 3},      //D#1+

//3+
  {2, NOTE_ON, 56},     //G#5+
			//(D#1)

//4
  {2, NOTE_OFF, 56},	//G#5x
  {0, NOTE_ON, 54},	//F#5+
			//(D#1)

//4+
  {2, NOTE_OFF, 54},	//F#5x
  {0, NOTE_ON, 56},	//G#5+
			//(D#1)

//chr.m5.1
  {2, NOTE_OFF, 56},	//G#5x
  {0, NOTE_OFF, 3},	//D#1x
  {0, NOTE_ON, 4},	//E1+

//1+
  {2, NOTE_ON, 47},	//B4+
			//(E1)

//2
  {2, NOTE_OFF, 47},	//B4x
  {0, NOTE_ON, 52},	//E5+
			//(E1)

//2+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 54},	//F#5+
			//(E1)

//3
  {2, NOTE_OFF, 54},	//F#5x
  {0, NOTE_ON, 52},	//E5+
			//(E1)

//3+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 47},	//B4+
			//(E1)

//4
  {2, NOTE_OFF, 47},	//B4x
  {0, NOTE_OFF, 4},	//E1x
  {0, NOTE_ON, 3},	//D#1+

//4+
  {2, NOTE_ON, 47},	//B4+
			//(D#1)

//chr.m6.1
  {2, NOTE_OFF, 47}, 	//B4x
  {0, NOTE_OFF, 3},	//D#1x
  {0, NOTE_ON, 51},	//D#5+
  {0, NOTE_ON, 1},	//C#1

//1+
  {2, NOTE_OFF, 51},	//D#5x
  {0, NOTE_ON, 52},	//E5+
			//(C#1)

//2
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 44},	//G#4+
			//(C#1)

//2+
  {2, NOTE_OFF, 44},	//G#4x
  {0, NOTE_ON, 49},	//C#5+   
			//(C#1)
//3+
  {4, NOTE_OFF, 49},    //C#5x
  {0, NOTE_ON, 47},	//B4+
			//(C#1)

//4
  {2, NOTE_OFF, 1},	//C#1x
			//(B4)
  {0, NOTE_ON, 3},	//D#1+

//4+
  {2, NOTE_OFF, 47},    //B4x
  {0, NOTE_ON, 42},	//F#4+
			//(D#1)

//chr.m7.1
  {2, NOTE_OFF, 42}, 	//F#4x
  {0, NOTE_OFF, 3},	//D#1x
  {0, NOTE_ON, 44},	//G#4+
  {0, NOTE_ON, 4},      //E1+

//1+
  {2, NOTE_OFF, 44},	//G#4x
  {0, NOTE_ON, 47},	//B4+
			//(E1)

//2
  {2, NOTE_OFF, 47},	//B4x
  {0, NOTE_ON, 52},	//E5+
			//(E1)

//2+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 54},	//F#5+
			//(E1)

//3
  {2, NOTE_OFF, 54},	//F#5x
  {0, NOTE_ON, 52},	//E5+
			//(E1)

//3+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 51},	//D#5+
			//(E1)

//4
  {2, NOTE_OFF, 4},      //E1x
			//(D#5)
  {0, NOTE_ON, 3},	//D#1+

//4+
  {2, NOTE_OFF, 51},	//D#5x
  {0, NOTE_ON, 47},	//B4+
			//(D#1)

//chr.m8.1
  {2, NOTE_OFF, 47},	//B4x
  {0, NOTE_OFF, 3},	//D#1x
  {0, NOTE_ON, 52},	//E5+
  {0, NOTE_ON, 1},	//C#1+

//1+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 51},	//D#5+
			//(C#1)

//2
  {2, NOTE_OFF, 51},	//D#5x
  {0, NOTE_ON, 52},	//E5+
			//(C#1)

//2+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 56},	//G#5+
			//(C#1)

//3
  {2, NOTE_OFF, 1}, 	//C#1x
  {0, NOTE_OFF, 56},    //G#5x
  {0, NOTE_ON, 11},      //B1+

//3+
  {2, NOTE_ON, 54},     //F#5+
			//(B1)

//4
  {2, NOTE_OFF, 54},	//G#5x
  {0, NOTE_ON, 52},	//E5+
			//(B1)

//4+
  {2, NOTE_OFF, 52},	//E5x
  {0, NOTE_ON, 54},	//F#5+
  {0, NOTE_ON, 40}, 	//E4+
  			//(B1)
};
const uint16_t eventCount_song3 = sizeof(sequencerEvents_song3) / sizeof(sequencerEvents_song3[0]);

//*** song 4: 10<3 / piano ***
const SeqEvent sequencerEvents_song4[] = {
{0, NOTE_ON, 5},       //F1 T

{16, NOTE_ON, 6},     //F#1 B    

{8, NOTE_ON, 0},       //C1 B

{5, NOTE_ON, 15},    //D#2 BT

{5, NOTE_ON, 12},    //C2 T     
{0, NOTE_OFF, 15},

{1, NOTE_ON, 9},       //A1 B*
{0, NOTE_OFF, 5}, 
{0, NOTE_OFF, 6},

{1, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},   

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59}, 
{0, NOTE_OFF, 0},          
{0, NOTE_OFF, 9}, 
{0, NOTE_OFF, 12},     

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_OFF, 45},

//m2
{0, NOTE_ON, 5},       //F1 T

{16, NOTE_ON, 6},     //F#1 B    

{8, NOTE_ON, 0},       //C1 B

{5, NOTE_ON, 15},    //D#2 BT

{5, NOTE_ON, 12},    //C2 T     
{0, NOTE_OFF, 15},

{1, NOTE_ON, 9},       //A1 B*
{0, NOTE_OFF, 5}, 
{0, NOTE_OFF, 6},

{1, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},   

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 27},      //D#3 B

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59}, 
{0, NOTE_OFF, 0},          
{0, NOTE_OFF, 9}, 
{0, NOTE_OFF, 12},     

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_OFF, 45},
{0, NOTE_OFF, 27},

//m3
{0, NOTE_ON, 5},       //F1 T

{16, NOTE_ON, 6},     //F#1 B    

{8, NOTE_ON, 0},       //C1 B

{5, NOTE_ON, 15},    //D#2 BT

{5, NOTE_ON, 12},    //C2 T     
{0, NOTE_OFF, 15},

{4, NOTE_ON, 9},       //A1 B*
{0, NOTE_OFF, 5}, 
{0, NOTE_OFF, 6},

{1, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},   

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_ON, 27},      //D#3 B
{0, NOTE_OFF, 59}, 
{0, NOTE_OFF, 0},          
{0, NOTE_OFF, 9}, 
{0, NOTE_OFF, 12},     

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_OFF, 45},
{0, NOTE_OFF, 27},

//m4
{0, NOTE_ON, 5},       //F1 T
{4, NOTE_ON, 20},      //G#2 T

{12, NOTE_ON, 6},     //F#1 B  
{0, NOTE_ON, 15},    //D#2 BT  

{8, NOTE_ON, 0},       //C1 B

{5, NOTE_ON, 12},    //C2 T     
{0, NOTE_OFF, 15},

{6, NOTE_ON, 9},       //A1 B*
{0, NOTE_OFF, 5}, 
{0, NOTE_OFF, 6},
{0, NOTE_OFF, 20},   

{1, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},   

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_ON, 27},      //D#3 B
{0, NOTE_OFF, 0},          
{0, NOTE_OFF, 9}, 
{0, NOTE_OFF, 12},     
{0, NOTE_OFF, 59}, 

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_OFF, 45},
{0, NOTE_OFF, 27},

//m5
{0, NOTE_ON, 5},       //F1 T
{4, NOTE_ON, 20},      //G#2 T

{12, NOTE_ON, 6},     //F#1 B  
{0, NOTE_ON, 15},    //D#2 BT  
{0, NOTE_ON, 33},    //A3 A  

{8, NOTE_ON, 0},       //C1 B

{5, NOTE_ON, 12},    //C2 T    
{0, NOTE_ON, 30},    //F#3 A  
{0, NOTE_OFF, 15},

{6, NOTE_ON, 9},       //A1 B*
{0, NOTE_OFF, 5}, 
{0, NOTE_OFF, 6},
{0, NOTE_OFF, 20},   

{1, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},   

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 27},      //D#3 B
{0, NOTE_OFF, 0},          
{0, NOTE_OFF, 9}, 
{0, NOTE_OFF, 12},     

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59}, 
{0, NOTE_OFF, 30}, 
{0, NOTE_OFF, 33},     

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_OFF, 45},
{0, NOTE_OFF, 27},

//m6

{0, NOTE_ON, 5},       //F1 T

{4, NOTE_ON, 20},      //G#2 T

{4, NOTE_ON, 29},      //F3 A

{8, NOTE_ON, 6},     //F#1 B  
{0, NOTE_ON, 20},      //G#2 T   
{0, NOTE_ON, 15},    //D#2 BT  
{0, NOTE_ON, 30},    //F#3 A  

{8, NOTE_ON, 0},       //C1 B

{5, NOTE_ON, 12},    //C2 T    
{0, NOTE_ON, 33},    //A3 A  
{0, NOTE_OFF, 15},

{6, NOTE_ON, 9},       //A1 B*
{0, NOTE_OFF, 5}, 
{0, NOTE_OFF, 6},
{0, NOTE_OFF, 20},   
{0, NOTE_OFF, 29},   

{1, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},   

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 27},      //D#3 B
{0, NOTE_OFF, 0},          
{0, NOTE_OFF, 9}, 
{0, NOTE_OFF, 12},     

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59}, 
{0, NOTE_OFF, 30}, 
{0, NOTE_OFF, 33},     

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_OFF, 45},
{0, NOTE_OFF, 27},

//m7
{0, NOTE_ON, 5},       //F1 T

{4, NOTE_ON, 20},      //G#2 T

{4, NOTE_ON, 29},      //F3 A  

{8, NOTE_ON, 6},     //F#1 B  
{0, NOTE_ON, 20},      //G#2 T   
{0, NOTE_ON, 15},    //D#2 BT  
{0, NOTE_ON, 33},    //A3 A  

{8, NOTE_ON, 0},       //C1 B

{5, NOTE_ON, 12},    //C2 T    
{0, NOTE_ON, 30},    //F#3 A
{0, NOTE_ON, 26},    //D3 F  
{0, NOTE_OFF, 15},

{6, NOTE_ON, 9},       //A1 B*
{0, NOTE_ON, 24},    //C3 F
{0, NOTE_OFF, 5}, 
{0, NOTE_OFF, 6},
{0, NOTE_OFF, 20},   
{0, NOTE_OFF, 26},    
{0, NOTE_OFF, 29},   

{4, NOTE_ON, 59},     //B5 B
{0, NOTE_ON, 20},      //G#2 T  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},   

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 27},      //D#3 B
{0, NOTE_OFF, 0},          
{0, NOTE_OFF, 9}, 
{0, NOTE_OFF, 12},
{0, NOTE_OFF, 20},
{0, NOTE_OFF, 24},     

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59}, 
{0, NOTE_OFF, 30}, 
{0, NOTE_OFF, 33},     

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_OFF, 45},
{0, NOTE_OFF, 27},

//m8 (like m1)    

{0, NOTE_ON, 5},       //F1 T

{16, NOTE_ON, 6},     //F#1 B    

{8, NOTE_ON, 0},       //C1 B

{5, NOTE_ON, 15},    //D#2 BT

{5, NOTE_ON, 12},    //C2 T     
{0, NOTE_OFF, 15},

{1, NOTE_ON, 9},       //A1 B*
{0, NOTE_OFF, 5}, 
{0, NOTE_OFF, 6},

{1, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},   

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{4, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59}, 
{0, NOTE_OFF, 0},          
{0, NOTE_OFF, 9}, 
{0, NOTE_OFF, 12},     

{4, NOTE_ON, 59},     //B5 B  
{0, NOTE_OFF, 45},  

{8, NOTE_ON, 45},     //A4 B 
{0, NOTE_OFF, 59},          

{8, NOTE_OFF, 45},
};
const uint16_t eventCount_song4 = sizeof(sequencerEvents_song4) / sizeof(sequencerEvents_song4[0]);

//*** song 5: bach, prelude in c minor, bwv 847 ***

const SeqEvent sequencerEvents_song5[] = {
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 30},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 30},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 22},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 22},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 22},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 22},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 34},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 22},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 22},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 22},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 22},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 20},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 20},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 20},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 20},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 20},
  {0, NOTE_ON, 46},
  {1, NOTE_OFF, 20},
  {0, NOTE_OFF, 46},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 20},
  {0, NOTE_ON, 46},
  {1, NOTE_OFF, 20},
  {0, NOTE_OFF, 46},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 46},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 46},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 46},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 46},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 32},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 32},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 32},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 32},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 32},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 32},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 32},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 32},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 33},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 33},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 33},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 33},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 31},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 22},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 22},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 31},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 20},
  {0, NOTE_ON, 29},
  {1, NOTE_OFF, 20},
  {0, NOTE_OFF, 29},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 23},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 23},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 20},
  {0, NOTE_ON, 29},
  {1, NOTE_OFF, 20},
  {0, NOTE_OFF, 29},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 23},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 23},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 21},
  {0, NOTE_ON, 30},
  {1, NOTE_OFF, 21},
  {0, NOTE_OFF, 30},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 21},
  {0, NOTE_ON, 30},
  {1, NOTE_OFF, 21},
  {0, NOTE_OFF, 30},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 31},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 31},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 33},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 33},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 33},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 33},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 19},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {1, NOTE_OFF, 19},
  {0, NOTE_ON, 23},
  {1, NOTE_OFF, 23},
  {0, NOTE_ON, 26},
  {1, NOTE_OFF, 26},
  {0, NOTE_ON, 29},
  {1, NOTE_OFF, 29},
  {0, NOTE_ON, 32},
  {1, NOTE_OFF, 32},
  {0, NOTE_ON, 29},
  {1, NOTE_OFF, 29},
  {0, NOTE_ON, 28},
  {1, NOTE_OFF, 28},
  {0, NOTE_ON, 29},
  {1, NOTE_OFF, 29},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 29},
  {1, NOTE_OFF, 29},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 32},
  {1, NOTE_OFF, 32},
  {0, NOTE_ON, 29},
  {1, NOTE_OFF, 29},
  {0, NOTE_ON, 28},
  {1, NOTE_OFF, 28},
  {0, NOTE_ON, 29},
  {1, NOTE_OFF, 29},
  {0, NOTE_ON, 19},
  {1, NOTE_OFF, 19},
  {0, NOTE_ON, 24},
  {1, NOTE_OFF, 24},
  {0, NOTE_ON, 27},
  {1, NOTE_OFF, 27},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 31},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 31},
  {0, NOTE_ON, 30},
  {1, NOTE_OFF, 30},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 31},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 39},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 39},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 32},
  {1, NOTE_OFF, 32},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 31},
  {0, NOTE_ON, 32},
  {1, NOTE_OFF, 32},
  {0, NOTE_ON, 19},
  {1, NOTE_OFF, 19},
  {0, NOTE_ON, 21},
  {1, NOTE_OFF, 21},
  {0, NOTE_ON, 30},
  {1, NOTE_OFF, 30},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 39},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 42},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 45},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 42},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 39},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 19},
  {1, NOTE_OFF, 19},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 48},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 50},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 51},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 47},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 48},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 45},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 47},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 48},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 55},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 55},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 56},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 56},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 32},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 55},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 31},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 43},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 41},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 41},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 43},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 44},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 44},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 41},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 41},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 41},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 41},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 41},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 41},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 41},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 41},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 43},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 41},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 41},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 51},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 51},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 39},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 39},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 38},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 27},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 39},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 26},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 34},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 31},
  {0, NOTE_OFF, 34},
  {0, NOTE_OFF, 36},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 40},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 46},
  {1, NOTE_OFF, 46},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 48},
  {0, NOTE_ON, 46},
  {1, NOTE_OFF, 46},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 40},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 32},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 24},
  {0, NOTE_OFF, 29},
  {0, NOTE_OFF, 32},
  {0, NOTE_OFF, 36},
  {0, NOTE_OFF, 41},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 40},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 39},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 39},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 39},
  {1, NOTE_OFF, 39},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {1, NOTE_OFF, 24},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 47},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 50},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 47},
  {1, NOTE_OFF, 47},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 40},
  {0, NOTE_ON, 49},
  {1, NOTE_OFF, 49},
  {0, NOTE_ON, 46},
  {1, NOTE_OFF, 46},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 48},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 46},
  {1, NOTE_OFF, 46},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 40},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 40},
  {0, NOTE_ON, 43},
  {1, NOTE_OFF, 43},
  {0, NOTE_ON, 40},
  {1, NOTE_OFF, 40},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 35},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},

  // ritardando start
  // duration progression:
  // 2, 2, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 5, 6, 8, 12, 16, 20, 24
  {0, NOTE_ON, 24},
  {2, NOTE_OFF, 24},
  {0, NOTE_ON, 31},
  {2, NOTE_OFF, 31},
  {0, NOTE_ON, 36},
  {2, NOTE_OFF, 36},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 46},
  {2, NOTE_OFF, 46},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 44},
  {3, NOTE_OFF, 44},
  {0, NOTE_ON, 48},
  {3, NOTE_OFF, 48},
  {0, NOTE_ON, 53},
  {3, NOTE_OFF, 53},
  {0, NOTE_ON, 50},
  {3, NOTE_OFF, 50},
  {0, NOTE_ON, 53},
  {4, NOTE_OFF, 53},
  {0, NOTE_ON, 56},
  {4, NOTE_OFF, 56},
  {0, NOTE_ON, 60},
  {5, NOTE_OFF, 60},
  {0, NOTE_ON, 59},
  {6, NOTE_OFF, 59},
  {0, NOTE_ON, 60},
  {8, NOTE_OFF, 60},
  {0, NOTE_ON, 55},
  {12, NOTE_OFF, 55},
  {0, NOTE_ON, 53},
  {12, NOTE_OFF, 53},
  {0, NOTE_ON, 50},
  {12, NOTE_OFF, 50},
  {0, NOTE_ON, 52},
  {12, NOTE_OFF, 52},

  {256, NOTE_ON, 0}, //ending pause
  {1, NOTE_OFF, 0},
};
const uint16_t eventCount_song5 = sizeof(sequencerEvents_song5) / sizeof(sequencerEvents_song5[0]);

const SeqEvent sequencerEvents_song6[] = {
//m1
  {0, NOTE_ON, 19},
  {2, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 19},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 48},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 50},
//m2
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 47},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 16},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 16},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 21},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 48},
//m3
  {2, NOTE_OFF, 21},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 42},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
//m4
  {2, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 36},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_ON, 42},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_OFF, 45},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
//m5
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 50},
//m6
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 47},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 45},
//m7
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 25},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 25},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 42},
  {4, NOTE_OFF, 36},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
//m8
  {4, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 19},
  {0, NOTE_OFF, 31},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 43},
  {2, NOTE_ON, 47},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 23},
  {0, NOTE_ON, 19},
//m9
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 55},
  {6, NOTE_OFF, 19},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 30},
  {6, NOTE_OFF, 30},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
//m10
  {6, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 38},
  {6, NOTE_OFF, 30},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 31},
  {6, NOTE_OFF, 28},
  {0, NOTE_OFF, 31},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
//m11
  {6, NOTE_OFF, 26},
  {0, NOTE_OFF, 30},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 35},
  {1, NOTE_ON, 36},
  {6, NOTE_OFF, 28},
  {0, NOTE_OFF, 31},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 33},
  {6, NOTE_OFF, 30},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 35},
//m12
  {6, NOTE_OFF, 31},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 33},
  {2, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 47},
//m13
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 14},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 14},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
//m14
  {1, NOTE_ON, 35},
  {1, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 50},
//m15
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 50},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 54},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
//m16
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 42},
//m17
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 19},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 28},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 48},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 50},
//m18
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 16},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 16},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
//m19
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 21},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 21},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
//m20
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 33},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 45},
//m21
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 48},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 50},
//m22
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 47},
  {0, NOTE_OFF, 50},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 47},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
//m23
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 25},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 25},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 36},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 19},
//m24
  {2, NOTE_ON, 31},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {6, NOTE_OFF, 19},
  {0, NOTE_ON, 30},
  {6, NOTE_OFF, 30},
  {0, NOTE_OFF, 31},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
//m25
  {6, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 38},
  {6, NOTE_OFF, 30},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 31},
  {6, NOTE_OFF, 28},
  {0, NOTE_OFF, 31},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
//m26
  {6, NOTE_OFF, 26},
  {0, NOTE_OFF, 30},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 36},
  {6, NOTE_OFF, 28},
  {0, NOTE_OFF, 31},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 33},
  {6, NOTE_OFF, 30},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 35},
//m27
  {6, NOTE_OFF, 31},
  {0, NOTE_OFF, 35},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 33},
  {2, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 47},
//m28
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 14},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 42},
  {2, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 14},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
//m29
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {1, NOTE_ON, 35},
  {1, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 50},
//m30
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 50},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 54},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
//m31
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 42},
//m32
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 19},
  {0, NOTE_OFF, 31},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 48},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 50},
//m33
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 47},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 16},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 16},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
//m34
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 21},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 21},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
//m35
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
//m36
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 48},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 50},
//m37
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 47},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 47},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
//m38
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 25},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 25},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 42},
//m39
  {2, NOTE_OFF, 36},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 19},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 49},
//m40
  {2, NOTE_OFF, 28},
  {0, NOTE_ON, 26},
  {1, NOTE_OFF, 49},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 50},
  {4, NOTE_OFF, 50},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 44},
  {2, NOTE_OFF, 44},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 44},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 47},
//m41
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 45},
  {0, NOTE_ON, 21},
  {1, NOTE_ON, 36},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 21},
  {0, NOTE_OFF, 36},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 45},
  {1, NOTE_OFF, 33},
  {0, NOTE_ON, 31},
  {1, NOTE_OFF, 45},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 36},
  {2, NOTE_ON, 38},
  {1, NOTE_OFF, 29},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 28},
//m42
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 41},
  {2, NOTE_OFF, 41},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 44},
  {0, NOTE_ON, 38},
  {1, NOTE_OFF, 38},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 40},
  {0, NOTE_ON, 42},
//m43
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 44},
  {2, NOTE_OFF, 44},
  {0, NOTE_ON, 21},
  {1, NOTE_ON, 33},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 21},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 17},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 17},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 53},
//m44
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 57},
  {2, NOTE_OFF, 57},
  {0, NOTE_ON, 56},
  {2, NOTE_OFF, 56},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 57},
  {2, NOTE_OFF, 57},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 29},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
//m45
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 53},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 27},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 27},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 45},
//m46
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 44},
  {1, NOTE_OFF, 44},
  {0, NOTE_ON, 21},
  {2, NOTE_ON, 36},
  {0, NOTE_ON, 45},
  {2, NOTE_ON, 48},
  {2, NOTE_OFF, 21},
  {0, NOTE_OFF, 45},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 57},
  {2, NOTE_OFF, 57},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 33},
  {0, NOTE_OFF, 36},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 48},
  {2, NOTE_ON, 35},
  {0, NOTE_ON, 38},
//m47
  {8, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 40},
  {2, NOTE_ON, 48},
  {2, NOTE_OFF, 36},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 33},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 53},
  {2, NOTE_OFF, 53},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 58},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 58},
  {0, NOTE_ON, 57},
//m48
  {2, NOTE_OFF, 57},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 57},
  {2, NOTE_OFF, 29},
  {0, NOTE_OFF, 57},
  {0, NOTE_ON, 60},
  {2, NOTE_OFF, 60},
  {0, NOTE_ON, 59},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 59},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 60},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 60},
  {0, NOTE_ON, 57},
  {2, NOTE_OFF, 57},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 53},
  {1, NOTE_OFF, 40},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 41},
  {1, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 53},
//m49
  {2, NOTE_OFF, 53},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 55},
  {0, NOTE_ON, 53},
  {2, NOTE_OFF, 36},
  {0, NOTE_OFF, 53},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 36},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 46},
//m50
  {2, NOTE_OFF, 46},
  {0, NOTE_ON, 29},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 29},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 41},
  {2, NOTE_OFF, 41},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 40},
  {0, NOTE_ON, 41},
//m51
  {2, NOTE_OFF, 41},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 40},
  {0, NOTE_ON, 36},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 36},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
//m52
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 19},
  {2, NOTE_ON, 35},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 19},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 52},
//m53
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 50},
  {1, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {1, NOTE_ON, 38},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 55},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
//m54
  {2, NOTE_ON, 47},
  {1, NOTE_OFF, 45},
  {0, NOTE_ON, 21},
  {1, NOTE_OFF, 21},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 36},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
//m55
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 40},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 48},
//m56
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 14},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
//m57
  {2, NOTE_OFF, 14},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 31},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 30},
  {0, NOTE_OFF, 47},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 52},
//m58
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 36},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 54},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
//m59
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
  {1, NOTE_ON, 24},
  {1, NOTE_OFF, 28},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 40},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 48},
  {1, NOTE_OFF, 35},
  {0, NOTE_ON, 36},
  {1, NOTE_OFF, 36},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 43},
//m60
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 42},
  {4, NOTE_OFF, 42},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_ON, 47},
//m61
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 53},
  {2, NOTE_OFF, 53},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 52},
  {0, NOTE_ON, 48},
//m62
  {2, NOTE_OFF, 36},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 33},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 40},
  {2, NOTE_OFF, 40},
  {0, NOTE_ON, 43},
//m63
  {2, NOTE_OFF, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 38},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 30},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 33},
  {0, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 30},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
//m64
  {2, NOTE_OFF, 19},
  {0, NOTE_OFF, 30},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {4, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 19},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 52},
//m65
  {2, NOTE_OFF, 48},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 47},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 47},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 16},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 16},
  {0, NOTE_OFF, 28},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
//m66
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 21},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 48},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 21},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 52},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 50},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 43},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
//m67
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 35},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 38},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 38},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 42},
  {2, NOTE_OFF, 42},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 45},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 47},
//m68
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 31},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 31},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 42},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 42},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 52},
//m69
  {2, NOTE_OFF, 48},
  {0, NOTE_OFF, 52},
  {0, NOTE_ON, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 45},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 23},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 23},
  {0, NOTE_OFF, 50},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 54},
  {2, NOTE_OFF, 54},
  {0, NOTE_ON, 28},
  {0, NOTE_ON, 47},
  {0, NOTE_ON, 55},
  {2, NOTE_OFF, 47},
  {0, NOTE_OFF, 55},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 28},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {2, NOTE_OFF, 26},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 45},
//m70
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 47},
  {0, NOTE_ON, 24},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 45},
  {0, NOTE_ON, 50},
  {2, NOTE_OFF, 24},
  {0, NOTE_OFF, 40},
  {0, NOTE_OFF, 50},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 48},
  {2, NOTE_OFF, 40},
  {0, NOTE_OFF, 48},
  {0, NOTE_ON, 25},
  {0, NOTE_ON, 43},
  {0, NOTE_ON, 47},
  {2, NOTE_OFF, 43},
  {0, NOTE_OFF, 47},
  {0, NOTE_ON, 45},
  {2, NOTE_OFF, 25},
  {0, NOTE_OFF, 45},
  {0, NOTE_ON, 40},
  {0, NOTE_ON, 43},
  {4, NOTE_OFF, 40},
  {0, NOTE_OFF, 43},
  {0, NOTE_ON, 26},
  {0, NOTE_ON, 33},
  {0, NOTE_ON, 38},
  {4, NOTE_OFF, 26},
  {0, NOTE_OFF, 33},
  {0, NOTE_OFF, 38},
  {0, NOTE_ON, 43},
//m71
  {4, NOTE_OFF, 43},
  {0, NOTE_ON, 36},
  {0, NOTE_ON, 42},
  {8, NOTE_OFF, 36},
  {0, NOTE_OFF, 42},
  {0, NOTE_ON, 19},
  {0, NOTE_ON, 35},
  {0, NOTE_ON, 38},
  {0, NOTE_ON, 43},
  {12, NOTE_OFF, 19},
  {0, NOTE_OFF, 35},
  {0, NOTE_OFF, 38},
  {0, NOTE_OFF, 43},
   
  {256, NOTE_ON, 0}, //ending pause
  {1, NOTE_OFF, 0},
};

const uint32_t eventCount_song6 = sizeof(sequencerEvents_song6) / sizeof(sequencerEvents_song6[0]);

//*** active song selection ***
const SeqEvent* activeSequencerEvents = sequencerEvents_song0; // default
uint16_t activeEventCount = eventCount_song0;


//*** sequencer functions ***
// apply event: changes seqNotes with note-on or note-off
static inline void applyEvent(const SeqEvent& current_event) {  // reference to the current index of sequencerEvents
  if (current_event.eventNote > 60) return;                     // ignore any out-of-bounds notes
  uint64_t bit = (1ULL << current_event.eventNote);             // translate note value to 64b mask
  if (current_event.eventType == NOTE_ON) seqNotes |= bit;      // NOTE_ON: or-mask a 1 into that bit position
  else seqNotes &= ~bit;                                        // NOTE_OFF: and-mask a 0 into that bit position
}

// reset: called at setup and on song change
void sequencerReset() {
  noInterrupts();
  seqNotes = 0;
  eventIndex = 0;
  if (activeEventCount == 0) {
    waitTicks = 0;
    interrupts();
    return;
  }
  waitTicks = activeSequencerEvents[0].eventTicks;
  interrupts();
}

// tick: called every col cycle x tempo
void sequencerTick() {
  if (activeEventCount == 0) return;  // no active sequencerEvents, nothing happens
  if (waitTicks > 0) {                // ticks to wait between sequencerEvents
    waitTicks--;
    return;
  }
  while (true) {                                            // runs once waitTicks hits zero
    applyEvent(activeSequencerEvents[eventIndex]);          // run the current event
    eventIndex++;                                           // next event
    if (eventIndex >= activeEventCount) eventIndex = 0;     // cycle back to the beginning once activeEventCount is reached
    waitTicks = activeSequencerEvents[eventIndex].eventTicks; // set waitTicks to the eventTicks of the next event
    if (waitTicks != 0) break;                              // eventTicks = 0: go straight to next event (chord), otherwise stop
  }
}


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

  // song select: each branch sets the song, clears held notes, resets transport
  if (command == 0) {               // stop sequencer (temporarily, by playing song0 - no notes)
    activeSequencerEvents = sequencerEvents_song0;
    activeEventCount = eventCount_song0;
    seqNotes = 0;
    sequencerReset();
  }

  else if (command == 1) {          // start & select song 1
    activeSequencerEvents = sequencerEvents_song1;
    activeEventCount = eventCount_song1;
    seqNotes = 0;
    sequencerReset();
  }

  else if (command == 2 ) {         // start & select song 2
    activeSequencerEvents = sequencerEvents_song2;
    activeEventCount = eventCount_song2;
    seqNotes = 0;
    sequencerReset();
  }

  else if (command == 3 ) {         // start & select song 3
    activeSequencerEvents = sequencerEvents_song3;
    activeEventCount = eventCount_song3;
    seqNotes = 0;
    sequencerReset();
  }

  else if (command == 4 ) {         // start & select song 4
    activeSequencerEvents = sequencerEvents_song4;
    activeEventCount = eventCount_song4;
    seqNotes = 0;
    sequencerReset();
  }

  else if (command == 5 ) {         // start & select song 5
    activeSequencerEvents = sequencerEvents_song5;
    activeEventCount = eventCount_song5;
    seqNotes = 0;
    sequencerReset();
  }

  else if (command == 6 ) {         // start & select song 6
    activeSequencerEvents = sequencerEvents_song6;
    activeEventCount = eventCount_song6;
    seqNotes = 0;
    sequencerReset();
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

  // keyscan: octave outputs
  for (uint8_t i = 0; i < 5; i++) {
    pinMode(KEYSCAN_OCT_PINS[i], OUTPUT);
    digitalWrite(KEYSCAN_OCT_PINS[i], LOW);
  }
  writeKeyscanOctave(0);
  keyscanOct = 0;

  // i2c init
  Wire.begin();
  Wire.setClock(400000);          // 400 khz

  // keyscan: configure mcp23017 pins
  mcpWriteReg(MCP_IODIR_A, 0xFF); // all port a inputs
  mcpWriteReg(MCP_IODIR_B, 0xFF); // all port b inputs
  mcpWriteReg(MCP_GPPU_A,  0x00); // internal pull-ups off (external pulldowns)
  mcpWriteReg(MCP_GPPU_B,  0x00);

  /*// serial
  Serial.begin(115200);
  delay(1500); // give serial monitor time to attach
  */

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
