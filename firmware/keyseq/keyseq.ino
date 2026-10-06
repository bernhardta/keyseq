//*** keyseq primary ***

//*** libraries ***
#include <Arduino.h>
#include "mbed.h"
#include <Wire.h> // arduino i2c library, used for the mcp23017 and the secondary arduino
#include "stm32h7xx_hal_gpio.h"
#include <debounce.h>   

#include "keyboard.h"
#include "sequencer.h"
#include "menu.h"
#include "link.h"
#include "routing.h"
#include "relay.h"
#include "renderer.h"
#include "scan.h"
#include "commands.h"

//*** forward declarations ***
void keyscanStep();

volatile uint32_t colcycle_counter = 0;            // increments every col cycle

#include "songs.h" //songs library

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

//*** active song selection ***
const SeqEvent* activeSequencerEvents = sequencerEvents_song0; // default
uint16_t activeEventCount = eventCount_song0;

// note: order matters here (rows off before sequencer reset, i2c before mcp config)
void setup() {
  scanSetup();
  sequencerReset();
  relaySetup();
  Wire.begin(); // i2c init
  Wire.setClock(400000); // 400 khz
  keyboardSetup();
  menuSetup();
}

void loop() {

  if (scanStartPending()){
    return;
  }
  // end of scan
  if (scanEndPending()){
    if (!scanFinishCycle()){
      return;
    }

    // sequencer: tick every tempo division
    colcycle_counter++;
    if (colcycle_counter >= (255 - commandGetTempo())) {
      colcycle_counter = 0;
      sequencerTick();
    }

    // merge sequencer + keyboard notes
    uint64_t snapshot_seqNotes;
    uint64_t snapshot_keyNotes;
    
    noInterrupts();
      snapshot_seqNotes = seqNotes;
      snapshot_keyNotes = keyNotes;
    interrupts();

    uint64_t currentNotes = snapshot_seqNotes | snapshot_keyNotes;

    uint64_t notesA;
    uint64_t notesB;

    routingApply(currentNotes, notesA, notesB);

    renderNotesToFrame(notesA, scanBuildFrame()); // renderer: fills buildFrame[0..10] with new notes
    scanCommitFrame();

    // queue casio b's note mask for later i2c transmission
    secondaryLinkQueueNotes(notesB);

    return;
  }

  // idle-time services, only when colcycle is not running
  if (!active_colcycleFlag) {
    keyscanStep();
    menuService();
    commandService();
    secondaryLink();
  }
}
