//*** keyseq primary ***

#include <Arduino.h>
#include <Wire.h> // arduino i2c library, used for the mcp23017 and the secondary arduino

#include "keyboard.h"
#include "sequencer.h"
#include "menu.h"
#include "link.h"
#include "output.h"
#include "scan.h"
#include "commands.h"

uint32_t colcycle_counter = 0;            // increments every col cycle

// note: order matters here (rows off before sequencer reset, i2c before mcp config)
void setup() {
  scanSetup();
  sequencerReset();
  Wire.begin(); // i2c init
  Wire.setClock(400000); // 400 khz
  keyboardSetup();
  menuSetup();
}

void loop() {
  if (scanStartPending()){ 
    return; 
  }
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

    outputUpdate();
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
