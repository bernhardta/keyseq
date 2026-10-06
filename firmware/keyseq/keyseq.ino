//*** keyseq primary ***

#include <Arduino.h>
#include <Wire.h> // i2c, used for the mcp23017 and the secondary arduino

#include "keyboard.h"
#include "sequencer.h"
#include "menu.h"
#include "link.h"
#include "output.h"
#include "scan.h"
#include "commands.h"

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
    sequencerClockStep();
    outputUpdate();
    return;
  }

  // idle-time services, only when colcycle is not running
  if (!scanIsActive()) {
    keyscanStep();
    menuService();
    commandService();
    secondaryLink();
  }
}