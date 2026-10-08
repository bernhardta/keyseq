#include <Arduino.h>

#include "link.h"
#include "scan.h"
#include "output.h"

void setup() {
  linkSetup();
  scanSetup();
}

void loop() {   
  if (scanStartPending()){
    return;
  }
  if (scanEndPending()) {
    if (!scanFinishCycle()) {
      return;
    }
  }
outputUpdate();
}