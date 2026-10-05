#pragma once
#include <Arduino.h>

void menuSetup();
void menuService();

extern uint16_t menuSelection;
extern volatile bool menuSelectionFlag;