// Output: takes each new note mask from Link and renders the secondary MT-240's frame for Scan.

#pragma once
#include <Arduino.h>

void outputUpdate(); // Called from loop() outside the scan cycle. Does nothing until a new note mask arrives.
