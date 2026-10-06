#pragma once
#include <Arduino.h>

enum onOff : uint8_t {
    NOTE_OFF = 0,
    NOTE_ON = 1
};

struct SeqEvent {
    uint16_t eventTicks;
    onOff    eventType;
    uint8_t  eventNote;
};

void sequencerReset();
void sequencerSelectSong(uint8_t song);
void sequencerClockStep();
void sequencerSetTempo(uint32_t tempo);

// Current note mask produced by sequencer
extern volatile uint64_t seqNotes;