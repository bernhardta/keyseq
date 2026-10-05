#pragma once
#include <Arduino.h>

//*** sequencer: types ***
enum onOff : uint8_t {
    NOTE_OFF = 0,
    NOTE_ON = 1
};

struct SeqEvent {
    uint16_t eventTicks;
    onOff    eventType;
    uint8_t  eventNote;
};

//*** sequencer: interface ***
void sequencerReset();
void sequencerTick();
void sequencerSelectSong(uint8_t song);

// Current note mask produced by sequencer
extern volatile uint64_t seqNotes;