#include "sequencer.h"
#include "songs.h"

static uint16_t waitTicks = 0;
static uint32_t eventIndex = 0;
volatile uint64_t seqNotes = 0;

// active song (default song0) 
static const SeqEvent* activeSequencerEvents = sequencerEvents_song0;
static uint32_t activeEventCount = eventCount_song0;

static uint32_t tempo = 255; // user set, range 0 to 255. (255 - tempo) ranges from 255 to 0
static uint32_t colcycle_counter = 0; // increments every col cycle

// apply event: changes seqNotes with note-on or note-off
static inline void applyEvent(const SeqEvent& current_event) {
    if (current_event.eventNote > 60) return;

    uint64_t bit = (1ULL << current_event.eventNote);

    if (current_event.eventType == NOTE_ON)
        seqNotes |= bit;
    else
        seqNotes &= ~bit;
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
static void sequencerTick() {
    if (activeEventCount == 0) return;

    if (waitTicks > 0) {
        waitTicks--;
        return;
    }

    while (true) {
        applyEvent(activeSequencerEvents[eventIndex]);

        eventIndex++;

        if (eventIndex >= activeEventCount)
            eventIndex = 0;

        waitTicks = activeSequencerEvents[eventIndex].eventTicks;

        if (waitTicks != 0)
            break;
    }
}

void sequencerClockStep() {
    colcycle_counter++;

    if (colcycle_counter >= (255 - tempo)) {
        colcycle_counter = 0;
        sequencerTick();
    }
}

void sequencerSetTempo(uint32_t newTempo) {
    tempo = newTempo;
}

// select active song
void sequencerSelectSong(uint8_t song) {
    switch (song) {

        case 0:
            activeSequencerEvents = sequencerEvents_song0;
            activeEventCount = eventCount_song0;
            break;

        case 1:
            activeSequencerEvents = sequencerEvents_song1;
            activeEventCount = eventCount_song1;
            break;

        case 2:
            activeSequencerEvents = sequencerEvents_song2;
            activeEventCount = eventCount_song2;
            break;

        case 3:
            activeSequencerEvents = sequencerEvents_song3;
            activeEventCount = eventCount_song3;
            break;

        case 4:
            activeSequencerEvents = sequencerEvents_song4;
            activeEventCount = eventCount_song4;
            break;

        case 5:
            activeSequencerEvents = sequencerEvents_song5;
            activeEventCount = eventCount_song5;
            break;

        case 6:
            activeSequencerEvents = sequencerEvents_song6;
            activeEventCount = eventCount_song6;
            break;

        default:
            return;
    }

    sequencerReset();
}