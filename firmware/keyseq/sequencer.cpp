#include <Arduino.h>

#include "sequencer.h"
#include "songs.h"

static uint16_t waitTicks = 0;  // Ticks left before the next event is applied.
static uint32_t eventIndex = 0; // Next event in the active song.
volatile uint64_t seqNotes = 0; // Sequencer produced note mask

// Active song (default song 0, silence).
static const SeqEvent* activeSequencerEvents = sequencerEvents_song0;
static uint32_t activeEventCount = eventCount_song0;

static uint32_t tempo = 255;          // User set, range 0 to 255. A tick lasts (256 - tempo) scan cycles.
static uint32_t colcycle_counter = 0; // Scan cycles since the last tick.

// Called at setup and on song change.
void sequencerReset() {
    noInterrupts();
    seqNotes = 0;
    eventIndex = 0;
    if (activeEventCount == 0) {
        waitTicks = 0;
        interrupts();
        return;
        }

    waitTicks = activeSequencerEvents[0].eventTicks; // Wait before the first event.
    interrupts();
}

// Sets or clears the event's note bit in seqNotes.
static inline void applyEvent(const SeqEvent& current_event) {
    if (current_event.eventNote > 60) return; // Outside C1 ... C6.

    uint64_t bit = (1ULL << current_event.eventNote);

    if (current_event.eventType == NOTE_ON) // Sets for NOTE_ON, clears for NOTE_OFF
        seqNotes |= bit;
    else
        seqNotes &= ~bit;
}

// One tick: counts down the wait, then applies the next event and any 0-wait events after it.
static void sequencerTick() {
    if (activeEventCount == 0) return;

    if (waitTicks > 1) {
        waitTicks--;
        return;
    }

    // Apply the event that is due, and keep going while the next event has 0-wait (chords).
    // A song needs at least one non-zero eventTicks.
    while (true) {
        applyEvent(activeSequencerEvents[eventIndex]);
        eventIndex++;

        if (eventIndex >= activeEventCount)
            eventIndex = 0; // End of song, loop back to the start.

        waitTicks = activeSequencerEvents[eventIndex].eventTicks;

        if (waitTicks != 0)
            break;
    }
}

// Tempo divider: one tick every (256 - tempo) scan cycles.
void sequencerClockStep() {
    colcycle_counter++;

    if (colcycle_counter >= (256 - tempo)) {
        colcycle_counter = 0;
        sequencerTick();
    }
}

void sequencerSetTempo(uint32_t newTempo) {
    tempo = newTempo;
}

// Points the active song at the chosen event list, then restarts from its first event.
// Unknown song numbers are ignored.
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