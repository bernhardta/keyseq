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
static bool songLoopEnabled = true;   // When false, LOOP_SONG events are skipped and the song plays to its end.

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

// Sets the event's note bit in seqNotes for NOTE_ON, clears it for NOTE_OFF. Other event types are ignored.
static inline void applyEvent(const SeqEvent& current_event) {
    if (current_event.eventNote > 60) return; // Outside C1 ... C6.

    uint64_t bit = (1ULL << current_event.eventNote);

    if (current_event.eventType == NOTE_ON)
        seqNotes |= bit;
    else if (current_event.eventType == NOTE_OFF)
        seqNotes &= ~bit;
}

// One tick: counts down the wait, then applies the next event and any 0-wait events after it.
// When the last event has been applied the song ends and stays stopped until it is reset or reselected.
static void sequencerTick() {
    if (eventIndex >= activeEventCount) return; // Empty song, or song has ended.

    if (waitTicks > 1) {
        waitTicks--;
        return;
    }

    // Apply the event that is due, and keep going while the next event has 0-wait (chords).
    // A looping song needs at least one non-zero eventTicks, or a LOOP_SONG with 0-wait would loop forever.
    while (true) {
        const SeqEvent& current_event = activeSequencerEvents[eventIndex];

        if (current_event.eventType == LOOP_SONG && songLoopEnabled) {
            eventIndex = 0; // Start over at the first event. Held notes are kept.
        } else {
            applyEvent(current_event);
            eventIndex++;
        }

        if (eventIndex >= activeEventCount) {
            waitTicks = 0;
            return; // End of song, stop here.
        }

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

// Takes effect at the next LOOP_SONG event, the current position is kept.
void sequencerSetSongLoop(bool enabled) {
    songLoopEnabled = enabled;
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

        case 7:
            activeSequencerEvents = sequencerEvents_song7;
            activeEventCount = eventCount_song7;
            break;

        case 8:
            activeSequencerEvents = sequencerEvents_song8;
            activeEventCount = eventCount_song8;
            break;

        case 9:
            activeSequencerEvents = sequencerEvents_song9;
            activeEventCount = eventCount_song9;
            break;

        case 10:
            activeSequencerEvents = sequencerEvents_song10;
            activeEventCount = eventCount_song10;
            break;

        case 11:
            activeSequencerEvents = sequencerEvents_song11;
            activeEventCount = eventCount_song11;
            break;

        case 12:
            activeSequencerEvents = sequencerEvents_song12;
            activeEventCount = eventCount_song12;
            break;

        case 13:
            activeSequencerEvents = sequencerEvents_song13;
            activeEventCount = eventCount_song13;
            break;

        default:
            return;
    }

    sequencerReset();
}