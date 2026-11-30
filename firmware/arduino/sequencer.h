// Sequencer: plays the selected song into seqNotes, clocked by the MT-240 scan cycle.
// A song is a list of note events (see songs.h).

#pragma once
#include <Arduino.h>

enum SeqEventType : uint8_t {
    NOTE_OFF  = 0,
    NOTE_ON   = 1,
    LOOP_SONG = 2  // Jumps back to the first event of the song. Ignored when song loop is disabled (command 210).
};

// One event in a song.
struct SeqEvent {
    uint16_t     eventTicks; // Ticks to wait before this event. 0 = together with the previous event (musical chord).
    SeqEventType eventType;  // Note-On, Note-Off, or Song-Loop.
    uint8_t      eventNote;  // Note index, 0 = C1 ... 60 = C6. Higher values are ignored. Unused by LOOP_SONG.
};

void sequencerReset();                  // Clears seqNotes and goes to the start of the selected song.
void sequencerSelectSong(uint8_t song); // Selects a song.
void sequencerClockStep();              // Called once per scan cycle from loop(). Every (256 - tempo) cycles, advances the song one tick.
void sequencerSetTempo(uint32_t tempo); // Tempo 0 to 255, higher is faster.
void sequencerSetSongLoop(bool enabled); // Enables (default) or disables LOOP_SONG events.

// Note mask currently held by the sequencer (bit 0 = C1 ... bit 60 = C6). Written by Sequencer, read by Output.
extern volatile uint64_t seqNotes;
