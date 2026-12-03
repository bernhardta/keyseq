# Sequencer Event Format

Sequencer events currently use:

```cpp
{eventTicks, eventType, eventNote}
```

Example:

```cpp
{0, NOTE_ON, 1},
{1, NOTE_OFF, 1},
```

## Fields

### `eventTicks`

Number of sequencer ticks to wait before applying the event.

### `eventType`

One of:

- `NOTE_ON`: sets the note.
- `NOTE_OFF`: clears the note.
- `LOOP_SONG`: jumps back to the first event of the song. `eventNote` is ignored (use `0`). Held notes are kept.
  When song loop is disabled (menu command `210`), it is skipped and the song plays on to its end.
  Command `211` re-enables it (default).

When the last event of a song has been applied, the song stops. It does not loop unless it ends with a `LOOP_SONG` event:

```cpp
{16, NOTE_OFF, 1},
{16, LOOP_SONG, 0},
```

### `eventNote`

KeySeq note index:

- `0` = C1
- `1` = C#1
- ...
- `60` = C6