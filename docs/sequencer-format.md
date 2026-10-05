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

Either:

- `NOTE_ON`
- `NOTE_OFF`

### `eventNote`

KeySeq note index:

- `0` = C1
- `1` = C#1
- ...
- `60` = C6