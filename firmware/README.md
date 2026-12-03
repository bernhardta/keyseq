# KeySeq Firmware

Two Arduino GIGA R1 boards. The **Primary** follows one MT-240's key scan, renders and routes notes, and performs off-cycle services. The **Secondary** follows a second MT-240 and plays notes received by the Primary over I2C.

```
keyseq/
├── keyseq.ino               Primary: setup() and main loop
├── scan.cpp/.h              Scan follower, column ISRs, row outputs, frame buffers
├── output.cpp/.h            Merges note masks, renders the next frame
├── routing.cpp/.h           Chooses which MT-240(s) get the notes
├── keyboard.cpp/.h          Live keyboard scanner (MCP23017 over I2C)
├── sequencer.cpp/.h         Song player, clocked by the scan cycle
├── songs.h                  Song event lists
├── menu.cpp/.h              Encoder, buttons, 7-segment display
├── commands.cpp/.h          Decodes menu commands
├── link.cpp/.h              Sends the Secondary's note mask over I2C
├── relay.cpp/.h             Relay outputs (drone switch), currently disabled
├── sequencer_format.md      Song event format
└── keyseq-secondary/        Secondary: same scan follower, receives masks over I2C
```

## Architecture

![KeySeq firmware architecture](architecture_diagram.png)

[Architecture diagram (PDF)](../media/source_files/keyseq_architecture_diagram.pdf)

Notes travel as 64-bit **note masks** (bit 0 = C1, bit 60 = C6). Once per scan cycle, Output ORs the keyboard and sequencer masks, and Routing sends the result to the Primary, the Secondary, both, or neither.

Each mask is rendered into a **frame**: 11 bytes, one per matrix column, bits 0–5 as rows. Note `i` lands on column `i / 6`, row `i % 6`.

### Scan timing

![KeySeq scan cycle timing](../media/timing_diagram.png)

The MT-240 strobes 11 columns ~122 µs apart. Six interrupt pins cover them: col0 alone, and pins 1–5 shared by colN and colN+5, distinguished by a column counter.

1. **Start (col0).** The MT-240 emits a short pre-pulse on col0 outside the scan. A 20 µs one-shot rechecks col0: if it's high again, the cycle is rejected; if still low, `frame[0]` is driven.
2. **col1–col10.** Each ISR writes its column's rows in one `BSRR` write, so all six rows (GPIO port K) switch at once.
3. **End.** Rows are held 130 µs after col10, released, then the sequencer steps and the next frame renders.

Keyboard scanning, the menu, and I2C run only between cycles, so they never delay a row output. Frames are **double-buffered** and swapped once per cycle with interrupts off, so the MT-240 never sees a half-rendered frame.

The **Secondary** runs the same scan follower and receives an 8-byte mask (LSB first) at I2C `0x12`, one per cycle, keeping both MT-240s within one scan cycle of each other.

## Using KeySeq

Commands are three digits: turn the encoder, press **Enter** per digit; the third Enter runs it. **Clear** resets.

| Command | Action |
|---|---|
| `000`–`011` | Select song 0–11 (0 = stop) |
| `100`–`199` | Tempo, slowest to fastest (default `199`) |
| `200`–`203` | Routing: none / Primary / Secondary / both (default) |
| `210` / `211` | Song loop off / on (default) |

The sequencer ticks every scan cycle at tempo `199` and every 100 scan cycles at tempo `100`.

**Adding a song:** add `sequencerEvents_songN[]` and `eventCount_songN` to [songs.h](keyseq/songs.h), then a `case N:` in `sequencerSelectSong()` in [sequencer.cpp](keyseq/sequencer.cpp). Events are `{eventTicks, eventType, eventNote}`; `eventTicks = 0` fires with the previous event (chords). See [sequencer_format.md](keyseq/sequencer_format.md).

## Building and flashing

Requires Arduino IDE 2.x (or `arduino-cli`), the **Arduino Mbed OS GIGA Boards** package (the code uses STM32H747 registers directly, so GIGA only), and the **Debounce** library (Primary only).

Upload `keyseq/keyseq.ino` to the Primary and `keyseq/keyseq-secondary/keyseq-secondary.ino` to the Secondary, both as **Arduino GIGA R1 WiFi**. The Primary is I2C controller; the keyboard's MCP23017 sits at `0x20`. Wiring: [hardware/README.md](../hardware/README.md).

| Function (Primary) | Pins |
|---|---|
| Column sense (col0, col1/6 … col5/10) | D2–D7 |
| Row outputs (row0–row5, port K) | D48, D52, D30, D32, D34, D36 |
| Keyboard octave select | D9–D13 |
| 7-segment BCD (A–D) / digit latches | D23, D25, D27, D29 / D31, D33, D35 |
| Encoder A / B | D39 / D37 |
| Enter / Clear | D41 / D43 |
| Relay (disabled) | D24 |

The Secondary uses the same column and row pins.
