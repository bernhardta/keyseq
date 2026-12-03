# KeySeq

KeySeq plays a Casio MT-240 synthesizer by injecting keypresses straight into its keyboard matrix. To the instrument, they are indistinguishable from real keys.

<video src="media/keyseq_demo.mp4" controls width="100%">
  <a href="media/keyseq_demo.mp4">KeySeq demo video</a>
</video>

## Why not MIDI?

MIDI notes pass through the instrument's firmware, which adds latency and jitter. KeySeq bypasses the firmware entirely:

- **No translation layer.** Notes arrive as electrical keypresses, not messages to be parsed.
- **Locked to the instrument's clock.** Notes land in step with the MT-240's own key scan, frame by frame, and the sequencer is clocked by that scan rather than a separate timer.
- **Beyond human hands.** Programmed sequences play patterns, speeds, and chords no performer could.
- **Multi-instrument sync.** Two linked KeySeq systems drive two MT-240s within one scan cycle of each other.

## How it was built

![KeySeq overview diagram](media/overview_diagram.png)

**Hardware.** A sense circuit turns the MT-240's column strobes into clean interrupts on an Arduino GIGA R1. An injection circuit drives the row lines with the same pulse shape a real keypress returns. [Details](hardware/README.md)

![Primary schematic: column sense (left), Arduino GIGA, row injection (right)](media/keyseq_schematics_preview_3.png)

**Firmware.** A state machine follows the scan cycle in real time: columns arrive ~122 µs apart, a spurious pre-pulse is rejected within 20 µs, and each column's six rows are set in one register write. Frames are double-buffered so the instrument never sees a half-rendered chord, and slow work (I2C, keyboard, menu) runs only between scan cycles. [Details](firmware/README.md#architecture)

**Inputs.** Notes come from a separately scanned keyboard played live, or from a built-in sequencer, merged and routed to either or both instruments.

**Verification.** Every timing stage was validated on an oscilloscope. Below, KeySeq holds a C7 chord: rows 0, 1, and 4 injected against the column 0 strobe.

![C7 chord on rows 0, 1 and 4, referenced to column 0](media/scope_captures/16_c7_chord_rows_0_1_4_col0_reference_temp.png)

## CryptWarbler

KeySeq is one module of CryptWarbler, a music-performance and hardware-hacking project built on a heavily modified, fully reverse-engineered Casio MT-240. Since 2019 it has played 150+ live shows and been presented at the International Computer Music Conference (ICMC).

![CryptWarbler: the modified Casio MT-240](media/cryptwarbler_image.JPG)

The MT-240 was fully reverse-engineered to make KeySeq and the other modules possible: [schematic and details](media/README.md#reverse-engineering-the-mt-240).

More: [media/README.md](media/README.md) · [cryptwarbler.net](https://cryptwarbler.net/music.html)

[![CryptWarbler performance using KeySeq (YouTube)](https://img.youtube.com/vi/Gh0B4ctIxhU/maxresdefault.jpg)](https://www.youtube.com/watch?v=Gh0B4ctIxhU&t=682s)

## License

Firmware, hardware design files, and documentation are released under the [MIT License](LICENSE). Photos and videos in `media/` are © 2026 Alex Bernhardt, all rights reserved.
