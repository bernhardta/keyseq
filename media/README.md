# CryptWarbler

KeySeq is one module in the CryptWarbler project, a music-performance and reverse-engineering project based on extensively modifying a Casio MT-240 synthesizer.

![CryptWarbler: the modified Casio MT-240](cryptwarbler_image.JPG)

Since its inception in 2019, CryptWarbler has performed live in over 150 shows across the Northeast. CryptWarbler has been featured in a Momo Grant stop-motion short film, presented at the International Computer Music Conference (ICMC) and at the Microsoft Technology Center, and has opened for the artist Jan Jelinek at the Boston Waterworks Museum.

More info: [cryptwarbler.net/music.html](https://cryptwarbler.net/music.html)

## KeySeq in performance

The following clip uses KeySeq to synchronize keypresses across two Casio MT-240 units, producing quadraphonic output (Washington St. Arts Center, Somerville MA, 2026).

[![KeySeq synchronizing two MT-240s (YouTube)](https://img.youtube.com/vi/Gh0B4ctIxhU/maxresdefault.jpg)](https://www.youtube.com/watch?v=Gh0B4ctIxhU&t=682s)

## KeySeq and the other modules

KeySeq is CryptWarbler's main input module for key presses. It sequences and synchronizes notes beyond what human hands can play, and those notes drive the MT-240's internal sound engine. It complements CryptWarbler's synthesis modules, such as the Timbre Wavetable Controller (shown below), which exploits sections of the Casio ROM that contain wave data.

More info: [cryptwarbler.net/build.html](https://cryptwarbler.net/build.html)

![Timbre Wavetable Controller](cryptwarbler_spiral_image.JPG)

## Reverse engineering the MT-240

Much of CryptWarbler was made possible by reverse-engineering the MT-240's full schematic (below) from the board. A regulator powers the chips, with a voltage detector holding the CPU in reset at low voltage. A crystal clocks the CPU, and an LC oscillator sets the base pitch. The CPU scans the key and button matrices, then runs ROM programs over an 18-bit address and 16-bit data bus to compute samples, which a DAC and amplifier turn into sound. It also handles MIDI (through an optocoupler), the LEDs, and a short RAM sequence recorder.

Each CryptWarbler module exploits one of these subsystems. KeySeq drives the key matrix, which also has unwired inputs the CPU still responds to: an extra upper octave, 10 more Tone presets, and a sustain feature. Cross-connecting the ROM's address and data lines makes the CPU run its programs in unintended ways, the heart of CryptWarbler's sound.

![Reverse-engineered schematic of the Casio MT-240: NEC CPU, Hitachi ROM, OKI RAM, Sanyo DAC, LA4127 power amplifier, key matrix, and MIDI in/out](reverseengineered_schematic.png)

[Schematic as PDF](source_files/casio_mt240_schematic.pdf)

## Source files

| File | Contents |
| --- | --- |
| [`cryptwarbler_image.JPG`](cryptwarbler_image.JPG) | CryptWarbler, the modified Casio MT-240 |
| [`cryptwarbler_spiral_image.JPG`](cryptwarbler_spiral_image.JPG) | Timbre Wavetable Controller |
| [`circuit_image.JPG`](circuit_image.JPG) | KeySeq circuit |
| [`overview_diagram.png`](overview_diagram.png) | KeySeq overview diagram |
| [`source_files/keyseq_overview.pdf`](source_files/keyseq_overview.pdf) | KeySeq overview diagram, PDF |
| [`../firmware/architecture_diagram.png`](../firmware/architecture_diagram.png) | KeySeq firmware architecture diagram |
| [`source_files/keyseq_architecture_diagram.pdf`](source_files/keyseq_architecture_diagram.pdf) | KeySeq architecture diagram, PDF |
| [`timing_diagram.png`](timing_diagram.png) | KeySeq scan timing diagram |
| [`source_files/scan_timing.json5`](source_files/scan_timing.json5) | Source for the [scan timing diagram](../firmware/README.md#scan-timing) |
| [`reverseengineered_schematic.png`](reverseengineered_schematic.png) | Reverse-engineered MT-240 schematic, image |
| [`source_files/casio_mt240_schematic.pdf`](source_files/casio_mt240_schematic.pdf) | Reverse-engineered MT-240 schematic, PDF |
| [`source_files/casio_mt240_schematic.kicad_sch`](source_files/casio_mt240_schematic.kicad_sch) | Reverse-engineered MT-240 schematic, KiCad source |
| [`scope_captures/`](scope_captures/) | Oscilloscope captures: main captures, `extras/`, and `raw/` (CSV and PicoScope `.psdata`) |

## Licensing

Photos and videos in this folder are © 2026 Alex Bernhardt, all rights reserved. Diagrams and schematic files are released under the [MIT License](../LICENSE), like the rest of the repository.
