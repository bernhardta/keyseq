# KeySeq Hardware

KeySeq connects to the MT-240's key matrix through two circuits: **column sense**, which tells the Arduino when each column is being scanned, and **row injection**, which drives the rows to emulate held keys.

![Column sense (left) and row injection (right) for one column pair and one row](../media/keyseq_schematics_preview_1.png)

Full schematics: [keyseq_schematics.pdf](keyseq_schematics.pdf) · KiCad source: [kicad/](kicad/) · [BOM](kicad/exports/keyseq_bom.csv) · [ERC report](kicad/exports/keyseq_ERC.rpt)

## Column sense

The MT-240 strobes each column ~5.7 V active-high for ~122 µs. Each column passes through a 10k/10k divider into a 74HC14 Schmitt inverter, which cleans the edge and converts it to 3.3 V active-low.

Two inverters share one Arduino pin through diodes (a wired-AND with a 10k pull-up), so col1 and col6 both land on D3. This puts 11 columns on 6 interrupt pins. A 1k/1nF RC filter removes glitches before the pin, which triggers on the falling edge.

![Raw vs. conditioned col0 strobe](../media/scope_captures/02_raw_and_conditioned_col0_delay_comparison.png)

## Row injection

A real keypress connects a column strobe to a row line. KeySeq reproduces that by switching the MT-240's own supply onto the row.

The Arduino's 3.3 V output drives an NPN, which pulls the base of a PNP high-side switch low, sourcing Casio Vdd (~5.6 V) into the row through 1k. 100k resistors hold both transistors off at power-up, so the instrument sees no keys until the Arduino drives them.

![Arduino row output vs. transistor-switched Casio Vdd](../media/scope_captures/05_row0_arduino_to_transistor_switched_casio_vdd.png)

Together, the two circuits place each injected row pulse inside its column strobe:

![Full scan cycle: column scan with row injection on col1, row0](../media/scope_captures/06_full_cycle_colscan_rowinject_col1_row0.png)

## Other circuits

**Secondary.** An identical column sense and row injection board on the second GIGA and MT-240, sharing I2C and ground with the Primary.

**DX7 keyboard.** A 61-key keyboard repurposed from a Yamaha DX7, scanned as 5 octave selects × 13 sense lines. The Arduino drives the octave selects (3.3 V active-high), and an MCP23017 I/O expander at `0x20` reads the sense lines over 400 kHz I2C.

**Menu.** A rotary encoder with Enter and Clear buttons, and a 3-digit 7-segment display. One shared 4-bit BCD bus feeds three latching CD4511 decoders, each enabled in turn to set its digit.

## Scope captures

[`media/scope_captures/`](../media/scope_captures/) holds the main captures, more in `extras/` (pre-pulse rejection, timing across columns and cycles), and raw CSV and PicoScope data in `raw/`. The C7 chord capture shows three rows injected at once:

![C7 chord on rows 0, 1 and 4, referenced to column 0](../media/scope_captures/16_c7_chord_rows_0_1_4_col0_reference_temp.png)

Arduino pin assignments are in the [firmware README](../firmware/README.md#building-and-flashing).

## Reverse engineering the MT-240

KeySeq depends on knowing the MT-240's circuit. Tracing the board into a full schematic revealed the 11 × 6 key matrix, its ~5.7 V active-high column strobes, and the row inputs, among its other circuit subsystems. These set the requirements for both circuits above.

[Reverse-engineered MT-240 schematic and details](../media/README.md#reverse-engineering-the-mt-240)
