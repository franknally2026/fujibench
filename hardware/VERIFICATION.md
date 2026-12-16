# Schematic and board verification

How far each board's schematic and net list have been checked, and against what. One row per
manufacturer's sheet where the manufacturer divided the drawing into sheets, otherwise one row
per functional block.

Audit date: 2026-12-11, at commit `3d5e76a`. The bench tests (`tests/smoke.sh`, `tests/units.sh`,
`tests/cart_board.py`) were not run for this audit; where a row relies on them, it says so.

## States

| State | Meaning |
| --- | --- |
| `not drawn` | We have no file of our own for this sheet or block. |
| `drawn, unchecked` | A file exists. No complete check of it is recorded. Partial checks are listed in the "checks" column. |
| `checked against the manufacturer's sheet` | Every part and every net has been compared with the manufacturer's drawing by a named, repeatable method. |
| `checked against the running net list` | The simulator runs real software on exactly these nets: the table it is compiled with is generated from this file, and the parts in the block are modeled at pin level. |
| `checked against an independent redraw` | Every part and net has been compared by machine with a redraw made by someone else, which is named. |
| `built and tested` | A real board made from this file works. |
| `unknown` | The evidence found does not settle it. The row says what would. |

A row carries the highest state the evidence supports. A copy of someone else's file does not
count as checked against that file.

Only two boards have a schematic file of ours: the Atari 800 motherboard and the cartridge. Every
other board is a board file only; its "schematic" is the net list in the board file.

## Atari 800

Manufacturer's drawings: 400/800 PAL Field Service Manual (`docs/manuals/atari800/field-service-manual-pal.pdf`,
235 pages). The NTSC manual (`field-service-manual.pdf`, 129 pages) carries the same motherboard
drawing as Figures 4-8a and 4-8b (PDF pages 64 and 65, printed 4-28 and 4-29), a coarser but clean
scan on which the pin numbers that are blobs on the PAL scan are legible.

The 800 on the bench does not run from `hardware/atari800/`. It runs from the tables written by
`tools/gen_atari800_board.py` (seven boards as zones of one table, with invented placement and
copper). That net list is separate from the schematic file below and differs from it; see "Known
defects".

| Sheet | Our file | Drawn from | Checks passed so far | State |
| --- | --- | --- | --- | --- |
| Motherboard, Figure 2-6 page 1 (PDF page 54) | `atari800/atari800.kicad_sch`, `atari800/atari800.kicad_pcb`, from `atari800/circuit.json` | PAL manual Figures 2-5 and 2-6 and the parts list, read in four regions; read a second time from the NTSC manual's Figure 4-8a | Second reading, written as a net list of its own, compared with `circuit.json` by script (connectivity, net names ignored): 1037 pins, all agree after the changes it led to (J106 connected, J102 V joined to Y5) except the order of C105-C112 inside their range (all .001 to ground). Each disputed pin was also looked up on Jerzy Sobola's redraw of the 800 motherboard (2002). Generated schematic exported and compared with `circuit.json` by `tools/make_atari800_kicad.py check`: 0 nets different. All 1061 pad nets of the board file equal `circuit.json`. J101 compared with the CPU board schematic: 56 of 56 pins agree. RAM slots compared with the 16K RAM board schematic: 35 pins agree, 0 disagree. J107 compared with the personality board schematic. 257 parts, 258 nets. | `checked against the manufacturer's sheet` (second reading from the NTSC copy, with Sobola's redraw on the disputed pins; the items still open are listed in `atari800/NOTES.md` under "Known unknowns") |
| Motherboard, Figure 2-6 page 2 (PDF page 55) | same files | same; second reading from the NTSC manual's Figure 4-8b | Same script comparison and generator checks: all pins agree. PAL and NTSC drawings compared: they differ only in C166-C168 (PAL drawing only). | `checked against the manufacturer's sheet` (as page 1) |
| Power supply board, Figure 2-8 | none | - | - | `not drawn` |
| Personality (ROM) board, Figure 2-10 (PDF page 59) | none | - | Used only as a cross-check of J107. | `not drawn` |
| CPU board, Figure 2-12 (PDF page 61) | none | - | Used only as a cross-check of J101. | `not drawn` |
| 8K RAM board, Figure 2-14 (PDF page 63) | none | - | - | `not drawn` |
| 16K RAM board, Figure 2-16 (PDF page 65) | none | - | Used only as a cross-check of J102-J104. | `not drawn` |

The simulator's own net list for these seven boards (`tools/gen_atari800_board.py`,
`src/atari800_board_data.c`) is what boots software on the 800 bench. It is not a schematic file,
and its motherboard has 66 parts against Atari's 257.

## Atari 800XL (C061852)

Manufacturer's drawing: C061852 Rev D, one sheet (`docs/manuals/atari800xl/schematic.jpg`,
6485 x 5094 pixels at 300 dpi). The Field Service Manual Rev 2 (44 pages) says on PDF page 35 that
the schematic and silkscreen were attached to its cover; no schematic page was found in it.

Schematic file: `atari800xl/atari800xl.kicad_sch` and eight function sheets (`atari800xl_cpu`, `_ram`,
`_rom`, `_video`, `_io`, `_kbd`, `_power`, `_con`), drawn by `tools/make_atari800xl_schematic.py` from the
board file and the hand-written layout `tools/atari800xl_schematic_layout.py`. Renders in our own colors:
`docs/media/atari800xl-schematic/` (`tools/render_atari800xl_schematic.py`). The sheets are drawn as
labeled blocks: every pin carries its net name, parts are grouped by function, supply and pull-up
parts share drawn rails; signal wires between chips are not drawn.

| Check of the schematic file | Method | Result (2026-12-11) | State |
| --- | --- | --- | --- |
| Against the board file | `python3 tools/compare_netlists.py`: exports the schematic's netlist and compares every part, value, pad and net, names included | 319 parts, 1373 pads, 344 nets: identical, 0 differences | `checked against the running net list` (the schematic equals the board file the simulator's table is generated from; bench tests not run for this check) |
| Electrical rule check | `kicad-cli sch erc --severity-all` | 51 `isolated_pin_label` (the board's 51 one-pad nets), 5 `pin_not_driven` (U19.5 spare gate; U28.1, U28.7, U28.4; U20.9: inputs that are one-pad nets on the board), 426 `lib_symbol_issues` and 339 `footprint_link_issues` (this machine has no library table for the command-line tool; the board's footprint names have no library). No shorts, no unconnected pins, no dangling wires or labels | accepted as listed |
| Against an independent redraw (Bit Preserve `Atari/800XL`, old-format schematic, 17 files) | `tools/read_legacy_sch.py` (our own reader of the old format) then `tools/compare_netlists.py --independent nets.json --map tools/atari800xl_independent_refs.json`: parts matched by designator, nets by the pins they join, two-pin parts turned to agree | 1288 pins compared; 443 pins in 101 groups keep different company. Parts only ours: 15. Parts only theirs: 19 (17 of them PAL-only, sheet note 7). Each group was then read against Atari's sheet once, by one reader: 11 causes are the redraw's mistakes, 2 are PAL-only variation, 5 cannot be settled from the sheet, 20 are places where Atari's sheet disagrees with our board (below) | `checked against an independent redraw` for the logic blocks; the 20 items below are open |

Where Atari's sheet C061852 Rev D disagrees with our board file (found by the comparison above; one
reading of the sheet, two of them looked at a second time; none changed in the board):

- Supply rail of single parts. Sheet `+5A`, board `+5B`: R12, R15, R19, R20, J4 pin 13, R80. Sheet `+5B`,
  board `+5A`: U26 pin 16, R32, R33. (R19 and R20 were looked at twice.) The sheet prints only "+5" at
  U27 pin 16/C32 and U18 pin 14/C43. `+5A` and `+5B` are the same 5 V supply behind L1 and L2.
- R93 (4.7K pull-up): the sheet puts it on the J1 pin 13 side of R118, the board on the PIA CB1 side
  (looked at twice).
- L24: the sheet puts it between logic ground and a separate return node for C98 minus, J5 pin 8 and
  J6 pin 8; the board has both ends on `GND`. C102 pin 2 and J7 pin 2 go to the chassis symbol on the
  sheet and to `GND` on the board.
- J9 pins 33, 37, 39, 47: separate reserved stubs on the sheet, one net `RESERVED` on the board. J9 pin
  48 is on the sheet and has no pad on the board.
- Designators only (the connections agree): U24 and U25 are exchanged; C64/C65 exchanged; C71/C72 exchanged.
- The channel-select switch on J3 pin 4 (sheet note 5) is not on the board.

The redraw's own mistakes, by the sheet: GTIA pins 23/24 (LUM2/LUM3) exchanged; J7 pins 5/6 exchanged;
RN3/RN4 first sections exchanged; R98-R105, R80, C81, L12, L13 missing; an isolated keyboard supply
net; C104 and C110 drawn where the sheet reads C109 and C112. Not settled by the sheet: the values of
R134-R136 (redraw: 370), R137 (470 or 430) and RN1-RN4 (redraw: 470).

The board file is the master copy. `src/atari800xl_board_data.c`, which the simulator is compiled
with, is byte-for-byte what `tools/gen_board_from_kicad.py` writes from the board file today
(319 parts, 1373 pads, 335 nets, 9616 track segments, 385 vias).

| Block | Our file | Drawn from | Checks passed so far | State |
| --- | --- | --- | --- | --- |
| CPU, clock and reset (U8, U18, Q8/Q9/Y1, R39/C49, U19) | `atari800xl/atari800xl.kicad_pcb` | Copper, pads and vias from the Gerbers of the 800XL PCB remake v1.1 by marekl123; net names from C061852 read in two halves, one reading each; corrections listed in `data/atari800xl_fixes.json` | Schematic names compared with the remake's copper connectivity when the net list was made (outside this repository; result not recorded here). Simulator table generated from this file. `tests/smoke.sh` boots this machine to BASIC and from a real DOS disk. | `checked against the running net list` (tests not run for this audit) |
| Memory, MMU and ROMs (U3, U4, U5, U9-U16, U26-U30) | same | same | same | `checked against the running net list` (tests not run for this audit) |
| Video logic (ANTIC, GTIA, U20) | same | same | same | `checked against the running net list` (tests not run for this audit) |
| Sound and I/O logic (POKEY, PIA, keyboard multiplexers, SIO, controller jacks) | same | same | same, plus the 810 disk boot over SIO | `checked against the running net list` (tests not run for this audit) |
| Analog video output (Q1 color adjust, Q2-Q5 amplifier, modulator feed) | same | same | Not simulated as a circuit; the picture is taken from the chip pins that feed these stages. | `drawn, unchecked` |
| Audio output (LM358 stage) | same | same | `src/atari800xl.c` lists it as not simulated as a circuit. | `drawn, unchecked` |
| Power input and supply rails | same | same | - | `unknown`: settle by comparing the supply parts and rail nets with the sheet part by part |
| Connectors (cartridge, parallel bus, monitor, SIO, joystick) | same | same | Cartridge slot, SIO and joystick pins are exercised by the smoke tests. Parallel bus and monitor jack pins: no check found. | `unknown`: settle by a pin-by-pin comparison of each connector with the sheet |
| PAL-only parts (sheet note 7) | not fitted in the file | - | - | `not drawn` |

## Atari 130XE (C070067)

Manufacturer's drawing: XE Field Service Manual (`docs/manuals/atari130xe/field-service-manual.pdf`,
52 pages), Figure 2-1 "Atari 130XE Assembly C070065/C070067" on PDF page 20, one sheet; its
component layout is Figure 2-2 on page 21. Pages 22-34 are other XE assemblies.

Schematic file: none (`not drawn`). The rows below describe the net list in the board file.

The board file is the reproduction by jimbro1000 (board revision 1.1, title block date 2025-07-24)
with the nets renamed from the manual. Its pad connectivity is identical to the upstream board
file: 315 of 315 nets, 1466 pads, compared by machine for this audit. The simulator's table
`src/atari130xe_board_data.c` (347 parts, 1453 pads, 276 nets) is electrically identical to the
board file and is regenerated from it byte for byte; `tests/board_tables.sh` checks this for
every board that has a table.

| Block | Our file | Drawn from | Checks passed so far | State |
| --- | --- | --- | --- | --- |
| CPU, clock and reset (U8, U19 555 reset, oscillator) | `atari130xe/atari130xe.kicad_pcb` | jimbro1000's board file, itself transcribed from a redrawn copy of the service manual schematic by JER/Eightbitter and earlier drawings by Jerzy Sobola; net names from Figure 2-1 | Simulator table generated from this file. `tests/smoke.sh` boots this machine (NTSC and PAL) to BASIC and from a real DOS disk. | `checked against the running net list` (tests not run for this audit) |
| Memory, FREDDIE and bank switching (U6, U34, U35, U9-U16, U26-U33) | same | same | Same. `hardware/README.md` states a check against Christopher Lang's EMMU reconstruction and "an independent netlist"; the method and the second net list are not recorded. | `checked against the running net list` (tests not run for this audit) |
| Video logic (ANTIC, GTIA) | same | same | same as the first row | `checked against the running net list` (tests not run for this audit) |
| Sound and I/O logic (POKEY, PIA, keyboard, SIO, controller jacks) | same | same | same as the first row | `checked against the running net list` (tests not run for this audit) |
| Analog video and audio output | same | same | Shares the 800XL's treatment: taken from the chip pins. | `drawn, unchecked` |
| Power input and supply rails | same | same | - | `unknown`: settle by comparing with Figure 2-1 part by part |
| Connectors (cartridge, expansion, monitor, SIO, joystick) | same | same | Cartridge, SIO and joystick pins exercised by the smoke tests; expansion connector: no check found. | `unknown`: settle by a pin-by-pin comparison with Figure 2-1 |

The upstream project describes its own board as complete and "awaiting fabrication and test".

## Apple II Plus

Manufacturer's drawing: Apple II Reference Manual, 1979 (`docs/manuals/apple2/reference-manual-1979.pdf`,
209 pages). The schematic pages could not be located from the text layer; they need to be found by eye.

Schematic file: none of ours (`not drawn`). The upstream project has one; see "Outside conversions".

| Block | Our file | Drawn from | Checks passed so far | State |
| --- | --- | --- | --- | --- |
| Whole main board | `apple2/apple2.kicad_pcb` | Board file by reifsnyderb (Apple II Rev 0), a rework of Mike Willegal's Gerbers, with a schematic taken from the Bit Preserve project | Pad connectivity identical to the upstream board file: 484 of 484 nets, 2201 pads, compared by machine for this audit. `src/blocks/apple2/board_data.c` is byte-for-byte what the generator writes from the file, but it is not compiled into the simulator. | `drawn, unchecked` |

The Apple II Plus that boots on the bench (the main board block, `src/blocks/apple2/apple2.c`) is a
model of the machine as the processor sees it. It does not run on this board's nets, so nothing here is checked against a
running net list.

## Atari 810 disk drive

Manufacturer's drawings: Service Manual Rev 2 (`docs/manuals/atari810/service-manual-rev2.pdf`,
229 pages): side board schematic on PDF page 39, rear board schematic on page 42, analog board
schematic and silkscreen near pages 222 and 227; the data separator schematic page was not confirmed. `side-board-schematic-1979.pdf` is
6 pages, the first a large sheet. The page numbers in the Rev 1 manual (163 pages) were not
confirmed.

| Sheet | Our file | Drawn from | Checks passed so far | State |
| --- | --- | --- | --- | --- |
| Side board (CA014162) | none | - | The bench's drive runs from `src/d810_board_data.c`, written by `tools/gen_atari800_board.py d810`, with invented placement and copper. | `not drawn` |
| Rear board (CA014161) | none | - | same | `not drawn` |
| Data separator, analog board, power supply | none | - | - | `not drawn` |

## Other boards

| Board | Our file | Drawn from | Checks passed so far | State |
| --- | --- | --- | --- | --- |
| VideoBoard XE 2.1 | `vbxe21/vbxe21.kicad_pcb` (no schematic file) | Pads measured from the board print; nets from the schematic in VBXE2.1.pdf; new routing | Simulator table is byte-for-byte what the generator writes from the file (79 parts, 169 nets). | `unknown`: settle by recording a run with the board fitted and the core driving it through these pads |
| FujiNet FN32ROV 1.7.1: radio module, buffers, regulator, power FETs, supply diodes | `fujinet/fujinet.kicad_pcb` (no schematic file) | Copper, pads, holes and placement from the FujiNet project's published Gerbers; nets worked out from the copper and named from the FujiNet schematic | All 48 two-pin parts, the regulator, the SD socket, the USB-serial chip and both buffers agree with the schematic (commit `76e348b`). Simulator table is byte-for-byte what the generator writes from the file (65 parts, 96 nets). `tests/smoke.sh` boots FujiNet CONFIG through it. | `checked against the running net list` (tests not run for this audit) |
| FujiNet: USB bridge, reset pair, SD socket, buttons, LEDs | same | same | On the board with no model. | `drawn, unchecked` |
| Cartridge rev 0.1 (our own design) | `cart/cart.kicad_sch`, `cart/cart.kicad_pcb` | Generated by `tools/make_cart_kicad.py` from the circuit described in that file; no manufacturer's sheet exists | Exported schematic net list matches the description (commit `cb0a60a`). `tests/cart_board.py` puts gate and flash models on the board file's nets and reads every cartridge type back through the edge connector. | `checked against the running net list` (by `tests/cart_board.py`, not by the bench; not run for this audit) |

## Outside conversions that could serve as cross-checks

On disk (reference copies, outside this repository):

| Who and what | Where | Contents | Reproduces | Net list comparable by machine |
| --- | --- | --- | --- | --- |
| jimbro1000, Atari65_130XE_C070067 | `research/references/atari130xe/jimbro1000-C070067`, github.com/jimbro1000/Atari65_130XE_C070067, last commit 2025-09-29 | KiCad 9 schematic in six files (root, clocks, IO, power, rom, video) and a four-layer board | C070065/C070067 rev B | Yes, but our 130XE board file is this board, so it is not independent of ours. Its schematic has not been compared with its board by us. |
| "Atari 130XE Replica" | `research/references/atari130xe/replica` | A 6-sheet schematic as PDF (KiCad 8.0.8, rev 1.1, dated 2025-03-24) and an interactive parts list page | 130XE; revision not stated | No source files; by eye only. Origin not recorded. |
| binkul, Atari_65XE_scheme | `research/references/atari130xe/binkul-130xe-scheme`, github.com/binkul/Atari_65XE_scheme, last commit 2020-11-24 | KiCad 5 schematic in 14 files (root and 13 sheets), board and Gerbers | A modified 65XE/130XE (1 MB memory, four operating systems, cartridges on board), not C070067 | Yes for the unmodified blocks only. |
| marekl123, Atari 800XL PCB remake v1.1 | `research/references/atari800xl/remake/marekl123-atari800xl`, github.com/marekl123/atari800xl, last commit 2021-03-16 | Gerbers and drill files only | 800XL main board | Copper connectivity only; no schematic. Our 800XL board file is built on this copper, so it is not independent of ours. |
| reifsnyderb, Apple-II-R0 | `vendor/Apple-II-R0`, github.com/reifsnyderb/Apple-II-R0, last commit 2025-03-11 | KiCad 8 schematic in 11 files and a board | Apple II Rev 0 | Yes, but our Apple II board file is this board. Its schematic could be compared with its board. |
| Notes on the 810 side board | `research/references/atari810/notes/side-board-netlist.md` | Connections traced from the Rev 1 manual's side board schematic | 810 side board | Text notes, partial. |

License lines as the projects state them:

- marekl123/atari800xl, `LICENSE.md`: "https://www.creativecommons.org/licenses/by-sa/2.0/"
- jimbro1000/Atari65_130XE_C070067: no license file and no license line in its README.
- binkul/Atari_65XE_scheme: no license file and no license line in its README.
- reifsnyderb/Apple-II-R0: no license file and no license line in its README.

Published but not on disk (found by search on 2026-12-11; not downloaded, contents not inspected):

| Who and what | Where | Contents as listed | Last activity |
| --- | --- | --- | --- |
| Bit Preserve, Atari 800XL | github.com/baldengineer/bit-preserve, folder `Atari/800XL` | Schematic in the older KiCad `.sch` format, 17 files (root plus cpu, mmu2, ram, rom, addr_dec, audio, video_sum, coloradj, osc, pal, serial_io, keyboard_scan, controller_ports, peripheral, power, pwr_on_reset) and a board file; its readme says it was redrawn from the Electronic Dimensions service manual and the Sams Computerfacts for the 800XL. Drawing revision not stated. | Folder: 2019-08-11. Repository: 2026-12-04. |
| Brian Reifsnyder, 2024 advanced remake of the 800XL board | forums.atariage.com/topic/373299-2024-advanced-pcb-remake-for-the-800xl-revision-12 | A remade and extended board, described as based on C061851 Rev D; whether design files are published was not established | 2024 |
| MTRNord/apple2 | github.com/MTRNord/apple2 | Conversion of an Apple II clone bare board; license listed as CC0-1.0 | 2023-12-03 |
| atsip76/appleIIe-kicad | github.com/atsip76/appleIIe-kicad | Apple IIe, no description | 2026-02-12 |
| omega9380/Retro-Schematics | github.com/omega9380/Retro-Schematics | Has an Apple folder; contents not inspected. No Atari folder. | not checked |

Nothing was found for the Atari 800 (motherboard or cards), the 810 or the 1050: no redrawn
schematic and no board files. Nothing was found for an Apple II Plus board later than Rev 0.

The strongest independent cross-check available today is the Bit Preserve 800XL schematic against
our 800XL board file: it was drawn by someone else from different source documents.

## Known defects

Atari 800 motherboard files (`hardware/atari800/`, from its `NOTES.md`):

- C200, L111 and L112 were not found on the component location drawing; they are parked off the
  board and not routed.
- The board outline is an estimate and there are no mounting holes.
- The cartridge socket footprint is a later style; its body and locating holes overlap Z101, Z102,
  Z105 and Z106.
- Design rule check: 425 violations and 6 unconnected pads, none of them clearance, short, track
  width or hole findings.
- Open after the second reading (`NOTES.md`, "Known unknowns"): resistor pack pin numbers, A104
  pin 9 (Sobola's redraw only), J105 pin order (Sobola's redraw only), the letter of J103's first
  select pin, and the order of designators inside several ranges of equal parts.
- The PAL drawing has C166-C168, which the NTSC drawing and the PAL parts list do not; X101 and
  L102 differ between PAL and NTSC (parts list and FSM page 1-13).
- Not built and not simulated.

Atari 800 on the bench (`tools/gen_atari800_board.py`):

- Its motherboard net list differs from Atari's schematic in the 17 numbered items and the three
  connector tables in `hardware/atari800/NOTES.md`, including cartridge slot pins 1, A, 12, 14, 15
  and S, personality slot pins 5, S, 16, V, R, M and 20, the RAM slot selects, the keyboard
  multiplexer select order, and invented pull-ups on port A and the trigger lines. It has 66
  motherboard parts, 28 with invented designators; 219 of Atari's parts are absent.
- The motherboard assembly number it prints, CA014829, is not confirmed by the documents read.
- `README.md` says every part is "wired exactly as Atari wired it"; for the 800 the list above
  shows otherwise.

Atari 130XE:

- Fixed: the upstream board marks 31 parts as not fitted (the chips and connectors a builder
  supplies, among them U8, U3-U7, U17, U22, U23, U34, U35, J1 and J5-J8), and the generator
  disconnects such parts, so the table could not be regenerated. On the bench these parts are
  fitted; the marks are removed from our board file and the table now regenerates identically.
- The check against "an independent netlist" claimed in `hardware/README.md` and
  `data/atari130xe_board.json` has no recorded method or result.

Atari 800XL:

- `data/atari800xl_board.json`, the earlier source of the board, and the board file agree on 320
  nets; 6 nets of the JSON (`+5A`, `GND`, `KR2`, `PAL`, `SIO_AUDIO_IN`, `CR3_A`) are grouped
  differently in the board file. Which is right for each was not examined.
- The result of comparing the schematic names with the remake's copper is not kept in this
  repository.

Apple II:

- The board file is a Rev 0 main board; the machine on the bench is an Apple II Plus. The
  difference in revision has not been reconciled.
- The upstream project lists its own status as "Some errors have been found and corrected",
  with cleanup of the schematic and the board still to do.
- The generated table `src/blocks/apple2/board_data.c` is not compiled into the simulator.

Cartridge (from commit `cb0a60a`):

- Design rule check still reports seven 0.09 mm track pieces, one via 0.265 mm from the board
  edge, and the edge connector footprint's open courtyard.

FujiNet:

- Three islands of poured copper were not joined as on the real board, and the design rules are
  defaults, not the board's own (commit `9a3983f`); later commits do not say these were resolved.

Documentation:

- `hardware/README.md` says the 800 has no board file because no artwork was found, while its
  table lists the 800 motherboard project.
