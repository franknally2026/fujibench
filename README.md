# fujibench

> **Note:** this repository is a fork of fujibench by carrierprincess. The original repository has been
> deleted, so work continues here on top of its full history. fujibench.com and the services it hosted
> were run by the original developer and are not part of this repository.

**Open up a 1979 Atari 800, a 1983 Atari 800XL or a 1985 Atari 130XE. Pull a chip. Watch it break the way the real one does.**

fujibench is three working Atari computers, the 800, the 800XL and the 130XE, built out of their actual circuit boards, with an 810 disk drive and a FujiNet on the serial bus that any of them can use. Every chip, resistor, connector and copper trace from the original schematics is in there, wired exactly as Atari wired it. You can boot them, play with them, and then take them apart: lift a pin, pull a memory chip, kill a power rail, and see what happens on the screen.

**Run it in your browser** by building the web bench (see [Try it](#try-it)). The start card sets up a scene in one click: boot from the internet through a FujiNet, call a live bulletin board, load a floppy, type BASIC, break the hardware or watch the video signal.

Nothing is faked. There is no table of "if this chip is missing, show that symptom". The machine runs because the signals travel through the same wires the real one has, so when you break something, the failure comes out of the circuit by itself.

## Features

- Three computers: Atari 800, 800XL, 130XE
- Every chip, passive, connector and copper trace from the schematics
- Faults: lifted pins, shorts, pulled chips, dead rails, unplugged cards
- NTSC and PAL machines, PAL by swapping the real parts
- TV sets for NTSC and PAL that decode a real video signal
- RF cable carrying simulated radio (I/Q), usable by any source
- 810 disk drive running firmware on its own processor
- FujiNet: TNFS disk servers, network devices, bulletin boards
- SIO cables with length, capacitance, noise and crosstalk
- VBXE video board on the 130XE, running its Verilog core
- Oscilloscope on any pin
- Logic analyzer with SIO decoding and VCD export
- Live chip state: CPU, ANTIC, GTIA, POKEY, PIA
- Hex editors on RAM, ROM and drive memory
- Full speed when healthy, pin-level when broken
- Runs in the browser and as a desktop app, as one page

## Read more

- [A tour of what you can do](docs/tour.md)
- [The TV and the RF cable](docs/tv-and-rf.md)
- [What's inside](docs/inside.md)
- [For tinkerers](docs/tinkering.md)

## Try it

The bench is a page: blocks on a desk (computers, televisions, cartridges, drives, joysticks) joined
by cables, over the simulator built as WebAssembly. Build and run it yourself (needs the Emscripten
SDK and Node.js):

```sh
tools/build_web.sh                  # the simulator, into ui/public/sim/
cd ui && npm install && npm run build && npx next start
```

then open `http://127.0.0.1:3000/`. The desktop app in `desktop/` is the same page in a window.

## The command-line program

`./fujibench` runs the same simulator headless, for tests and tools: it boots a machine, types
into it, breaks parts, and prints or saves what came out. It has no window.

```sh
sudo apt-get install build-essential cmake ninja-build libcurl4-openssl-dev
cmake -G Ninja -B build && ninja -C build       # writes ./fujibench

./fujibench --headless 400 --text                          # Atari 800XL with BASIC built in
./fujibench --800 --headless 400 --text                    # Atari 800 with the BASIC cartridge
./fujibench --xe --pal --headless 400 --tv-shot pal.png    # PAL 130XE: what a PAL set shows
./fujibench --headless 1500 --text disk.atr                # boot a disk image on the 810
./fujibench --fujinet --headless 1500 --text               # boot the FujiNet's CONFIG
A800HW_TYPE=$'PRINT 2+2\n' ./fujibench --headless 400 --text   # type into BASIC
./fujibench --fault U4:removed --headless 400 --text       # pull the 800XL's BASIC ROM
```

`./fujibench --help` lists the options; [For tinkerers](docs/tinkering.md) has more. libcurl is
optional: without it the FujiNet's HTTP(S) network device reports an error.

The tests: `tests/units.sh`, `tests/smoke.sh`, `tests/faults.sh` and `tests/board_tables.sh`.

## License

fujibench is released under the [MIT License](LICENSE). The bundled parts listed below keep their own licenses. The 800XL board geometry (`data/atari800xl_board.json` and the generated `src/blocks/atari800/atari800xl_board_data.c`) comes from the 800XL PCB remake and stays under its CC BY-SA 2.0 license.

## Credits

- Inspired by [c64-hw-simulator](https://github.com/antirez/c64-hw-simulator) by Salvatore Sanfilippo.
- The operating systems and BASIC are **AltirraOS** (the 800 and XL kernels) and **Altirra BASIC** by Avery Lee.
- 6502 processor core: [chips](https://github.com/floooh/chips) by Andre Weissflog (zlib license).
- Hardware from the *Atari 400/800 Home Computer Field Service Manual*, the Atari 800XL schematic C061852, the *Atari 130XE Personal Computer Field Service Manual* (board C070067), Atari's FREDDIE specification C061922 and the *Atari 810 Disk Drive Field Service Manual*.
- The 130XE's parts, pads and netlist follow the [KiCad reproduction of C070067](https://github.com/jimbro1000/Atari65_130XE_C070067) by jimbro1000; its extended-memory logic follows Christopher Lang's PAL16L8 replacement for the C025953.
- The 800XL board's copper is from the [Atari 800XL PCB remake v1.1](https://github.com/marekl123/atari800xl) by marekl123 (CC BY-SA 2.0), with Atari's netlist laid over it; `data/atari800xl_fixes.json` lists each correction to the transcribed netlist.
- FujiNet: the CONFIG program and the boot loader for Atari program files are from the [FujiNet](https://fujinet.online) project ([fujinet-config](https://github.com/FujiNetWIFI/fujinet-config) and [fujinet-firmware](https://github.com/FujiNetWIFI/fujinet-firmware), GPL-3.0); the board is from [fujinet-hardware](https://github.com/FujiNetWIFI/fujinet-hardware) (CERN-OHL-S-2.0), and the device behavior follows the firmware.
- The FujiNet 2600 cartridge's RP2354A model uses code from the FujiNet project (FujiNetWIFI/fujinet-firmware): its game boards (vcsmap.h) and text blits (vcs_render.c), and the 36-column kernel generator (vcs_k36.c, run from the owner's checkout by tools/fn2600_firmware_data.sh).
