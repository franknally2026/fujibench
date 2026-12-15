tnfs.fujibench.com - the fujibench TNFS server
==============================================

This server holds software written for the fujibench project and nothing else:
no ROMs, no games or programs by other people. It is read-only.

To use it from a FujiNet, add a host slot with the name

    tnfs.fujibench.com

and browse it like any other TNFS host. The protocol runs over UDP and TCP
port 16384.

What is here
------------

ATARI/DEMOS/
    XEX programs for a stock 48K Atari 800 or any XL/XE. A FujiNet boots them
    directly: mount the file in a drive slot and boot.
    FUJIDEMO.XEX   rainbow title, raster bars, a fine scroller and a POKEY tune.
                   It takes over the hardware and makes no OS calls.
    HELLO800.XEX   prints a line of text on the GR.0 screen. A first test.

ATARI/FUJIOS/
    FUJIOS.CAR     FujiOS with Fuji BASIC: a 1 MB bank-switched cartridge
                   (cartridge file type 42, 128 banks of 8 KB). Needs an XL or XE
                   with 64K. A FujiNet cannot run a cartridge image; load it in an
                   emulator that takes .CAR files or write it to a flash cartridge.

ATARI/FUJIBASIC/EXAMPLES/
    Short Fuji BASIC programs in plain text (LF line ends): no line numbers,
    block If, Do / Loop, Select Case, Sub and Function. Type them into the
    Fuji BASIC editor.

C64/
    FUJIOS-C64.CRT FujiOS with Fuji BASIC for the Commodore 64, as an EasyFlash
                   cartridge image (.CRT). Load it in an emulator or write it to an
                   EasyFlash cartridge.

All of this is early work and changes often. MANIFEST.TXT lists every file
with its size, its SHA-256 and the source commit it was built from.

Source: https://github.com/franknally2026/fujibench
