/* i8040.h - an Intel MCS-48 single-chip microcomputer in its 40 pin DIP, as a block: the 8040
 * by default, or by its "type" parameter the 8048, 8049, 8050, 8035 or 8039 (one die family,
 * one pinout).
 *
 * Pins, from the pin description of the 1985 Intel Microcontroller Handbook's
 * 8048AH/8035AHL/8049AH/8039AHL/8050AH/8040AHL data sheet (table 1 and figure 3, pp. 15-7 and
 * 15-8), the same as the 1980 MCS-48 User's Manual's (p. 2-15):
 *   1 T0   2 XTAL1   3 XTAL2   4 /RESET   5 /SS   6 /INT   7 EA   8 /RD   9 /PSEN   10 /WR
 *   11 ALE   12-19 DB0-DB7   20 VSS   21-24 P20-P23   25 PROG   26 VDD   27-34 P10-P17
 *   35-38 P24-P27   39 T1   40 VCC
 *
 * The processor is the model in src/chips/mcs48.h. The chip is clocked from XTAL1, as when an
 * external clock drives it (UM 2-10, HB 12-9); a board with a crystal between XTAL1 and XTAL2
 * puts the oscillation on XTAL1. Each edge of XTAL1 is half an oscillator period; three periods
 * make a state and five states a machine cycle, so ALE runs at XTAL1/15 (555.6 kHz from the
 * XF551's 8.333 MHz). At the end of each state the chip reads the levels on its inputs as they
 * stand (BUS at the trailing edge of /PSEN and /RD, ports, T0, T1, /INT, EA, /SS, /RESET), and
 * every half period it puts out what mcs48_pins gives for that moment: ALE, /PSEN, /RD, /WR,
 * PROG, BUS driven or let go, P20-P23 with PC8-PC11 in an external fetch, T0 as CLK after ENT0
 * CLK.
 *
 * Ports 1 and 2 are quasi-bidirectional (UM 2-4): a 0 is driven hard, a 1 is the chip's weak
 * pull-up (a pull drive, which anything stronger on the board overrides), with the strong
 * pull-up for the one state after the 1 is written. BUS is driven only when the chip drives it.
 *
 * Supply: VCC (40) and VSS (20) run the chip; VDD (26) holds the RAM (UM 2-13: the power-down
 * mode keeps the RAM with VDD alone). Without VCC the chip drives nothing; with VDD still up it
 * keeps its RAM, otherwise the RAM comes back as zeros.
 *
 * The 8048, 8049 and 8050 have a mask ROM (1K, 2K, 4K): given with i8040_block_load_rom or as
 * the "rom" parameter (a file's path; the file is exactly the ROM's size). A part with no ROM
 * given reads zeros there. The ROM-less 8035, 8039, 8040 refuse one. */
#ifndef BLOCKS_I8040_H
#define BLOCKS_I8040_H

#include <stddef.h>
#include <stdint.h>
#include "graph/block.h"
#include "chips/mcs48.h"

extern const block_class_t I8040_BLOCK;
extern const char I8040_PIN_LIST[];

enum {
    I8040_P_T0 = 1, I8040_P_XTAL1 = 2, I8040_P_XTAL2 = 3, I8040_P_RESET = 4, I8040_P_SS = 5,
    I8040_P_INT = 6, I8040_P_EA = 7, I8040_P_RD = 8, I8040_P_PSEN = 9, I8040_P_WR = 10,
    I8040_P_ALE = 11, I8040_P_DB0 = 12, I8040_P_VSS = 20, I8040_P_PROG = 25, I8040_P_VDD = 26,
    I8040_P_T1 = 39, I8040_P_VCC = 40,
};
/* The pin of port line Pnb (port 1 or 2, bit 0-7), or of DBb (port 0); 0 for none. */
int i8040_port_pin(int port, int bit);

block_t *i8040_create(void);
/* The mask ROM's contents. NULL when taken, or why not. */
const char *i8040_block_load_rom(block_t *b, const uint8_t *rom, size_t len);

/* For instruments and test benches. */
const mcs48_t *i8040_block_cpu(const block_t *b);
mcs48_t       *i8040_block_cpu_rw(block_t *b);

#endif
