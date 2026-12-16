/* wd1772.h - the Western Digital WD1772 floppy disk controller in its 28 pin DIP, as a block.
 *
 *   1 /CS   2 R/W   3 A0   4 A1   5-12 DAL0-DAL7   13 /MR   14 GND   15 VCC   16 STEP
 *   17 DIRC   18 CLK   19 /RD   20 MO   21 WG   22 WD   23 /TR00   24 /IP   25 /WPRT
 *   26 /DDEN   27 DRQ   28 INTRQ
 * (the data sheet's pin table; the Atari 520ST's U9 is wired the same way, A0/A1 to the DMA
 * chip's CA1/CA2 and /DDEN to ground; the WD1770 has the same pins).
 *
 * The controller is the model in src/chips/wd1772.h, clocked on each rising edge of CLK.
 * Host side: while /CS is low and R/W high the selected register is on DAL0-7; the read's
 * side effects (INTRQ cleared by a status read, DRQ by a data read) happen as /CS rises. For a
 * write, A0/A1 and R/W are taken as /CS falls and the byte on DAL0-7 is loaded as /CS rises.
 * The data sheet on disk has no bus timing pages; the edge choice is inferred.
 *
 * Drive side, pins only: /RD read pulses (falling edges) go through the data separator, WD
 * carries the write pulses while WG is high, STEP/DIRC/MO drive the mechanism, /IP, /TR00 and
 * /WPRT are sampled every CLK. /MR, /TR00, /IP, /WPRT and /DDEN have internal pull-ups (kind T:
 * open reads high).
 *
 * Parameter "model": 1772 (the default) or 1770, the part with the 179X step rates; the pins
 * are the same. /DDEN high selects single density (FM) on both.
 *
 * Done and not done: see src/chips/wd1772.h. */
#ifndef BLOCKS_WD1772_H
#define BLOCKS_WD1772_H

#include "graph/block.h"

enum {
    WD1772_P_CS = 1, WD1772_P_RW = 2, WD1772_P_A0 = 3, WD1772_P_A1 = 4, WD1772_P_DAL0 = 5,
    WD1772_P_MR = 13, WD1772_P_GND = 14, WD1772_P_VCC = 15, WD1772_P_STEP = 16,
    WD1772_P_DIRC = 17, WD1772_P_CLK = 18, WD1772_P_RD = 19, WD1772_P_MO = 20, WD1772_P_WG = 21,
    WD1772_P_WD = 22, WD1772_P_TR00 = 23, WD1772_P_IP = 24, WD1772_P_WPRT = 25,
    WD1772_P_DDEN = 26, WD1772_P_DRQ = 27, WD1772_P_INTRQ = 28,
};

extern const block_class_t WD1772_BLOCK;
extern const char WD1772_PIN_LIST[];
block_t *wd1772_create(void);

#endif
