/* wd279x.h - the Western Digital WD279X-02 floppy disk controller in its 40 pin DIP, as a block.
 *
 *   1 ENP   2 /WE   3 /CS   4 /RE   5 A0   6 A1   7-14 DAL0-DAL7   15 STEP   16 DIRC   17 5/8
 *   18 RPW   19 /MR   20 GND   21 VCC   22 /TEST   23 PUMP   24 CLK   25 /ENMF (2791, 2793) or
 *   SSO (2795, 2797)   26 VCO   27 /RAW READ   28 HLD   29 TG43   30 WG   31 WD   32 READY
 *   33 WPW   34 /TR00   35 /IP   36 /WPRT   37 /DDEN   38 DRQ   39 INTRQ   40 HLT
 * (the data sheet's pin designation and descriptions, PDF p.121-123 of the WD 1984 handbook).
 * Internal pull-ups on pins 1, 17, 19, 22, 36, 37, 40, and 25 on the 2791/2793 (p.138 note),
 * kind T: open reads high.
 *
 * The controller is the model in src/chips/wd279x.h, stepped on both edges of CLK. Host side
 * (p.122, p.139): with /CS and /RE low the selected register is on DAL0-7 (inverted on the 2791
 * and 2795); the read's side effects (INTRQ cleared by a status read, DRQ by a data read) happen
 * as /RE or /CS rises. A write takes A1/A0 as /WE (with /CS) falls and the byte on DAL as /WE or
 * /CS rises, as the write timing's data setup and hold are given about the rising edge.
 *
 * Time: the PLL data separator works in time, not cycles. The block takes the time of every
 * event from its own clock (block_t.now, which the board advances as it does for the 565 PLL):
 * a /RAW READ falling edge is placed at that time, as is each CLK edge.
 *
 * The analog parts around the chip (the VCO trimmer on pin 26, the RPW and WPW potentiometers,
 * the PUMP loop filter) are the block's parameters, as the chip's pins carry levels only:
 *   part        2791, 2793 (default), 2795, 2797
 *   vco_hz      VCO free-running centre, Hz (adjusted: 4000000)
 *   rpw_ns      read pulse width in MFM, ns (adjusted for 5 1/4": 500; FM is twice)
 *   precomp_ns  write precompensation, ns (100)
 *   loop_gain   the PUMP filter's gain against an adjusted loop (1)
 * PUMP (23) puts out high while the detector pumps up, low while it pumps down, else nothing.
 *
 * Done and not done: see src/chips/wd279x.h and .c. */
#ifndef BLOCKS_WD279X_H
#define BLOCKS_WD279X_H

#include "graph/block.h"

enum {
    WD279X_P_ENP = 1, WD279X_P_WE = 2, WD279X_P_CS = 3, WD279X_P_RE = 4, WD279X_P_A0 = 5,
    WD279X_P_A1 = 6, WD279X_P_DAL0 = 7, WD279X_P_STEP = 15, WD279X_P_DIRC = 16, WD279X_P_58 = 17,
    WD279X_P_RPW = 18, WD279X_P_MR = 19, WD279X_P_GND = 20, WD279X_P_VCC = 21, WD279X_P_TEST = 22,
    WD279X_P_PUMP = 23, WD279X_P_CLK = 24, WD279X_P_ENMF = 25, WD279X_P_SSO = 25, WD279X_P_VCO = 26,
    WD279X_P_RAWRD = 27, WD279X_P_HLD = 28, WD279X_P_TG43 = 29, WD279X_P_WG = 30, WD279X_P_WD = 31,
    WD279X_P_READY = 32, WD279X_P_WPW = 33, WD279X_P_TR00 = 34, WD279X_P_IP = 35, WD279X_P_WPRT = 36,
    WD279X_P_DDEN = 37, WD279X_P_DRQ = 38, WD279X_P_INTRQ = 39, WD279X_P_HLT = 40,
};

extern const block_class_t WD279X_BLOCK;
/* The pin list of a part ("NAME:K" as in links/chip_pins.h): pin 25 is /ENMF on the 2791/2793
 * and SSO on the 2795/2797. */
extern const char WD279X_PIN_LIST_ENMF[];
extern const char WD279X_PIN_LIST_SSO[];
const char *wd279x_pin_list(int part);
block_t *wd279x_create(void);

#endif
