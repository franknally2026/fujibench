/* sn74123.h - the 74LS123 dual retriggerable monostable multivibrator with clear, as a block:
 * the 16-pin DIP (TI SDLS043, Dec 1983 rev. Mar 1988, p.1).
 *
 *   1 1A  2 1B  3 /1CLR  4 /1Q  5 2Q  6 2Cext  7 2Rext/Cext  8 GND
 *   9 2A  10 2B  11 /2CLR  12 /2Q  13 1Q  14 1Cext  15 1Rext/Cext  16 VCC
 *
 * Triggering (function table, p.2): /CLR low holds Q low and /Q high and ends a pulse at once.
 * With /CLR high a pulse starts, or a running one starts over (retriggers), on B rising while A
 * is low, on A falling while B is high, and on /CLR rising while A is low and B high. Each section
 * powers up with Q low. The B input's hysteresis is the board's to give: the pin reads a level.
 *
 * Timing (p.8): Cext between Cext and Rext/Cext (+), Rt from Rext/Cext to VCC, and
 * tw = K Rt Cext with K from Fig. 7, which depends only on Cext. Read off Fig. 7 (TI scan, the
 * curve against the 0.05 grid): K = 0.32 at 0.1 uF, levelling off to about 0.315 above; the text
 * gives 0.33 for Cext >= 1 uF. This model uses K = 0.32 (the 1050's two sections both have
 * 0.1 uF). Below 0.01 uF Fig. 7's K rises (0.36 at 1000 pF, 0.5 at 100 pF); that is not modeled.
 * The chip does it with the board's own R and C, through its analog pins (runs, graph/wire.h):
 *   - The Cext pin (14, 6) is tied to the ground lead inside (p.8): it puts out 0 V.
 *   - On a trigger the chip holds the Rext/Cext pin (15, 7) at 0 V (a voltage run), discharging
 *     the capacitor, until the voltage across it (the Rext/Cext pin's less the Cext pin's, both
 *     as presented) is at or below SN74123_V_DONE, then lets go; Rt charges it back up. (Through
 *     SN74123_R_PIN a 0.1 uF Cext takes about 1.5 us to come down; that time is part of the
 *     pulse, well inside 1% of the 1050's widths. With Rt below the data sheet's 5 kohm minimum
 *     the discharge may never get there.) The pulse ends when the pin's
 *     voltage has reached VCC (1 - e^-K) (VCC read as the run on pin 16, else 5 V), which from
 *     0 V takes K Rt Cext. These levels are this model's, not the data sheet's (which gives none):
 *     they are what makes the board's RC give the data sheet's formula. A retrigger discharges it
 *     again, so the pulse lasts K Rt Cext from the last trigger.
 *   - The data sheet's note that retriggers within
 *     0.22 Cext (pF) ns of the first trigger are ignored (p.2) is not reproduced.
 *   - A pulse is never shorter than 116 ns, the typical width with Cext = 0, Rext = 5 kohm (p.6).
 * A board puts the runs of pins 6, 7, 14 and 15 into its circuit as voltage sources behind
 * SN74123_R_PIN, and presents on pins 7 and 15 their nets' voltages.
 *
 * Unpowered (VCC low or GND not low): no levels, the Rext/Cext pins let go, Q low when power
 * returns. Propagation delays (20-56 ns, p.6) are not modeled. TTL inputs: an open input reads
 * high. */
#ifndef BLOCKS_SN74123_H
#define BLOCKS_SN74123_H

#include "graph/block.h"

#define SN74123_R_PIN    1.0         /* ohms behind the timing pins' runs (assumption: a saturated transistor) */
#define SN74123_K        0.32        /* Fig. 7 at Cext = 0.1 uF */
#define SN74123_V_DONE   0.005       /* V: Cext counts as discharged (this model's) */
#define SN74123_TW_MIN   116000      /* ps: typical width with Cext = 0, Rext = 5 kohm (SN74LS123, p.6) */

extern const block_class_t SN74123_BLOCK;
extern const char SN74123_PIN_LIST[];
block_t *sn74123_create(void);

#endif
