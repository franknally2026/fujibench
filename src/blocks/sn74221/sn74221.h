/* sn74221.h - the 74LS221 dual non-retriggerable monostable multivibrator (Schmitt-trigger B
 * input) as a block: the 16-pin DIP (TI SDLS213B, Dec 1983 rev. Nov 2004, p.1).
 *
 *   1 1A  2 1B  3 /1CLR  4 /1Q  5 2Q  6 2Cext  7 2Rext/Cext  8 GND
 *   9 2A  10 2B  11 /2CLR  12 /2Q  13 1Q  14 1Cext  15 1Rext/Cext  16 VCC
 *
 * Triggering (function table, p.2): /CLR low holds Q low and /Q high and ends a pulse at once.
 * With /CLR high a pulse starts on B rising while A is low, on A falling while B is high, and on
 * /CLR rising while A is low and B high, the last only if the latch (A high or B low while /CLR was
 * high) was set before. Once started, further A and B transitions do nothing until it ends
 * (non-retriggerable). Each section powers up with Q low. The B input's hysteresis is the
 * board's to give: the pin reads a level.
 *
 * Timing (p.2-3): Cext between Cext (+) and Rext/Cext, Rext from Rext/Cext to VCC, and the data
 * sheet's tw = Cext Rext ln 2. The chip does it with the board's own R and C, through its
 * analog pins (runs, graph/wire.h):
 *   - The Cext pin (14, 6) puts out a voltage run: VCC while the section is idle, 0 V from the
 *     trigger to the end of the pulse. The capacitor carries the Rext/Cext pin down with it, and
 *     Rext charges it back up.
 *   - The Rext/Cext pin (15, 7) is read as its net's voltage; the pulse ends when it has reached
 *     half of VCC (VCC read as the run on pin 16, else 5 V). From 0 V that takes Rext Cext ln 2.
 *     The 0 V and VCC/2 levels are this model's, not the data sheet's (which gives none): they
 *     are what makes the board's RC give the data sheet's formula.
 *   - At the end of a pulse the chip holds the Rext/Cext pin at VCC (a voltage run), as the
 *     internal clamp that keeps that pin no higher than the Cext pin does, until the voltage
 *     across the capacitor (the two pins' presented voltages) is within SN74221_V_DONE of 0 V, so
 *     the capacitor is back at 0 V before the next trigger. Through the pin resistances that takes
 *     a few settles for the 1050's 270 pF; a trigger meanwhile still starts a pulse. The data
 *     sheet's duty-cycle limits (50% at Rext = 2 kohm) are not reproduced.
 *   - A pulse is never shorter than 47 ns, the data sheet's typical width with Cext = 0 and
 *     Rext = 2 kohm (p.9).
 * A board puts the runs of pins 6, 7, 14 and 15 into its circuit as voltage sources behind
 * SN74221_R_PIN, and presents on pins 7 and 15 their nets' voltages.
 *
 * Unpowered (VCC low or GND not low): no levels and no runs; Q low when power returns.
 * Propagation delays (35-80 ns, p.9) are not modeled. TTL inputs: an open input reads high. */
#ifndef BLOCKS_SN74221_H
#define BLOCKS_SN74221_H

#include "graph/block.h"

#define SN74221_R_PIN    1.0         /* ohms behind the timing pins' runs (assumption: a saturated transistor) */
#define SN74221_TW_MIN   47000       /* ps: typical width with Cext = 0, Rext = 2 kohm (SN74LS221, p.9) */
#define SN74221_V_DONE   0.005       /* V: Cext counts as discharged after a pulse (this model's) */

extern const block_class_t SN74221_BLOCK;
extern const char SN74221_PIN_LIST[];
block_t *sn74221_create(void);

#endif
