/* lm2917.h - the LM2917 frequency-to-voltage converter as a block: the 14-pin DIP (LM2917N-14,
 * "LM2917-14"; Cherry Semiconductor CS2917 is the same part). The Atari 1050's U5 and the Tandon
 * TM50 servo board's U3 run the spindle speed loop with it.
 *
 *   1 TACH+  2 CP1 (pump capacitor)  3 CP2 (pump output)  4 IN+  5 EMIT  6 NC  7 NC
 *   8 COL    9 V+   10 IN-   11 TACH-   12 GND   13 NC   14 NC
 *
 * Source: TI SNAS555D (LM2907-N/LM2917-N, June 2000, rev. December 2016): pin functions p.4,
 * electrical characteristics p.6 (Vcc = 12 V, 25 C), typical characteristics pp.7-8, functional
 * description and block diagram pp.10-11. "Typical" is the data sheet's typical column, and
 * "fig. N" its figure N read off the plot. Every value not from there is marked ASSUMPTION.
 *
 * Its pins are analog (runs beside the levels, graph/wire.h), at its own steps: each settle covers
 * the time since the last one, and what it puts out holds over the next step, whose length it
 * takes to be the last one's. What a pin puts out is either a voltage or a current (a run marked
 * sum: amperes into the pin's net); the board presents the other on that pin: the net's voltage
 * on a pin the chip feeds a current into, and the current the board's parts push into the net on
 * a pin the chip holds at a voltage. Pin 12 must be at ground (its level).
 *
 *   - Supply (9) and shunt regulator. The chip draws its supply current, fig. 3 at 25 C:
 *     3.0 mA at 6 V rising 0.105 mA/V (below 6 V, ASSUMPTION: in proportion to the voltage), plus
 *     whatever it sources out of its other pins. The LM2917's active zener across V+ and ground
 *     starts to conduct at 7.495 V and has 10.5 ohm (typical) beyond: 7.56 V with 470 ohm from
 *     12 V (p.6; fig. 4 also gives 7.52 V at 860 ohm and 7.51 V at 1000 ohm, which this meets).
 *     While it conducts, pin 9 is held at 7.495 V + 10.5 ohm x the shunt current (a voltage, the
 *     current as the board reports it); otherwise pin 9 is a current. The shunt current is
 *     followed with a 20 us lag (ASSUMPTION: the regulator's speed is not given; a lag keeps the
 *     10.5 ohm from fighting the board's step). Below 3 V (ASSUMPTION) nothing else works.
 *   - Tachometer input (1, 11): a comparator on V1 - V11 with 30 mV hysteresis (+-15 mV: fig. 10
 *     and the hysteresis row; the threshold row's +-25 mV typical is not consistent with it and is
 *     not used). Offset voltage and the 0.1 uA bias are not modelled. The input's protection below
 *     ground (the 14-pin part is rated 0 to 28 V) is not modelled: a pin driven below ground reads
 *     as driven.
 *   - Charge pump (2, 3): on every comparator edge the pump moves pin 2 by Vcc/2, to
 *     VOH = 0.75 Vcc - 0.7 V after a rising edge and VOL = 0.25 Vcc - 0.7 V after a falling one
 *     (p.6 note 2), with a constant current, fig. 7 at 25 C (158 uA at 6 V, 180 at 12, 222 at 20,
 *     272 at 28), then holds it. Pin 3 puts out the same current (mirror gain 1, so the gain
 *     constant K is 1) whichever way pin 2 moves: Vout = Vcc f C1 R1 with R1, C2 on pin 3. When a
 *     step reaches the level is found from how far pin 2's voltage moved for the charge put out
 *     over the last step. Pin 3 stops sourcing above Vcc - 1 V (ASSUMPTION: the compliance is not
 *     given; p.6 note 3 says only that R1 x I3 must stay reachable).
 *   - Op amp (4, 10): gain 200 V/mV (typical), inputs 0 to Vcc - 1.5 V (an input beyond is taken
 *     as at the limit: ASSUMPTION), offset not modelled, 50 nA bias out of each input (typical;
 *     the direction, out of the pins, is an ASSUMPTION from the PNP input pair in the block
 *     diagram). One pole: unity gain at 1e4 rad/s (ASSUMPTION: the data sheet gives no bandwidth;
 *     the block diagram's 10 pF would give about 1 MHz on the real die. 1e4 rad/s keeps the loop
 *     the 1050 closes around pin 8 stable with the board's step lag; the spindle servo, which is
 *     a thousand times slower, does not see the difference).
 *   - Output transistor (5, 8): the op amp drives the base of an NPN whose emitter is pin 5 and
 *     collector pin 8 (the "floating transistor"). Pin 5 is held at the op amp's output (it can
 *     reach Vcc - 1.35 V - 22 ohm x Ie, fig. 11 at 25 C), or let go while that is at or below
 *     ground; the board reports the emitter current Ie it draws. Pin 8 sinks alpha x Ie
 *     (alpha 0.99, ASSUMPTION: beta 100, not given) while above pin 5 by the saturation voltage
 *     (0.05 V + 19 ohm x Ic, fig. 12 at 25 C); when the board pulls it lower, it holds at that
 *     voltage (saturated) until the board brings in more than alpha x Ie.
 *   - No V+, no ground on 12, or V+ below 3 V: the chip is off; pin 9 draws its small current,
 *     nothing else is put out.
 *
 * Not modelled: temperature (every figure is the 25 C curve), the pump's ripple-free frequency
 * doubling options of the 8-pin parts, noise, damage beyond the absolute maximum ratings. */
#ifndef BLOCKS_LM2917_H
#define BLOCKS_LM2917_H

#include "graph/block.h"

extern const block_class_t LM2917_BLOCK;
extern const char LM2917_PIN_LIST[];
block_t *lm2917_create(void);

#endif
