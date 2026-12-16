/* vidamp.h - the two-stage differential video amplifiers uA733 and NE592, as one model shared by
 * their chip blocks (blocks/ua733, blocks/ne592). The two are pin for pin the same in the 14-pin
 * package:
 *
 *   pin  uA733 (TI SLFS027B p.1)   NE592 (onsemi NE592/D p.2)   here
 *    1   IN+                        INPUT 2                      input a (in phase with pin 7)
 *   14   IN-                        INPUT 1                      input b (in phase with pin 8)
 *    4   GAIN ADJ 1A                G1B                          emitter of input a's transistor
 *   11   GAIN ADJ 1B                G1A                          emitter of input b's transistor
 *    3   GAIN ADJ 2A                G2B                          not modeled (left open)
 *   12   GAIN ADJ 2B                G2A                          not modeled (left open)
 *    5   VCC-                       V-
 *   10   VCC+                       V+
 *    7   OUT+                       OUTPUT 2                     output a
 *    8   OUT-                       OUTPUT 1                     output b
 *    2, 6, 9, 13 not connected
 * (The 592's letters A/B run the other way round, but the pins are the same transistors: both data
 * sheets draw pin 4 under the pin 1 input. Which input is "+" on the 592 is not printed; pin 1 to
 * pin 7 in phase is taken from the 733, with which it is pin compatible. The 1050's read chain does
 * not depend on it: the comparator after it marks every zero crossing either way.)
 *
 * All pins are analog (runs, graph/wire.h); nothing is a logic level.
 *
 * The gain is the data sheets' Vo/Vi = K / (Z + 2re), Z being what sits between the two emitters
 * (NE592/D p.6, Fig. 25: 1.4E4 / (Z(s) + 32)). The chip puts out on pins 4 and 11 its input
 * pair's emitters: each input's voltage less one VBE, as voltage runs behind the emitter's own
 * resistance re (half of 2re, VIDAMP_RE_OHMS, which the board puts in series, as it does with any
 * pin's source resistance). The board presents on each the current it then draws out of that pin
 * (a run marked sum). The output pair is K times the emitter current difference apart: the current
 * through the board's network plus the chip's own path between the emitters, which is taken as
 * the input difference over (R_int + 2re) beside the board's current (within 3% of the exact
 * parallel combination for any network; exact for the 592, which has no such path).
 *
 *   uA733: K = 13.33 kohm, 2re = 33 ohm, R_int = 1280 ohm. K and 2re are fitted to the three
 *          gain options of TI's table (p.4: 400 with 1A-1B joined, 100 with 2A-2B joined, 10 with
 *          all open), and give R_int = 1280 ohm, which is the schematic's 50 + 590 + 590 + 50 ohm
 *          (p.2) between 1A and 1B.
 *   NE592: K = 14 kohm, 2re = 32 ohm (Fig. 25). With G2A/G2B open its block diagram (p.1) has no
 *          path between G1A and G1B (each emitter has its own current source), so with nothing
 *          between them its gain is 0, as the data sheet's "adjustable gains from 400 to 0" says.
 *
 * Outputs: each output is the output common-mode voltage plus or minus half the differential
 * output, as a voltage run behind the output resistance VIDAMP_RO_OHMS (20 ohm, both data sheets).
 * The common mode is V+ less 3.1 V: the data sheets give 2.9 V typical with +-6 V supplies, and
 * the output stage hangs from V+. The differential output is limited to the typical maximum
 * peak-to-peak swing (733: 4.7 V, p.4; 592: 4.0 V, p.3), as a hard clip.
 *
 * Supply: pins 10 and 5, read as runs (pin 5 may instead be a strong low level). Below 4 V
 * between them the chip is off: no runs on any pin. That threshold is an assumption (the data
 * sheets only characterise +-6 V and +-8 V maximum).
 *
 * Not modeled: bandwidth (50 MHz and up, far above a floppy's read signal), input bias current
 * (9 uA typical) and input resistance, noise, offset, the second gain pins (3, 12), and the
 * dependence of re on the bias current. An input with no voltage on it is taken as at V- (that
 * side of the input pair has no base current and is off), which drives the output to its limit. */
#ifndef CHIPS_VIDAMP_H
#define CHIPS_VIDAMP_H

#include <stdbool.h>
#include "graph/block.h"

typedef struct {
    const char *name;
    double k_ohm;       /* output volts per ampere of emitter current difference */
    double re2;         /* 2re, ohms */
    double r_int;       /* the chip's own path between pins 4 and 11, ohms (0: none) */
    double swing;       /* maximum differential output, peak to peak, volts */
} vidamp_model_t;

#define VIDAMP_VBE        0.7       /* the input pair's base-emitter drop, V (typical silicon) */
#define VIDAMP_CM_DROP    3.1       /* output common mode below V+, V */
#define VIDAMP_RO_OHMS    20.0      /* output resistance (both data sheets) */
#define VIDAMP_V_MIN      4.0       /* supply below which the chip does nothing (assumption) */

extern const vidamp_model_t VIDAMP_UA733, VIDAMP_NE592;

/* The emitter resistance a board puts in series with pins 4 and 11 of this part. */
static inline double vidamp_re_ohms(const vidamp_model_t *m) { return m->re2 / 2; }

/* One settle of the amplifier on port p (14 pins, with runs). */
void vidamp_settle(port_t *p, const vidamp_model_t *m, ps_t now);

#endif
