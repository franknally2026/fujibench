/* ca3086_analog.h - the CA3086 (LM3086) general-purpose NPN transistor array as five transistors
 * in a board's analog circuit (analog.h). Intersil FN483 (the CA3086 data sheet, 2010 copy):
 *
 *   Q1: C 1, B 2, E 3      Q2: E 3, B 4, C 5      Q3: B 6, E 7, C 8
 *   Q4: B 9, E 10, C 11    Q5: B 12, E 13 (and the substrate), C 14
 *
 * (the same pinout as IC_CA3086 in chips/ic_models.c, the logic-level model the 810's boards use).
 * Where the array works as a switch on logic levels that model fits; where its currents matter,
 * as the 1050's write current sources (U21), the board solves the transistors with its own
 * circuit, because a transistor's base, emitter and collector currents are tied to its terminals'
 * voltages too tightly to cross a pin one step late. The chip has no supply pin and no logic of
 * its own: it is five transistors on one substrate.
 *
 * Transistor model (analog.h's Ebers-Moll with Early effect):
 *   is  = 9.7e-16 A   from VBE = 0.715 V typical at IE = 1 mA, VCE = 3 V (FN483 p.2)
 *   bf  = 100         hFE typical at IC = 1 mA (p.2; 100 also at 10 mA)
 *   cje = 0.6 pF, cjc = 0.58 pF   CEBO, CCBO typical (p.3)
 *   br  = 1, vaf = 100 V          not given in the data sheet: assumptions
 * Not modeled: the collector-substrate isolation diodes (2.8 pF, reverse biased while pin 13 is
 * the most negative point, as the data sheet requires), breakdown, temperature. */
#ifndef CHIPS_CA3086_ANALOG_H
#define CHIPS_CA3086_ANALOG_H

#include "analog.h"

extern const an_bjt_model_t CA3086_NPN;

/* Puts the array's transistors into circuit c: node[k] is the circuit node of pin k (k = 1..14;
 * give an open pin a node of its own), ref[i] the name of transistor Q(i+1) (kept, not copied).
 * Returns the element index of Q1 (Q2..Q5 follow), or -1 when the circuit is full. */
int ca3086_stamp(an_ckt_t *c, const int node[15], const char *const ref[5]);

#endif
