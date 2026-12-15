/* udn5713m.h - the Sprague UDN-5713M dual OR peripheral and power driver as a block.
 *
 * Source: Sprague Integrated Circuits data book IND502 (1982), "Series UDN-5700M Dual
 * Peripheral and Power Drivers - Transient Protected Outputs", pp. 3-91 to 3-94 (PDF pp. 166-169;
 * refs/drives/1050/datasheets/udn5713m/). The Atari 1050 fits two (U2, U3, sheet 3) to sink the
 * four stepper phases; the parts list names SN75478 for the same places, which the same data
 * book's cross reference (p. 1-14 area, "SN75478P TI -> UDN-5713M") gives as the equivalent.
 *
 *   1 STROBE  2 1A  3 1Y  4 GND  5 K (suppression diode common)  6 2Y  7 2A  8 VCC
 *
 * Each driver is an OR gate driving an NPN output transistor (p. 3-94 logic drawing): the output
 * sinks ("0" output, Von 0.35 V typ / 0.5 V max at 150 mA, 0.5 / 0.7 V at 300 mA) only while both
 * its input and STROBE are low (0.8 V and below); either input high (2.0 V and up) turns it off
 * (Ioff 100 uA max at 80 V). STROBE is common to both drivers. Each output has a transient
 * suppression diode to pin 5 (Vf 1.5 V typ / 1.75 V max at 300 mA), which catches an inductive
 * load's kick when the output turns off.
 *
 * As modelled: VCC and GND powered, the outputs pull low (S_STRONG) or let go; unpowered, they let
 * go (no base drive). DTL/TTL inputs: an open input reads high, which turns the output off [?, the
 * data sheet gives no open-input level]. Pin 5 pulled low (a short) drags both outputs low through
 * the diodes, at S_RES. A conducting output that turns off while pin 5 is not held high (the clamp
 * path open) counts an unclamped inductive kick (udn5713m_kicks): the data sheet's 80 V sustaining
 * rating is all that is left; the breakdown itself is not modelled. Delays (200/300 ns typ, 500/
 * 750 ns max) are not modelled, as for the other chip blocks. */
#ifndef BLOCKS_UDN5713M_H
#define BLOCKS_UDN5713M_H

#include <stdint.h>
#include "graph/block.h"

enum { UDN_STROBE = 1, UDN_1A = 2, UDN_1Y = 3, UDN_GND = 4, UDN_K = 5, UDN_2Y = 6, UDN_2A = 7, UDN_VCC = 8 };

extern const block_class_t UDN5713M_BLOCK;
extern const char UDN5713M_PIN_LIST[];
block_t *udn5713m_create(void);
uint32_t udn5713m_kicks(const block_t *b);

#endif
