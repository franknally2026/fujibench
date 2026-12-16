/* ua733.h - the uA733 (MC1733, LM733) differential video amplifier as a block: the 14-pin DIP.
 * The model is chips/vidamp.h (shared with blocks/ne592): what each pin puts out and
 * reads, the gain, the limits and the sources.
 *
 *   1 IN+  2 NC  3 G2A  4 G1A  5 VCC-  6 NC  7 OUT+  8 OUT-  9 NC  10 VCC+  11 G1B  12 G2B  13 NC  14 IN-
 *   (TI SLFS027B, uA733C, p.1)
 *
 * A board puts this part's runs into its circuits with VIDAMP_RO_OHMS behind each output (pins 7,
 * 8) and vidamp_re_ohms(&VIDAMP_UA733) behind each emitter (pins 4, 11), and presents on pins 4 and
 * 11 the current then drawn out of each (a run marked sum), on every other analog pin its net's
 * voltage. */
#ifndef BLOCKS_UA733_H
#define BLOCKS_UA733_H

#include "graph/block.h"
#include "chips/vidamp.h"

extern const block_class_t UA733_BLOCK;
extern const char UA733_PIN_LIST[];
block_t *ua733_create(void);

#endif
