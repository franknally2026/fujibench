/* ne592.h - the NE592 differential video amplifier as a block: the 14-pin DIP.
 * The model is chips/vidamp.h (shared with blocks/ua733): what each pin puts out and
 * reads, the gain, the limits and the sources.
 *
 *   1 INPUT 2  2 NC  3 G2B  4 G1B  5 V-  6 NC  7 OUTPUT 2  8 OUTPUT 1  9 NC  10 V+  11 G1A  12 G2A
 *   13 NC  14 INPUT 1   (onsemi NE592/D Rev. 6, p.2)
 *
 * A board puts this part's runs into its circuits with VIDAMP_RO_OHMS behind each output (pins 7,
 * 8) and vidamp_re_ohms(&VIDAMP_NE592) behind each emitter (pins 4, 11), and presents on pins 4 and
 * 11 the current then drawn out of each (a run marked sum), on every other analog pin its net's
 * voltage. */
#ifndef BLOCKS_NE592_H
#define BLOCKS_NE592_H

#include "graph/block.h"
#include "chips/vidamp.h"

extern const block_class_t NE592_BLOCK;
extern const char NE592_PIN_LIST[];
block_t *ne592_create(void);

#endif
