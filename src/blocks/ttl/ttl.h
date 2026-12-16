/* ttl.h - small logic chips in 14 pin packages, as blocks. The kind is the block's parameter.
 *
 *   TTL_74LS08  quad 2-input AND
 *   TTL_74LS06  hex inverter, open collector outputs
 *   TTL_74LS14  hex Schmitt-trigger inverter
 *   TTL_CD4066  quad bilateral switch: each switch joins its two pins while its control is high
 *   TTL_74LS86  quad 2-input exclusive OR, the 74LS08's pinout (as IC_74LS86 in chips/ic_models_a2.c)
 *
 * Pinouts are TI's (CD4066B: switch A pins 1/2 control 13, B 4/3 control 5, C 8/9 control 6,
 * D 11/10 control 12). Pin 7 is ground and pin 14 the supply. */
#ifndef BLOCKS_TTL_H
#define BLOCKS_TTL_H

#include "graph/block.h"

enum { TTL_74LS08, TTL_74LS06, TTL_74LS14, TTL_CD4066, TTL_74LS86 };
extern const block_class_t TTL_BLOCK;
extern const char TTL_74LS08_PIN_LIST[], TTL_74LS06_PIN_LIST[], TTL_74LS14_PIN_LIST[], TTL_CD4066_PIN_LIST[],
    TTL_74LS86_PIN_LIST[];
block_t *ttl_create(int kind);

#endif
