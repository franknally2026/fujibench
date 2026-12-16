/* ua733.c - video amplifier block: see ua733.h and chips/vidamp.h. */
#include "ua733.h"

#include <stdio.h>
#include <stdlib.h>

#include "links/chip_pins.h"
#include "graph/state.h"

const char UA733_PIN_LIST[] = "IN+:- NC:- G2A:- G1A:- VCC-:- NC:- OUT+:- OUT-:- NC:- VCC+:- G1B:- G2B:- NC:- IN-:-";

typedef struct {
    block_t blk;
    port_t  pins;
} amp_t;

static void amp_settle(block_t *b) {
    amp_t *a = b->self;
    vidamp_settle(&a->pins, &VIDAMP_UA733, b->now);
}

block_t *ua733_create(void) {
    amp_t *a = calloc(1, sizeof *a);
    if (!a) return NULL;
    a->blk.cls = &UA733_BLOCK;
    a->blk.self = a;
    snprintf(a->blk.name, sizeof a->blk.name, "733");
    if (!port_init_wires(&a->pins, &a->blk, "PINS", "pins-dip14", 14) || !port_init_runs(&a->pins)) {
        port_free(&a->pins);
        free(a);
        return NULL;
    }
    a->blk.ports = &a->pins;
    a->blk.nports = 1;
    return &a->blk;
}

static void amp_destroy(block_t *b) {
    amp_t *a = b->self;
    port_free(&a->pins);
    free(a);
}

/* Save states: the amplifier keeps nothing of its own; its pins are saved with its port. */
static void amp_save(block_t *b, state_out_t *o) { (void)b; (void)o; }
static const char *amp_load(block_t *b, state_in_t *in) { (void)b; (void)in; return NULL; }

const block_class_t UA733_BLOCK = {
    .type = "ua733", .title = "uA733 video amplifier",
    .create = ua733_create, .destroy = amp_destroy, .settle = amp_settle,
    .state_version = 1, .save = amp_save, .load = amp_load,
};
