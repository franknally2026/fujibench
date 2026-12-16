/* ttl.c - small logic chips: see ttl.h. */
#include "ttl.h"

#include <stdio.h>
#include <stdlib.h>

#include "links/chip_pins.h"
#include <stddef.h>
#include "graph/state.h"

const char TTL_74LS08_PIN_LIST[] = "1A:T 1B:T 1Y:O 2A:T 2B:T 2Y:O GND:P 3Y:O 3A:T 3B:T 4Y:O 4A:T 4B:T VCC:P";
const char TTL_74LS06_PIN_LIST[] = "1A:T 1Y:O 2A:T 2Y:O 3A:T 3Y:O GND:P 4Y:O 4A:T 5Y:O 5A:T 6Y:O 6A:T VCC:P";
const char TTL_74LS14_PIN_LIST[] = "1A:T 1Y:O 2A:T 2Y:O 3A:T 3Y:O GND:P 4Y:O 4A:T 5Y:O 5A:T 6Y:O 6A:T VCC:P";
const char TTL_74LS86_PIN_LIST[] = "1A:T 1B:T 1Y:O 2A:T 2B:T 2Y:O GND:P 3Y:O 3A:T 3B:T 4Y:O 4A:T 4B:T VCC:P";
/* a switch pin is read as what the far side drives, so it is both input and output */
const char TTL_CD4066_PIN_LIST[] = "1:X 2:X 3:X 4:X CB:M CC:M VSS:P 8:X 9:X 10:X 11:X CD:M CA:M VDD:P";

static const int and_gates[4][3] = { {1, 2, 3}, {4, 5, 6}, {9, 10, 8}, {12, 13, 11} };
static const int inverters[6][2] = { {1, 2}, {3, 4}, {5, 6}, {9, 8}, {11, 10}, {13, 12} };
static const int switches[4][3] = { {1, 2, 13}, {4, 3, 5}, {8, 9, 6}, {11, 10, 12} };

typedef struct {
    block_t blk;
    port_t  pins;
    int     kind;
} ttl_t;

static ttl_t *self(const block_t *b) { return b->self; }

/* What a closed switch passes on: the far side's drive, weakened by the switch's resistance. */
static drive_t through(drive_t d) {
    if (DRV_STRENGTH(d) > S_RES) return DRIVE(S_RES, DRV_LEVEL(d));
    return d;
}

static void ttl_settle(block_t *b) {
    ttl_t *t = self(b);
    port_t *p = &t->pins;
    if (!chip_powered(p, 14, 7)) { chip_release(p); return; }
    switch (t->kind) {
    case TTL_74LS08:
        for (int i = 0; i < 4; i++) chip_bit(p, and_gates[i][2], chip_in(p, and_gates[i][0]) && chip_in(p, and_gates[i][1]));
        break;
    case TTL_74LS06:
        for (int i = 0; i < 6; i++) chip_out(p, inverters[i][1], chip_in(p, inverters[i][0]) ? DRV_LO : DRV_Z);
        break;
    case TTL_74LS14:
        for (int i = 0; i < 6; i++) chip_bit(p, inverters[i][1], !chip_in(p, inverters[i][0]));
        break;
    case TTL_74LS86:      /* same gate pins as the 74LS08 */
        for (int i = 0; i < 4; i++) chip_bit(p, and_gates[i][2], chip_in(p, and_gates[i][0]) != chip_in(p, and_gates[i][1]));
        break;
    case TTL_CD4066:
        /* a board presents a switch pin's in[] as what everything else on its net drives */
        for (int i = 0; i < 4; i++) {
            int x = switches[i][0], y = switches[i][1];
            bool on = chip_in(p, switches[i][2]);
            chip_out(p, x, on ? through(p->in[y]) : DRV_Z);
            chip_out(p, y, on ? through(p->in[x]) : DRV_Z);
        }
        break;
    }
}

block_t *ttl_create(int kind) {
    static const char *const names[] = { "74LS08", "74LS06", "74LS14", "CD4066", "74LS86" };
    ttl_t *t = calloc(1, sizeof *t);
    if (!t) return NULL;
    t->kind = kind;
    t->blk.cls = &TTL_BLOCK;
    t->blk.self = t;
    snprintf(t->blk.name, sizeof t->blk.name, "%s", names[kind]);
    if (!port_init_wires(&t->pins, &t->blk, "PINS", "pins-dip14", 14)) { free(t); return NULL; }
    t->blk.ports = &t->pins;
    t->blk.nports = 1;
    return &t->blk;
}

static block_t *create_default(void) { return ttl_create(TTL_74LS08); }

static void ttl_destroy(block_t *b) {
    ttl_t *t = self(b);
    port_free(&t->pins);
    free(t);
}

/* Save states: a logic chip keeps nothing but which chip it is. */
static void chip_save(block_t *b, state_out_t *o) {
    state_u32(o, (uint32_t)((const ttl_t *)b->self)->kind);
}

static const char *chip_load(block_t *b, state_in_t *in) {
    uint32_t kind = state_get_u32(in);
    if (state_ok(in) && kind != (uint32_t)((const ttl_t *)b->self)->kind) return "another logic chip sits there in the state file";
    return NULL;
}

const block_class_t TTL_BLOCK = {
    .type = "ttl", .title = "Logic chip",
    .create = create_default, .destroy = ttl_destroy, .settle = ttl_settle,
    .state_version = 1, .save = chip_save, .load = chip_load,
};
