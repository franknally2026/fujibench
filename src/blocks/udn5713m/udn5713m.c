/* udn5713m.c - dual OR peripheral driver with suppression diodes: see udn5713m.h. */
#include "udn5713m.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#include "links/chip_pins.h"
#include "graph/state.h"

const char UDN5713M_PIN_LIST[] = "STROBE:T 1A:T 1Y:O GND:P K:- 2Y:O 2A:T VCC:P";

typedef struct {
    block_t  blk;
    port_t   pins;
    /* ---- saved from here ---- */
    bool     on[2];             /* each output transistor conducting */
    uint32_t kicks;
} udn_t;

static const int ins[2] = { UDN_1A, UDN_2A }, outs[2] = { UDN_1Y, UDN_2Y };

/* A TTL-compatible input: open reads high. */
static bool high(const port_t *p, int pin) { return DRV_STRENGTH(p->in[pin]) == S_Z || DRV_LEVEL(p->in[pin]); }

static void udn_settle(block_t *b) {
    udn_t *u = b->self;
    port_t *p = &u->pins;
    /* both supply pins connected (chip_powered takes an open GND pin as ground) */
    bool powered = DRV_STRENGTH(p->in[UDN_VCC]) >= S_STRONG && DRV_LEVEL(p->in[UDN_VCC]) &&
                   DRV_STRENGTH(p->in[UDN_GND]) >= S_STRONG && !DRV_LEVEL(p->in[UDN_GND]);
    /* the diode common held up (R56 to +12 V on the 1050) */
    bool clamp = DRV_STRENGTH(p->in[UDN_K]) >= S_RES && DRV_LEVEL(p->in[UDN_K]);
    bool k_low = DRV_STRENGTH(p->in[UDN_K]) >= S_RES && !DRV_LEVEL(p->in[UDN_K]);
    for (int i = 0; i < 2; i++) {
        bool on = powered && !high(p, UDN_STROBE) && !high(p, ins[i]);
        if (u->on[i] && !on && !clamp) u->kicks++;
        u->on[i] = on;
        p->out[outs[i]] = on ? DRV_LO : k_low ? DRIVE(S_RES, 0) : DRV_Z;
    }
    p->out[UDN_STROBE] = p->out[UDN_1A] = p->out[UDN_2A] = DRV_Z;
    p->out[UDN_GND] = p->out[UDN_VCC] = p->out[UDN_K] = DRV_Z;
}

uint32_t udn5713m_kicks(const block_t *b) { return ((const udn_t *)b->self)->kicks; }

block_t *udn5713m_create(void) {
    udn_t *u = calloc(1, sizeof *u);
    if (!u) return NULL;
    u->blk.cls = &UDN5713M_BLOCK;
    u->blk.self = u;
    snprintf(u->blk.name, sizeof u->blk.name, "UDN5713M");
    if (!port_init_wires(&u->pins, &u->blk, "PINS", "pins-dip8", 8)) { free(u); return NULL; }
    u->blk.ports = &u->pins;
    u->blk.nports = 1;
    return &u->blk;
}

static void udn_destroy(block_t *b) {
    udn_t *u = b->self;
    port_free(&u->pins);
    free(u);
}

static void udn_save(block_t *b, state_out_t *o) {
    udn_t *u = b->self;
    state_put_struct(o, "UDN5713M", u, offsetof(udn_t, on), sizeof *u, NULL, 0);
}
static const char *udn_load(block_t *b, state_in_t *in) {
    udn_t *u = b->self;
    state_get_struct(in, "UDN5713M", u, offsetof(udn_t, on), sizeof *u, NULL, 0);
    return NULL;
}

const block_class_t UDN5713M_BLOCK = {
    .type = "udn5713m", .title = "UDN-5713M dual OR power driver",
    .create = udn5713m_create, .destroy = udn_destroy, .settle = udn_settle,
    .state_version = 1, .save = udn_save, .load = udn_load,
};
