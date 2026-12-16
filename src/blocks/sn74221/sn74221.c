/* sn74221.c - dual monostable multivibrator: see sn74221.h. */
#include "sn74221.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#include "links/chip_pins.h"
#include "graph/state.h"

const char SN74221_PIN_LIST[] =
    "1A:T 1B:T /1CLR:T /1Q:O 2Q:O 2CEXT:- 2RC:- GND:P 2A:T 2B:T /2CLR:T /2Q:O 1Q:O 1CEXT:- 1RC:- VCC:P";

enum { P_GND = 8, P_VCC = 16 };
/* A, B, /CLR, Q, /Q, Cext, Rext/Cext */
static const int secs[2][7] = { { 1, 2, 3, 13, 4, 14, 15 }, { 9, 10, 11, 5, 12, 6, 7 } };

typedef struct {
    bool  q;            /* the pulse is on */
    bool  a, b, clr;    /* the inputs as last seen */
    bool  armed;        /* the latch that lets /CLR rising trigger */
    ps_t  t_trig;       /* when the pulse started */
    ps_t  clamp_at;     /* the settle that ended the last pulse: the clamp holds at that time */
    bool  clamped;
} sec_t;

typedef struct {
    block_t blk;
    port_t  pins;
    bool    on;
    sec_t   s[2];
} os_t;

static double last(const pin_run_t *r) { return r && r->n ? r->v[r->n - 1] : NAN; }

static void put(port_t *p, int k, double v, ps_t now) {
    float f = (float)v;
    pin_drive_samples(p, k, &f, 1, 1e9, now);
    p->run[k].sum = 0;
}

static void os_settle(block_t *b) {
    os_t *o = b->self;
    port_t *p = &o->pins;
    ps_t now = b->now;
    if (!chip_powered(p, P_VCC, P_GND)) {
        chip_release(p);
        for (int k = 1; k <= p->npins; k++) pin_drive_no_samples(p, k);
        o->on = false;
        return;
    }
    if (!o->on) {
        o->on = true;
        for (int i = 0; i < 2; i++) {
            sec_t *s = &o->s[i];
            s->q = false;
            s->clamped = false;
            s->a = chip_in(p, secs[i][0]);
            s->b = chip_in(p, secs[i][1]);
            s->clr = chip_in(p, secs[i][2]);
            s->armed = s->clr && (s->a || !s->b);
        }
    }
    double vcc = last(port_in_run(p, P_VCC));
    if (isnan(vcc)) vcc = 5.0;
    for (int i = 0; i < 2; i++) {
        const int *k = secs[i];
        sec_t *s = &o->s[i];
        bool a = chip_in(p, k[0]), bb = chip_in(p, k[1]), clr = chip_in(p, k[2]);
        bool trig = false;
        if (clr) {
            if (!a && bb && !s->b) trig = true;                 /* B rising, A low */
            if (s->a && !a && bb) trig = true;                  /* A falling, B high */
            if (!s->clr && !a && bb && s->armed) trig = true;   /* /CLR rising, latch set */
        }
        if (clr && (a || !bb)) s->armed = true;
        bool end = false;
        if (!clr) {
            if (s->q) end = true;
        } else if (trig && !s->q) {
            s->q = true;
            s->t_trig = now;
            s->armed = false;
            s->clamped = false;
        } else if (s->q && now - s->t_trig >= SN74221_TW_MIN) {
            const pin_run_t *r = port_in_run(p, k[6]);
            if (r && r->at >= s->t_trig && last(r) >= vcc / 2) end = true;
        }
        if (end) {
            s->q = false;
            s->clamped = true;
            s->clamp_at = now;
        }
        if (s->clamped && now > s->clamp_at) {
            /* the clamp lets go once the capacitor is back at 0 V: the Rext/Cext pin's voltage
             * less the Cext pin's, both as presented since the pulse ended */
            const pin_run_t *rr = port_in_run(p, k[6]), *rc = port_in_run(p, k[5]);
            if (!rr || !rc || (rr->at > s->clamp_at && fabs(last(rr) - last(rc)) <= SN74221_V_DONE)) s->clamped = false;
        }
        s->a = a; s->b = bb; s->clr = clr;

        chip_bit(p, k[3], s->q);
        chip_bit(p, k[4], !s->q);
        put(p, k[5], s->q ? 0.0 : vcc, now);
        if (s->clamped) put(p, k[6], vcc, now);
        else pin_drive_no_samples(p, k[6]);
    }
}

block_t *sn74221_create(void) {
    os_t *o = calloc(1, sizeof *o);
    if (!o) return NULL;
    o->blk.cls = &SN74221_BLOCK;
    o->blk.self = o;
    snprintf(o->blk.name, sizeof o->blk.name, "74LS221");
    if (!port_init_wires(&o->pins, &o->blk, "PINS", "pins-dip16", 16) || !port_init_runs(&o->pins)) {
        port_free(&o->pins);
        free(o);
        return NULL;
    }
    o->blk.ports = &o->pins;
    o->blk.nports = 1;
    return &o->blk;
}

static void os_destroy(block_t *b) {
    os_t *o = b->self;
    port_free(&o->pins);
    free(o);
}

/* Save states: whether it is powered and each section's pulse, inputs and latch. The timing
 * capacitors' charge is the board's, in its own circuit. */
static void os_save(block_t *b, state_out_t *o) {
    state_put_struct(o, "74LS221", b->self, offsetof(os_t, on), sizeof(os_t), NULL, 0);
}

static const char *os_load(block_t *b, state_in_t *in) {
    state_get_struct(in, "74LS221", b->self, offsetof(os_t, on), sizeof(os_t), NULL, 0);
    return NULL;
}

const block_class_t SN74221_BLOCK = {
    .type = "sn74221", .title = "74LS221 dual one-shot",
    .create = sn74221_create, .destroy = os_destroy, .settle = os_settle,
    .state_version = 1, .save = os_save, .load = os_load,
};
