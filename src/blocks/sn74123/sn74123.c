/* sn74123.c - dual retriggerable monostable multivibrator: see sn74123.h. */
#include "sn74123.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#include "links/chip_pins.h"
#include "graph/state.h"

const char SN74123_PIN_LIST[] =
    "1A:T 1B:T /1CLR:T /1Q:O 2Q:O 2CEXT:- 2RC:- GND:P 2A:T 2B:T /2CLR:T /2Q:O 1Q:O 1CEXT:- 1RC:- VCC:P";

enum { P_GND = 8, P_VCC = 16 };
/* A, B, /CLR, Q, /Q, Cext, Rext/Cext */
static const int secs[2][7] = { { 1, 2, 3, 13, 4, 14, 15 }, { 9, 10, 11, 5, 12, 6, 7 } };

enum { IDLE, DISCHARGE, TIMING };

typedef struct {
    bool  q;
    int   phase;
    bool  a, b, clr;    /* the inputs as last seen */
    ps_t  t_trig;       /* when the output pulse started */
    ps_t  t_mark;       /* when the discharge, or the charging, began */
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
        /* the Cext pins are the ground lead's, powered or not */
        if (!DRV_LEVEL(p->in[P_GND])) { put(p, 14, 0.0, now); put(p, 6, 0.0, now); }
        o->on = false;
        return;
    }
    if (!o->on) {
        o->on = true;
        for (int i = 0; i < 2; i++) {
            sec_t *s = &o->s[i];
            s->q = false;
            s->phase = IDLE;
            s->a = chip_in(p, secs[i][0]);
            s->b = chip_in(p, secs[i][1]);
            s->clr = chip_in(p, secs[i][2]);
        }
    }
    double vcc = last(port_in_run(p, P_VCC));
    if (isnan(vcc)) vcc = 5.0;
    double vth = vcc * (1.0 - exp(-SN74123_K));
    for (int i = 0; i < 2; i++) {
        const int *k = secs[i];
        sec_t *s = &o->s[i];
        bool a = chip_in(p, k[0]), bb = chip_in(p, k[1]), clr = chip_in(p, k[2]);
        bool trig = false;
        if (clr) {
            if (!a && bb && !s->b) trig = true;                 /* B rising, A low */
            if (s->a && !a && bb) trig = true;                  /* A falling, B high */
            if (!s->clr && !a && bb) trig = true;               /* /CLR rising */
        }
        const pin_run_t *r = port_in_run(p, k[6]);
        if (!clr) {
            s->q = false;
            s->phase = IDLE;
        } else if (trig) {
            if (!s->q) s->t_trig = now;
            s->q = true;
            s->phase = DISCHARGE;
            s->t_mark = now;
        } else if (s->phase == DISCHARGE) {
            /* the discharge transistor holds on until the capacitor is down (the pin resistance
             * and Cext make it take a while: 0.1 uF behind a few ohms is some hundreds of ns) */
            const pin_run_t *rc = port_in_run(p, k[5]);
            double vcap = r ? last(r) - (rc ? last(rc) : 0.0) : NAN;
            if (r && r->at >= s->t_mark && vcap <= SN74123_V_DONE) { s->phase = TIMING; s->t_mark = now; }
        } else if (s->phase == TIMING && now - s->t_trig >= SN74123_TW_MIN) {
            if (r && r->at >= s->t_mark && last(r) >= vth) { s->q = false; s->phase = IDLE; }
        }
        s->a = a; s->b = bb; s->clr = clr;

        chip_bit(p, k[3], s->q);
        chip_bit(p, k[4], !s->q);
        put(p, k[5], 0.0, now);
        if (s->phase == DISCHARGE) put(p, k[6], 0.0, now);
        else pin_drive_no_samples(p, k[6]);
    }
}

block_t *sn74123_create(void) {
    os_t *o = calloc(1, sizeof *o);
    if (!o) return NULL;
    o->blk.cls = &SN74123_BLOCK;
    o->blk.self = o;
    snprintf(o->blk.name, sizeof o->blk.name, "74LS123");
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

/* Save states: whether it is powered and each section's pulse, phase and inputs. The timing
 * capacitors' charge is the board's, in its own circuit. */
static void os_save(block_t *b, state_out_t *o) {
    state_put_struct(o, "74LS123", b->self, offsetof(os_t, on), sizeof(os_t), NULL, 0);
}

static const char *os_load(block_t *b, state_in_t *in) {
    state_get_struct(in, "74LS123", b->self, offsetof(os_t, on), sizeof(os_t), NULL, 0);
    return NULL;
}

const block_class_t SN74123_BLOCK = {
    .type = "sn74123", .title = "74LS123 dual retriggerable one-shot",
    .create = sn74123_create, .destroy = os_destroy, .settle = os_settle,
    .state_version = 1, .save = os_save, .load = os_load,
};
