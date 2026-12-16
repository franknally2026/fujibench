/* atari_9vac.c - Atari's 9 V AC wall transformer: see atari_9vac.h. */
#include "atari_9vac.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "graph/state.h"
#include "links/ac_power_9v.h"
#include "links/chip_pins.h"

#define TWO_PI 6.283185307179586
#define SAMPLE_PS ((ps_t)(1e12 / ATARI_9VAC_RATE + 0.5))        /* 25 000 000 ps */

enum { FAULT_NONE, FAULT_OPEN, FAULT_LOW };

typedef struct {
    block_t       blk;
    port_t        plug;
    ac9v_source_t src;
    /* saved from here on */
    bool   mains;
    int    fault;
    double hz, vac, va, v_open, low_ratio;
} xfmr_t;

static bool live(const xfmr_t *x) { return x->mains && x->fault != FAULT_OPEN; }

static double emf_rms(const xfmr_t *x) { return x->fault == FAULT_LOW ? x->v_open * x->low_ratio : x->v_open; }

/* The winding's resistance from its two load-line points (see the header). */
static void work_out(xfmr_t *x) {
    double rated_a = x->va / x->vac;
    x->src.r_ohm = (x->v_open - x->vac) / rated_a;   /* the same with fault=low-output: not known */
}

/* Levels and the run around time `now` (AC9V_SPAN samples each side). */
static void drive(xfmr_t *x, ps_t now) {
    port_t *p = &x->plug;
    if (!live(x)) {
        p->out[AC9V_PIN] = p->out[AC9V_SLEEVE] = DRV_Z;
        pin_drive_no_samples(p, AC9V_PIN);
        return;
    }
    p->out[AC9V_PIN] = DRIVE(S_SUPPLY, 1);
    p->out[AC9V_SLEEVE] = DRIVE(S_SUPPLY, 0);
    ps_t back = (ps_t)AC9V_SPAN * SAMPLE_PS;
    ps_t at = now >= back ? now - back : 0;
    int n = 2 * AC9V_SPAN;
    float v[2 * AC9V_SPAN];
    double peak = emf_rms(x) * sqrt(2.0);
    for (int i = 0; i < n; i++) {
        double t = (double)(at + (ps_t)i * SAMPLE_PS) * 1e-12;
        v[i] = (float)(peak * sin(TWO_PI * x->hz * t));
    }
    pin_drive_samples(p, AC9V_PIN, v, n, ATARI_9VAC_RATE, at);
}

static ps_t xfmr_step(block_t *b) {
    xfmr_t *x = b->self;
    ps_t next = b->now + (ps_t)AC9V_SPAN * SAMPLE_PS;
    drive(x, next);
    return next;
}

static void xfmr_power(block_t *b, bool on) {
    xfmr_t *x = b->self;
    x->mains = on;
    drive(x, b->now);
}

static const char *num(const char *value, double lo, double hi, double *to) {
    char *end;
    double v = strtod(value, &end);
    if (end == value || *end || !(v >= lo && v <= hi)) return "out of range";
    *to = v;
    return NULL;
}

static const char *xfmr_set(block_t *b, const char *key, const char *value) {
    xfmr_t *x = b->self;
    const char *why = NULL;
    if (!strcmp(key, "mains")) {
        if (!strcmp(value, "on")) x->mains = true;
        else if (!strcmp(value, "off")) x->mains = false;
        else return "on or off";
    } else if (!strcmp(key, "hz")) {
        if (!strcmp(value, "60")) x->hz = 60;
        else if (!strcmp(value, "50")) x->hz = 50;
        else return "60 or 50";
    } else if (!strcmp(key, "fault")) {
        if (!strcmp(value, "none")) x->fault = FAULT_NONE;
        else if (!strcmp(value, "open-winding")) x->fault = FAULT_OPEN;
        else if (!strcmp(value, "low-output")) x->fault = FAULT_LOW;
        else return "none, open-winding or low-output";
    } else if (!strcmp(key, "vac")) {
        double v;
        if ((why = num(value, 1, 30, &v))) return why;
        if (v >= x->v_open) return "vac must be below v_open";
        x->vac = v;
    } else if (!strcmp(key, "v_open")) {
        double v;
        if ((why = num(value, 1, 40, &v))) return why;
        if (v <= x->vac) return "v_open must be above vac";
        x->v_open = v;
    } else if (!strcmp(key, "va")) {
        if ((why = num(value, 1, 500, &x->va))) return why;
    } else if (!strcmp(key, "low_ratio")) {
        if ((why = num(value, 0, 1, &x->low_ratio))) return why;
    } else {
        return "mains, hz, vac, va, v_open, fault or low_ratio";
    }
    work_out(x);
    drive(x, b->now);
    return NULL;
}

static void put_num(void (*put)(void *, const char *, const char *), void *ctx, const char *key, double v) {
    char s[32];
    snprintf(s, sizeof s, "%g", v);
    put(ctx, key, s);
}

static void xfmr_params(block_t *b, void (*put)(void *ctx, const char *key, const char *value), void *ctx) {
    const xfmr_t *x = b->self;
    static const char *const faults[] = { "none", "open-winding", "low-output" };
    put(ctx, "mains", x->mains ? "on" : "off");
    put(ctx, "hz", x->hz == 50 ? "50" : "60");
    put_num(put, ctx, "vac", x->vac);
    put_num(put, ctx, "va", x->va);
    put_num(put, ctx, "v_open", x->v_open);
    put(ctx, "fault", faults[x->fault]);
    put_num(put, ctx, "low_ratio", x->low_ratio);
}

block_t *atari_9vac_create(void) {
    xfmr_t *x = calloc(1, sizeof *x);
    if (!x) return NULL;
    x->blk.cls = &ATARI_9VAC_BLOCK;
    x->blk.self = x;
    snprintf(x->blk.name, sizeof x->blk.name, "9 V AC adapter");
    if (!port_init_wires(&x->plug, &x->blk, "PLUG", AC9V_FAMILY, AC9V_PINS) || !port_init_runs(&x->plug)) {
        port_free(&x->plug);
        free(x);
        return NULL;
    }
    x->plug.parts = &x->src;
    x->mains = true;
    x->fault = FAULT_NONE;
    x->hz = 60;
    x->vac = 9.0;
    x->va = 31;
    x->v_open = 12.0;
    x->low_ratio = 0.5;
    work_out(x);
    drive(x, 0);
    x->blk.ports = &x->plug;
    x->blk.nports = 1;
    return &x->blk;
}

static void xfmr_destroy(block_t *b) {
    xfmr_t *x = b->self;
    port_free(&x->plug);
    free(x);
}

/* ---- save states: the wall plug, its ratings and its fault ---- */
static void xfmr_save(block_t *b, state_out_t *o) {
    state_put_struct(o, "9 V AC adapter", b->self, offsetof(xfmr_t, mains), sizeof(xfmr_t), NULL, 0);
}

static const char *xfmr_load(block_t *b, state_in_t *in) {
    xfmr_t *x = b->self;
    state_get_struct(in, "9 V AC adapter", x, offsetof(xfmr_t, mains), sizeof(xfmr_t), NULL, 0);
    work_out(x);
    drive(x, b->now);
    return NULL;
}

const block_class_t ATARI_9VAC_BLOCK = {
    .type = "atari-9vac-adapter", .title = "Atari 9 V AC adapter (C017945)",
    .create = atari_9vac_create, .destroy = xfmr_destroy, .power = xfmr_power, .step = xfmr_step,
    .set = xfmr_set, .params = xfmr_params,
    .state_version = 1, .save = xfmr_save, .load = xfmr_load,
};
