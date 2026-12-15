/* lm2917.c - frequency-to-voltage converter: see lm2917.h. */
#include "lm2917.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#include "links/chip_pins.h"
#include "graph/state.h"

const char LM2917_PIN_LIST[] = "TACH+:- CP1:- CP2:- IN+:- EMIT:- NC:- NC:- COL:- V+:- IN-:- TACH-:- GND:P NC:- NC:-";

enum { P_TP = 1, P_CP1, P_CP2, P_INP, P_EMIT, P_COL = 8, P_VP, P_INN, P_TN, P_GND };

#define V_ON      3.0           /* ASSUMPTION: below this V+ nothing but the supply draw works */
#define VZ0       7.495         /* the shunt regulator's knee: 7.56 V at 470 ohm from 12 V, p.6 */
#define RZ        10.5          /* its series resistance, typical, p.6 */
#define TAU_Z     20e-6         /* ASSUMPTION: the regulator follows its current with this lag */
#define VTH       0.015         /* tach comparator: hysteresis 30 mV, fig. 10 / p.6 */
#define VBE       0.7           /* VOH = 0.75 Vcc - 1 Vbe, VOL = 0.25 Vcc - 1 Vbe (p.6 note 2) */
#define CP2_HEAD  1.0           /* ASSUMPTION: pin 3 sources up to Vcc - 1 V */
#define A0        2e5           /* op amp gain, 200 V/mV typical */
#define WU        1e4           /* ASSUMPTION: unity-gain frequency, rad/s (see lm2917.h) */
#define CM_HEAD   1.5           /* op amp inputs: 0 to Vcc - 1.5 V */
#define I_BIAS    50e-9         /* op amp input bias, typical */
#define VE_HEAD   1.35          /* fig. 11: Vcc - Vemitter at no load (LM2917, 470 ohm, 25 C) */
#define RE_OUT    22.0          /*          and its rise with source current */
#define ALPHA     0.99          /* ASSUMPTION: the output transistor's beta 100 */
#define VSAT0     0.05          /* fig. 12 (25 C): 0.15 V at 5 mA, 0.45 V at 20 mA, 1.0 V at 50 mA */
#define RSAT      19.0

typedef struct {
    block_t blk;
    port_t  pins;
    /* from here on: saved */
    bool    on;
    ps_t    last;               /* the end of the last step */
    double  dt;                 /* the last step's length, taken for the next one, s */
    bool    zener;              /* the shunt regulator conducts: pin 9 is a voltage */
    double  ishunt;             /* its current, as followed */
    double  v9;                 /* pin 9 as last seen or held */
    double  iout;               /* what the chip sources out of its other pins over this step */
    bool    comp;               /* the tach comparator's output */
    bool    have_comp;
    int     pump;               /* +1 charging pin 2 toward VOH, -1 toward VOL, 0 holding */
    double  q2;                 /* the charge pin 2 put out over this step (signed) */
    double  v2;                 /* pin 2 as read at the start of this step */
    double  dvdq;               /* pin 2's volts per coulomb, as the last step showed */
    double  vo;                 /* the op amp's output: the voltage it holds the emitter at */
    bool    sat;                /* the output transistor is saturated: pin 8 is a voltage */
} f2v_t;

static double run_last(const pin_run_t *r) { return r && r->n ? r->v[r->n - 1] : NAN; }
static double run_avg(const pin_run_t *r) {
    if (!r || !r->n) return NAN;
    double s = 0;
    for (int i = 0; i < r->n; i++) s += r->v[i];
    return s / r->n;
}
/* The voltage the board presents on pin k (NAN: none). */
static double pin_v(const port_t *p, int k) {
    const pin_run_t *r = port_in_run(p, k);
    return r && !r->sum ? run_last(r) : NAN;
}
/* The current the board's parts push into the net of pin k, over the last step (NAN: none). */
static double pin_i(const port_t *p, int k) {
    const pin_run_t *r = port_in_run(p, k);
    return r && r->sum ? run_avg(r) : NAN;
}
/* An input's voltage: its run, or its level where the net has none (a ground or supply net). */
static double pin_in(const port_t *p, int k, double vcc) {
    double v = pin_v(p, k);
    if (!isnan(v)) return v;
    if (DRV_STRENGTH(p->in[k]) == S_Z) return NAN;
    return DRV_LEVEL(p->in[k]) ? vcc : 0.0;
}

static void put_v(f2v_t *t, int k, double v) {
    float x = (float)v;
    pin_drive_samples(&t->pins, k, &x, 1, 1.0 / t->dt, t->blk.now);
    t->pins.run[k].sum = 0;
    t->pins.out[k] = DRV_Z;
}
static void put_i(f2v_t *t, int k, double i) {
    float x = (float)i;
    pin_drive_samples(&t->pins, k, &x, 1, 1.0 / t->dt, t->blk.now);
    t->pins.run[k].sum = 1;
    t->pins.out[k] = DRV_Z;
}

/* Supply current, fig. 3 at 25 C (3.0 mA at 6 V, +0.105 mA/V). */
static double supply_i(double v) {
    if (v <= 0) return 0;
    if (v < 6.0) return 3.0e-3 * v / 6.0;
    return 3.0e-3 + 0.105e-3 * (v - 6.0);
}
/* Charge pump current, fig. 7 at 25 C. */
static double pump_i(double v) {
    static const double pv[] = { 6, 12, 20, 28 }, pi[] = { 158e-6, 180e-6, 222e-6, 272e-6 };
    if (v <= pv[0]) return pi[0] * (v > 0 ? v / pv[0] : 0);
    for (int i = 1; i < 4; i++)
        if (v <= pv[i]) return pi[i - 1] + (pi[i] - pi[i - 1]) * (v - pv[i - 1]) / (pv[i] - pv[i - 1]);
    return pi[3];
}

static void off(f2v_t *t, double v9) {
    port_t *p = &t->pins;
    chip_release(p);
    for (int k = 1; k <= p->npins; k++) pin_drive_no_samples(p, k);
    if (!isnan(v9) && v9 > 0) put_i(t, P_VP, -supply_i(v9));
    t->on = false;
    t->zener = false;
    t->ishunt = 0;
    t->have_comp = false;
    t->pump = 0;
    t->q2 = 0;
    t->dvdq = 0;
    t->vo = 0;
    t->sat = false;
    t->iout = 0;
}

static void f2v_settle(block_t *b) {
    f2v_t *t = b->self;
    port_t *p = &t->pins;
    if (t->on && b->now == t->last) return;       /* settled again within the step: nothing new */
    double dt = t->on && b->now > t->last ? (double)(b->now - t->last) * 1e-12 : 0;
    if (dt > 0) t->dt = dt;
    if (t->dt <= 0) t->dt = 1e-6;
    t->last = b->now;

    /* the supply: pin 9 is the voltage the board presents, or the one the regulator holds */
    bool ground = DRV_STRENGTH(p->in[P_GND]) > S_Z && !DRV_LEVEL(p->in[P_GND]);
    double v9, iin = NAN;
    if (t->on && t->zener) {
        iin = pin_i(p, P_VP);
        v9 = t->v9;
        if (isnan(iin)) {                       /* nothing reports a current: nothing holds it */
            t->zener = false;
            v9 = pin_v(p, P_VP);
        }
    } else {
        v9 = pin_v(p, P_VP);
    }
    if (!ground || isnan(v9) || v9 < V_ON) { off(t, ground ? v9 : NAN); return; }
    if (!t->on) {                                /* coming up */
        t->on = true;
        t->zener = false;
        t->have_comp = false;
        t->pump = 0;
        t->q2 = 0;
        t->dvdq = 0;
        t->vo = 0;
        t->sat = false;
    }
    double is = supply_i(v9);
    if (t->zener) {
        /* followed with its lag, so that the current the board's decoupling capacitor takes as
         * the held voltage moves does not throw the regulator in and out */
        double ish = iin - is - t->iout;
        double a = dt > 0 ? 1 - exp(-dt / TAU_Z) : 0;
        t->ishunt += (ish - t->ishunt) * a;
        if (t->ishunt < 0) {                     /* the board no longer feeds the shunt */
            t->zener = false;
            t->ishunt = 0;
        } else {
            v9 = VZ0 + RZ * t->ishunt;
        }
    } else if (v9 > VZ0) {
        t->zener = true;
        t->ishunt = 0;
        v9 = VZ0;
    }
    t->v9 = v9;
    double iout = 0;

    /* the tachometer comparator */
    double v1 = pin_in(p, P_TP, v9), v11 = pin_in(p, P_TN, v9);
    if (!isnan(v1) && !isnan(v11)) {
        double vin = v1 - v11;
        bool edge = false;
        if (!t->have_comp) { t->comp = vin > 0; t->have_comp = true; }
        else if (!t->comp && vin > VTH) { t->comp = true; edge = true; }
        else if (t->comp && vin < -VTH) { t->comp = false; edge = true; }
        if (edge) t->pump = t->comp ? 1 : -1;
    }

    /* the charge pump: pin 2 toward its level, pin 3 the same current */
    double v2 = pin_v(p, P_CP1), v3 = pin_v(p, P_CP2);
    double i2 = 0, i3 = 0;
    if (!isnan(v2)) {
        if (fabs(t->q2) > 1e-13 && !isnan(t->v2)) {
            double k = (v2 - t->v2) / t->q2;
            if (k > 0) t->dvdq = k;
        }
        double vtarget = t->pump > 0 ? 0.75 * v9 - VBE : 0.25 * v9 - VBE;
        double dv = vtarget - v2;
        if (t->pump != 0 && dv * t->pump > 0) {
            double q = pump_i(v9) * t->dt;
            if (t->dvdq > 0 && fabs(dv) / t->dvdq < q) q = fabs(dv) / t->dvdq;
            i2 = t->pump * q / t->dt;
            i3 = q / t->dt;
        } else {
            t->pump = 0;
        }
        t->v2 = v2;
    } else {                                     /* nothing on pin 2: no capacitor to pump */
        t->v2 = NAN;
        t->pump = 0;
    }
    t->q2 = i2 * t->dt;
    if (!isnan(v3) && v3 > v9 - CP2_HEAD) i3 = 0;
    put_i(t, P_CP1, i2);
    put_i(t, P_CP2, i3);
    iout += (i2 > 0 ? i2 : 0) + i3;

    /* the op amp */
    double cm = v9 - CM_HEAD;
    double vp = pin_v(p, P_INP), vn = pin_v(p, P_INN);
    put_i(t, P_INP, I_BIAS);
    put_i(t, P_INN, I_BIAS);
    iout += 2 * I_BIAS;
    double ie = 0;
    double r5 = pin_i(p, P_EMIT);
    if (t->vo > 0 && !isnan(r5) && r5 < 0) ie = -r5;
    if (!isnan(vp) && !isnan(vn)) {
        vp = fmin(fmax(vp, 0), cm);
        vn = fmin(fmax(vn, 0), cm);
        double target = A0 * (vp - vn), wp = WU / A0;
        t->vo = target + (t->vo - target) * exp(-wp * (dt > 0 ? dt : 0));
    }
    double vmax = v9 - VE_HEAD - RE_OUT * ie;
    if (t->vo > vmax) t->vo = vmax;
    if (t->vo < -0.1) t->vo = -0.1;              /* the output's own limit below the emitter */

    /* the output transistor */
    if (t->vo > 0) put_v(t, P_EMIT, t->vo);
    else { pin_drive_no_samples(p, P_EMIT); ie = 0; }
    iout += ie / 100.0;                          /* the base drive, from V+ (beta 100) */
    double icmax = ALPHA * ie;
    if (t->sat) {
        double iext = pin_i(p, P_COL);
        if (isnan(iext) || iext > icmax || t->vo <= 0) t->sat = false;
        else put_v(t, P_COL, t->vo + VSAT0 + RSAT * (iext > 0 ? iext : 0));
    } else {
        double v8 = pin_v(p, P_COL);
        if (icmax > 0 && !isnan(v8) && v8 < t->vo + VSAT0 + RSAT * icmax) {
            t->sat = true;
            put_v(t, P_COL, t->vo + VSAT0 + RSAT * icmax);
        }
    }
    if (!t->sat) put_i(t, P_COL, -icmax);

    /* the supply pin: a voltage while the regulator holds it, else the chip's whole draw */
    t->iout = iout;
    if (t->zener) put_v(t, P_VP, v9);
    else put_i(t, P_VP, -(is + iout));
    for (int k = 1; k <= p->npins; k++) p->out[k] = DRV_Z;
}

block_t *lm2917_create(void) {
    f2v_t *t = calloc(1, sizeof *t);
    if (!t) return NULL;
    t->blk.cls = &LM2917_BLOCK;
    t->blk.self = t;
    snprintf(t->blk.name, sizeof t->blk.name, "LM2917");
    if (!port_init_wires(&t->pins, &t->blk, "PINS", "pins-dip14", 14) || !port_init_runs(&t->pins)) {
        port_free(&t->pins);
        free(t);
        return NULL;
    }
    t->blk.ports = &t->pins;
    t->blk.nports = 1;
    t->v2 = NAN;
    return &t->blk;
}

static void f2v_destroy(block_t *b) {
    f2v_t *t = b->self;
    port_free(&t->pins);
    free(t);
}

/* Save states: whether it runs, its last step, the regulator, the comparator, the pump and what
 * it learnt of pin 2, the op amp's output and the output transistor's state. The capacitors on
 * its pins are the board's. */
static void f2v_save(block_t *b, state_out_t *o) {
    state_put_struct(o, "LM2917", b->self, offsetof(f2v_t, on), sizeof(f2v_t), NULL, 0);
}

static const char *f2v_load(block_t *b, state_in_t *in) {
    state_get_struct(in, "LM2917", b->self, offsetof(f2v_t, on), sizeof(f2v_t), NULL, 0);
    return NULL;
}

const block_class_t LM2917_BLOCK = {
    .type = "lm2917", .title = "LM2917 frequency to voltage converter",
    .create = lm2917_create, .destroy = f2v_destroy, .settle = f2v_settle,
    .state_version = 1, .save = f2v_save, .load = f2v_load,
};
