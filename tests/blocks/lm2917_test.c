/* lm2917_test.c - the LM2917 block on its own, on a small board solved by src/analog.c, against
 * TI SNAS555D: the shunt regulator (7.56 V with 470 ohm from 12 V, p.6), Vout = Vcc f C1 R1 with
 * K = 1 and its linearity (p.6, eq. 2), the input hysteresis (+-15 mV), the op amp and output
 * transistor as a speed switch (the data sheet's own use), and an unpowered or ungrounded chip
 * putting nothing out. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "analog.h"
#include "links/chip_pins.h"
#include "blocks/lm2917/lm2917.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

#define DT 5e-6
#define TWO_PI 6.283185307179586

typedef struct {
    block_t *u;
    an_ckt_t c;
    int e_i[4], e_v5, e_i8, e_v8, e_i9, e_v9, e_tach, e_12;
    int node[15];
    pin_run_t pres[15];
    double t;
    bool dc, ground;
} bench_t;

static const int ipins[4] = { 2, 3, 4, 10 };

static void bench_init(bench_t *b) {
    memset(b, 0, sizeof *b);
    b->u = lm2917_create();
    b->ground = true;
    an_ckt_t *c = &b->c;
    an_init(c);
    c->be = true;
    b->e_12 = an_add(c, AN_V, "+12", an_node(c, "+12"), 0, 0, 12.0);
    an_add(c, AN_R, "RD", an_node(c, "+12"), an_node(c, "V9"), 0, 470);      /* RDROP, p.6 */
    an_add(c, AN_C, "CS", an_node(c, "V9"), 0, 0, 1e-6);
    b->e_tach = an_add(c, AN_V, "TACH", an_node(c, "TIN"), 0, 0, 0);
    an_add(c, AN_R, "RIN", an_node(c, "TIN"), an_node(c, "P11"), 0, 10e3);
    an_add(c, AN_C, "C1", an_node(c, "P2"), 0, 0, 0.01e-6);
    an_add(c, AN_R, "R1", an_node(c, "P3"), 0, 0, 50e3);
    an_add(c, AN_C, "C2", an_node(c, "P3"), 0, 0, 1e-6);
    an_add(c, AN_V, "REF", an_node(c, "P10"), 0, 0, 2.0);                    /* the switch point */
    an_add(c, AN_R, "RE", an_node(c, "P5"), 0, 0, 470);
    an_add(c, AN_R, "RL", an_node(c, "+12"), an_node(c, "P8"), 0, 1000);     /* collector load */
    static const char *const in[4] = { "P2", "P3", "P3", "P10" };
    for (int i = 0; i < 4; i++) b->e_i[i] = an_add(c, AN_I, "Ui", 0, an_node(c, in[i]), 0, 0);
    b->e_v5 = an_add(c, AN_V, "U5", an_node(c, "P5"), 0, 0, 0);
    b->e_i8 = an_add(c, AN_I, "U8i", 0, an_node(c, "P8"), 0, 0);
    b->e_v8 = an_add(c, AN_V, "U8v", an_node(c, "P8"), 0, 0, 0);
    b->e_i9 = an_add(c, AN_I, "U9i", 0, an_node(c, "V9"), 0, 0);
    b->e_v9 = an_add(c, AN_V, "U9v", an_node(c, "V9"), 0, 0, 0);
    c->e[b->e_v5].fault = c->e[b->e_v8].fault = c->e[b->e_v9].fault = AN_OPEN;
    b->node[2] = an_node(c, "P2"); b->node[3] = b->node[4] = an_node(c, "P3"); b->node[5] = an_node(c, "P5");
    b->node[8] = an_node(c, "P8"); b->node[9] = an_node(c, "V9"); b->node[10] = an_node(c, "P10");
    b->node[11] = an_node(c, "P11");
}

static void src(bench_t *b, int e, bool on, double v) {
    an_elem_t *x = &b->c.e[e];
    int f = on ? AN_OK : AN_OPEN;
    if (x->fault != f) { x->fault = f; an_changed(&b->c); }
    x->value = on ? v : 0;
}
static double last(const pin_run_t *p) { return p->n ? p->v[p->n - 1] : 0; }

/* One 5 us step with the tach source at v. */
static void bench_step(bench_t *b, double vtach) {
    an_ckt_t *c = &b->c;
    port_t *u = &b->u->ports[0];
    for (int i = 0; i < 4; i++) c->e[b->e_i[i]].value = u->run[ipins[i]].n && u->run[ipins[i]].sum ? last(&u->run[ipins[i]]) : 0;
    const pin_run_t *p5 = &u->run[5], *p8 = &u->run[8], *p9 = &u->run[9];
    src(b, b->e_v5, p5->n && !p5->sum, last(p5));
    src(b, b->e_v8, p8->n && !p8->sum, last(p8));
    c->e[b->e_i8].value = p8->n && p8->sum ? last(p8) : 0;
    src(b, b->e_v9, p9->n && !p9->sum, last(p9));
    c->e[b->e_i9].value = p9->n && p9->sum ? last(p9) : 0;
    c->e[b->e_tach].value = vtach;
    if (!b->dc) { an_dc(c); an_tran_begin(c, DT); b->dc = true; }
    else an_tran_step(c);
    b->t += DT;
    ps_t at = (ps_t)llround(b->t * 1e12);
    for (int k = 1; k <= 14; k++) {
        if (!b->node[k]) continue;
        int e = k == 5 ? b->e_v5 : k == 8 ? b->e_v8 : k == 9 ? b->e_v9 : -1;
        pin_run_t *p = &b->pres[k];
        bool cur = e >= 0 && u->run[k].n && !u->run[k].sum && c->e[e].br >= 0;
        p->v[0] = (float)(cur ? c->x[c->e[e].br] : an_v(c, b->node[k]));
        p->n = 1; p->sum = cur; p->rate = 1 / DT; p->at = at; p->seq++;
        port_present_run(u, k, p);
    }
    u->in[1] = DRIVE(S_SUPPLY, 0);
    u->in[12] = b->ground ? DRIVE(S_SUPPLY, 0) : DRV_Z;
    b->u->now = at;
    b->u->cls->settle(b->u);
}

static double v(bench_t *b, const char *n) { return an_v(&b->c, an_node(&b->c, n)); }

/* Runs a sine of amplitude a (V) at f Hz for `secs`, then returns pin 3's mean over `over`. */
static double run_sine(bench_t *b, double a, double f, double secs, double over) {
    int n = (int)llround(secs / DT), m = (int)llround(over / DT);
    double s = 0;
    for (int i = 0; i < n + m; i++) {
        bench_step(b, a * sin(TWO_PI * f * b->t));
        if (i >= n) s += v(b, "P3");
    }
    return s / m;
}

static void bench_free(bench_t *b) { b->u->cls->destroy(b->u); an_free(&b->c); }

int main(void) {
    /* the shunt regulator: 7.56 V typical with 470 ohm from 12 V (no input) */
    bench_t b;
    bench_init(&b);
    run_sine(&b, 0, 0, 0.02, 0.001);
    double vz = v(&b, "V9");
    printf("V+ with 470 ohm from 12 V: %.3f V (data sheet 7.56 typical)\n", vz);
    CHECK(vz > 7.53 && vz < 7.59, "zener %.3f V", vz);

    /* F/V: Vout = Vcc f C1 R1 (K = 1) */
    double f[3] = { 200, 400, 600 }, vo[3];
    for (int i = 0; i < 3; i++) {
        vo[i] = run_sine(&b, 1.0, f[i], 0.4, 0.05);
        double vcc = v(&b, "V9"), want = vcc * f[i] * 0.01e-6 * 50e3;
        printf("%3.0f Hz: pin 3 %.4f V, Vcc f C1 R1 = %.4f V (K %.4f)\n", f[i], vo[i], want, vo[i] / want);
        CHECK(fabs(vo[i] / want - 1) < 0.015, "K at %.0f Hz: %.4f", f[i], vo[i] / want);
        /* the speed switch: below 2.0 V the transistor is off; above it the op amp drives the
         * emitter as high as it goes (Vcc - 1.35 V - 22 ohm x Ie, fig. 11) and the collector
         * saturates just above it (fig. 12) */
        double v8 = v(&b, "P8"), v5 = v(&b, "P5");
        if (vo[i] < 2.0) CHECK(v8 > 11.5 && v5 < 0.01, "%.0f Hz: switch off, pin 8 %.2f V", f[i], v8);
        else CHECK(v5 > 5.7 && v5 < 6.2 && v8 - v5 > 0.05 && v8 - v5 < 0.5,
                   "%.0f Hz: switch on, pin 5 %.2f V, pin 8 %.2f V", f[i], v5, v8);
        printf("      pin 8 (1K to 12 V) %.2f V, pin 5 %.2f V\n", v8, v(&b, "P5"));
    }
    double mid = vo[0] + (vo[2] - vo[0]) / 2;
    CHECK(fabs(vo[1] - mid) / vo[2] < 0.005, "linearity: %.4f vs %.4f", vo[1], mid);

    /* hysteresis: +-15 mV. 10 mV of input does not switch the comparator, 50 mV does */
    bench_free(&b);
    bench_init(&b);
    double quiet = run_sine(&b, 0.010, 400, 0.3, 0.05);
    double loud = run_sine(&b, 0.050, 400, 0.4, 0.05);
    printf("10 mV at 400 Hz: pin 3 %.4f V; 50 mV: %.4f V\n", quiet, loud);
    CHECK(quiet < 0.01, "10 mV pumps (%.4f V)", quiet);
    CHECK(fabs(loud - vo[1]) < 0.02, "50 mV does not pump fully (%.4f V)", loud);

    /* no ground on pin 12, then no supply: the chip puts nothing out */
    b.ground = false;
    run_sine(&b, 1.0, 400, 0.001, 0.001);
    port_t *u = &b.u->ports[0];
    CHECK(!u->run[2].n && !u->run[3].n && !u->run[5].n && !u->run[8].n, "ungrounded chip puts out runs");
    b.ground = true;
    run_sine(&b, 1.0, 400, 0.01, 0.001);
    CHECK(u->run[3].n, "grounded again, it works");
    src(&b, b.e_12, false, 0);
    double fall = run_sine(&b, 1.0, 400, 0.2, 0.01);
    CHECK(!u->run[2].n && !u->run[3].n && !u->run[5].n && !u->run[8].n, "unpowered chip puts out runs");
    printf("supply gone: pin 3 decays to %.3f V, no outputs\n", fall);
    bench_free(&b);

    printf("%s\n", fails ? "lm2917: FAILED" : "lm2917: all passed");
    return fails != 0;
}
