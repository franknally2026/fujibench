/* a1050_rw_test.c - the Atari 1050's read and write/erase chains (blocks/atari1050/rw1050) and the
 * chip blocks they are built from (uA733, NE592, 74LS221, 74LS123, 74LS86).
 *
 *   one-shots  each one-shot block on a bench circuit of its own R and C: the data sheets' pulse
 *              widths (74LS221: Cext Rext ln 2, and inside the data sheet's min/max rows;
 *              74LS123: K Rt Cext, K = 0.32 at 0.1 uF), retriggering, the clear, no Rext, no Cext
 *   amps       the 733's three gain options against TI's table; the 592 with nothing between
 *              its gain pins gives nothing
 *   dc         the section's operating point against the voltages Sams CD13 prints (idle, no signal)
 *   read       a flux pattern (FM and MFM) on the head gives one RAW READ pulse per flux
 *              transition, each a fixed time after it; TP1 and TP3 against Sams' waveforms; the
 *              U20 window on TP16 is ln2 R39 C17
 *   write      WD pulses turn into head current reversals, one per pulse, of the expected size;
 *              INT WRT BUSY and ERASE (through U11, a 74LS02 block) at the 74LS123's delays; the
 *              read chain is held off while writing
 *   faults     a part pulled, unpowered or a pin lifted breaks the chain where the real one would;
 *              a wrong R or C moves the one-shots' widths
 *   tm50       the section on J6 of the TM50-1 block (blocks/tm50) instead of this test's head:
 *              a recorded track read back pulse for pulse, and a write laid down on its surface
 * Every check prints PASS or FAIL; the program fails if any does. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "analog.h"
#include "graph/block.h"
#include "links/chip_pins.h"
#include "links/tm50.h"
#include "blocks/atari1050/rw1050.h"
#include "blocks/sn74221/sn74221.h"
#include "blocks/sn74123/sn74123.h"
#include "blocks/ua733/ua733.h"
#include "blocks/ne592/ne592.h"
#include "blocks/sn7402/sn7402.h"
#include "blocks/tm50/tm50.h"
#include "links/spindle_belt.h"
#include "flux.h"

static int fails, checks;

static void check(bool ok, const char *name, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
#include <stdarg.h>
static void check(bool ok, const char *name, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    printf("%s  %-34s ", ok ? "PASS" : "FAIL", name);
    vprintf(fmt, ap);
    printf("\n");
    va_end(ap);
    checks++;
    if (!ok) fails++;
}

#define US 1000000ULL   /* ps */
#define NS 1000ULL

/* ------------------------------------------------------------------------ */
/* One-shots on a bench circuit of their own                                 */
/* ------------------------------------------------------------------------ */

/* Section 1 of a 74LS221 or 74LS123: Rext from +5 V to pin 15, Cext between pins 14 and 15, the
 * chip's timing pins as sources behind their pin resistance, stepped 10 ns at a time. */
typedef struct {
    block_t *chip;
    an_ckt_t c;
    int n15, n14, e14, e15;
    double rpin;
    pin_run_t r14, r15, rvcc;
    ps_t t, t0;
    bool a, b, clr;
    ps_t rise, fall;    /* the last Q pulse */
    int pulses;
    bool q;
} rig_t;

static void rig_settle(rig_t *g);
static ps_t rig_clock;      /* one clock across rigs: a chip block reused on a new rig sees time go on */

static void rig_init(rig_t *g, block_t *chip, double rpin, double r, double cap) {
    memset(g, 0, sizeof *g);
    g->t = g->t0 = rig_clock;
    g->chip = chip;
    g->rpin = rpin;
    an_init(&g->c);
    g->c.be = true;
    int vcc = an_node(&g->c, "VCC");
    g->n15 = an_node(&g->c, "RC");
    g->n14 = an_node(&g->c, "CX");
    an_add(&g->c, AN_V, "VCC", vcc, 0, 0, 5.0);
    int er = an_add(&g->c, AN_R, "R", vcc, g->n15, 0, r > 0 ? r : 1.0);
    int ec = an_add(&g->c, AN_C, "C", g->n14, g->n15, 0, cap > 0 ? cap : 1e-15);
    if (r <= 0) g->c.e[er].fault = AN_OPEN;
    if (cap <= 0) g->c.e[ec].fault = AN_OPEN;
    g->e14 = an_add(&g->c, AN_V, "P14", g->n14, 0, 0, 0.0);
    g->e15 = an_add(&g->c, AN_V, "P15", g->n15, 0, 0, 0.0);
    g->c.e[g->e14].p[0] = g->c.e[g->e15].p[0] = rpin;
    g->c.e[g->e14].fault = g->c.e[g->e15].fault = AN_OPEN;
    g->a = false; g->b = false; g->clr = true;
    for (int k = 1; k <= 16; k++) chip->ports[0].in[k] = DRIVE(S_Z, 1);
    /* the operating point with the chip idle and powered: its Cext pin's run in the circuit */
    rig_settle(g);
    an_dc(&g->c);
    g->r15.v[0] = (float)an_v(&g->c, g->n15); g->r15.n = 1;
    g->r14.v[0] = (float)an_v(&g->c, g->n14); g->r14.n = 1;
    an_tran_begin(&g->c, 10e-9);
}

static void rig_src(rig_t *g, int e, const pin_run_t *r) {
    an_elem_t *x = &g->c.e[e];
    int f = r->n ? AN_OK : AN_OPEN;
    if (f != x->fault) { x->fault = f; an_changed(&g->c); }
    if (r->n) x->value = r->v[r->n - 1];
}

/* The chip's pins as the rig drives them, one settle, and its timing pins' runs into the circuit. */
static void rig_settle(rig_t *g) {
    port_t *p = &g->chip->ports[0];
    p->in[16] = DRIVE(S_SUPPLY, 1);
    p->in[8] = DRIVE(S_SUPPLY, 0);
    p->in[1] = DRV_BIT(g->a);
    p->in[2] = DRV_BIT(g->b);
    p->in[3] = DRV_BIT(g->clr);
    g->rvcc.v[0] = 5.0f; g->rvcc.n = 1; g->rvcc.at = g->t;
    port_present_run(p, 16, &g->rvcc);
    port_present_run(p, 15, &g->r15);
    port_present_run(p, 14, &g->r14);
    g->chip->now = g->t;
    g->chip->cls->settle(g->chip);
    rig_src(g, g->e14, &p->run[14]);
    rig_src(g, g->e15, &p->run[15]);
}

static void rig_step(rig_t *g) {
    g->t += 10 * NS;
    rig_clock = g->t;
    rig_settle(g);
    port_t *p = &g->chip->ports[0];
    an_tran_step(&g->c);
    g->r15.v[0] = (float)an_v(&g->c, g->n15); g->r15.n = 1; g->r15.at = g->t;
    g->r14.v[0] = (float)an_v(&g->c, g->n14); g->r14.n = 1; g->r14.at = g->t;
    bool q = DRV_LEVEL(p->out[13]);
    if (q && !g->q) g->rise = g->t;
    if (!q && g->q) { g->fall = g->t; g->pulses++; }
    g->q = q;
}

/* runs to `until` after the rig was set up */
static ps_t rig_now(const rig_t *g) { return g->t - g->t0; }
static void rig_run(rig_t *g, ps_t until) { while (rig_now(g) < until) rig_step(g); }

/* the width of one pulse fired by B rising (A low), in seconds; < 0: it never ended */
static double one_pulse(block_t *chip, double rpin, double r, double cap, double limit_s) {
    rig_t g;
    rig_init(&g, chip, rpin, r, cap);
    rig_run(&g, 1 * US);
    g.b = true;
    int before = g.pulses;
    ps_t lim = g.t + (ps_t)(limit_s * 1e12);
    while (g.t < lim && g.pulses == before) rig_step(&g);
    an_free(&g.c);
    return g.pulses > before ? (double)(g.fall - g.rise) * 1e-12 : -1;
}

static void test_oneshots(void) {
    printf("-- one-shots\n");
    block_t *u = sn74221_create();
    struct { double r, c, lo, hi; const char *what; } rows[] = {
        { 10e3, 270e-12, 0, 0, "1050 U20: R39 10K, C17 270p" },
        { 10e3, 100e-12, 670e-9, 810e-9, "TI row: 10K, 100p (670-810 ns)" },
        { 10e3, 1e-6, 6.0e-3, 7.5e-3, "TI row: 10K, 1 uF (6-7.5 ms)" },
        { 2e3, 80e-12, 70e-9, 150e-9, "TI row: 2K, 80p (70-150 ns)" },
    };
    for (size_t i = 0; i < sizeof rows / sizeof rows[0]; i++) {
        double want = log(2.0) * rows[i].r * rows[i].c;
        double tw = one_pulse(u, SN74221_R_PIN, rows[i].r, rows[i].c, 10 * want + 1e-6);
        bool ok = fabs(tw - want) <= 0.01 * want + 20e-9;
        if (rows[i].hi > 0) ok = ok && tw >= rows[i].lo && tw <= rows[i].hi;
        check(ok, "74LS221 tw = ln2 R C", "%-34s %.4g us (formula %.4g us)", rows[i].what, tw * 1e6, want * 1e6);
    }
    double tw0 = one_pulse(u, SN74221_R_PIN, 2e3, 0, 1e-6);
    check(tw0 >= 20e-9 && tw0 <= 70e-9, "74LS221 no Cext", "%.0f ns (data sheet 20-70 ns, typ 47)", tw0 * 1e9);
    double twr = one_pulse(u, SN74221_R_PIN, 0, 270e-12, 50e-6);
    check(twr < 0, "74LS221 no Rext", "the pulse never ends (stuck)");
    u->cls->destroy(u);         /* that one is stuck in its pulse: a fresh chip for the rest */
    u = sn74221_create();

    /* non-retriggerable: a second B edge inside the pulse does nothing */
    rig_t g;
    rig_init(&g, u, SN74221_R_PIN, 10e3, 270e-12);
    rig_run(&g, 1 * US); g.b = true; rig_run(&g, 1500 * NS); g.b = false; rig_run(&g, 1600 * NS); g.b = true;
    rig_run(&g, 6 * US);
    double w = (double)(g.fall - g.rise) * 1e-12;
    check(g.pulses == 1 && fabs(w - log(2.0) * 2.7e-6) < 30e-9, "74LS221 not retriggerable",
          "one pulse of %.3f us for two edges 600 ns apart", w * 1e6);
    /* the clear ends it, and its rising edge fires one only with the latch set */
    rig_init(&g, u, SN74221_R_PIN, 10e3, 270e-12);
    rig_run(&g, 1 * US); g.b = true; rig_run(&g, 1500 * NS); g.clr = false; rig_run(&g, 1600 * NS);
    w = (double)(g.fall - g.rise) * 1e-12;
    check(g.pulses == 1 && fabs(w - 0.5e-6) < 20e-9, "74LS221 clear ends the pulse", "%.3f us", w * 1e6);
    g.clr = true; rig_run(&g, 6 * US);
    check(g.pulses == 1, "74LS221 clear rising, latch not set", "%d pulse(s)", g.pulses);
    g.b = false; rig_run(&g, 7 * US); g.clr = false; rig_run(&g, 8 * US); g.b = true; rig_run(&g, 9 * US);
    g.clr = true; rig_run(&g, 14 * US);
    check(g.pulses == 2, "74LS221 clear rising, latch set", "%d pulse(s)", g.pulses);
    an_free(&g.c);
    u->cls->destroy(u);

    block_t *v = sn74123_create();
    struct { double r, c; const char *what; } rows3[] = {
        { 28.7e3, 0.1e-6, "1050 U15A: R55 28.7K, C39 .1u" },
        { 13.3e3, 0.1e-6, "1050 U15B: R54 13.3K, C38 .1u" },
        { 10e3, 0.1e-6, "10K, .1u" },
    };
    for (size_t i = 0; i < sizeof rows3 / sizeof rows3[0]; i++) {
        double want = SN74123_K * rows3[i].r * rows3[i].c;
        double tw = one_pulse(v, SN74123_R_PIN, rows3[i].r, rows3[i].c, 3 * want);
        check(fabs(tw - want) <= 0.01 * want, "74LS123 tw = K Rt Cext", "%-34s %.4g us (formula %.4g us)",
              rows3[i].what, tw * 1e6, want * 1e6);
    }
    /* retriggered: lasts K R C from the last trigger */
    rig_init(&g, v, SN74123_R_PIN, 13.3e3, 0.1e-6);
    rig_run(&g, 1 * US);
    for (int k = 0; k < 20; k++) { g.b = true; rig_run(&g, rig_now(&g) + 4 * US); g.b = false; rig_run(&g, rig_now(&g) + 4 * US); }
    ps_t last = g.t - 8 * US;   /* the 20th B rise: 4 us high, then 4 us low */
    rig_run(&g, rig_now(&g) + 1000 * US);
    double after = (double)(g.fall - last) * 1e-12, want = SN74123_K * 13.3e3 * 0.1e-6;
    check(g.pulses == 1 && fabs(after - want) < 0.01 * want, "74LS123 retriggers",
          "one pulse, ending %.1f us after the 20th trigger (K R C = %.1f us)", after * 1e6, want * 1e6);
    rig_init(&g, v, SN74123_R_PIN, 13.3e3, 0.1e-6);
    rig_run(&g, 1 * US); g.b = true; rig_run(&g, 100 * US); g.clr = false; rig_run(&g, 101 * US);
    check(g.pulses == 1 && g.fall - g.rise < 100 * US, "74LS123 clear ends the pulse", "%.1f us",
          (double)(g.fall - g.rise) * 1e-6);
    an_free(&g.c);
    v->cls->destroy(v);
}

/* ------------------------------------------------------------------------ */
/* The video amplifiers on a bench circuit: gain options                     */
/* ------------------------------------------------------------------------ */

/* The amplifier with inputs 6.0 and 6.0 + vin (DC), `z` ohms between pins 4 and 11 (0: open),
 * returns (out7 - out8) / vin after settling. */
static double amp_gain(block_t *chip, double re, double z, double vin) {
    an_ckt_t c;
    an_init(&c);
    int n4 = an_node(&c, "E4"), n11 = an_node(&c, "E11");
    int e4 = an_add(&c, AN_V, "P4", n4, 0, 0, 0), e11 = an_add(&c, AN_V, "P11", n11, 0, 0, 0);
    c.e[e4].p[0] = c.e[e11].p[0] = re;
    if (z > 0) an_add(&c, AN_R, "Z", n4, n11, 0, z);
    port_t *p = &chip->ports[0];
    pin_run_t vp = { .n = 1, .v = { 12.0f } }, vn = { .n = 1, .v = { 0.0f } }, a = { .n = 1 }, b = { .n = 1 };
    pin_run_t i4 = { .n = 1, .sum = 1 }, i11 = { .n = 1, .sum = 1 };
    a.v[0] = (float)(6.0 + vin);
    b.v[0] = 6.0f;
    port_present_run(p, 10, &vp);
    port_present_run(p, 5, &vn);
    port_present_run(p, 1, &a);
    port_present_run(p, 14, &b);
    port_present_run(p, 4, &i4);
    port_present_run(p, 11, &i11);
    double g = NAN;
    for (int it = 0; it < 4; it++) {
        chip->now = (ps_t)it * 10 * NS;
        chip->cls->settle(chip);
        c.e[e4].value = p->run[4].v[0];
        c.e[e11].value = p->run[11].v[0];
        an_dc(&c);
        i4.v[0] = (float)((c.e[e4].value - an_v(&c, n4)) / re);
        i11.v[0] = (float)((c.e[e11].value - an_v(&c, n11)) / re);
        g = (p->run[7].v[0] - p->run[8].v[0]) / vin;
    }
    an_free(&c);
    return g;
}

static void test_amps(void) {
    printf("-- video amplifiers\n");
    block_t *u = ua733_create();
    double re = vidamp_re_ohms(&VIDAMP_UA733);
    double g1 = amp_gain(u, re, 1e-3, 1e-3), g2 = amp_gain(u, re, 100.0, 1e-3), g3 = amp_gain(u, re, 0, 10e-3);
    /* gain option 2 joins 2A-2B: through the 50 ohm 1A-2A and 2B-1B resistors that is 100 ohm between 1A and 1B */
    check(g1 > 250 && g1 < 600, "uA733 gain option 1", "%.0f (TI: 250-600, typ 400)", g1);
    check(g2 > 80 && g2 < 120, "uA733 gain option 2", "%.1f (TI: 80-120, typ 100)", g2);
    check(g3 > 8 && g3 < 12, "uA733 gain option 3", "%.2f (TI: 8-12, typ 10)", g3);
    double gs = amp_gain(u, re, 1e-3, 0.1);
    check(fabs(gs * 0.1) <= 4.7 / 2 + 1e-6, "uA733 output limit", "%.2f V differential for 100 mV in", gs * 0.1);
    u->cls->destroy(u);
    block_t *n = ne592_create();
    re = vidamp_re_ohms(&VIDAMP_NE592);
    double h1 = amp_gain(n, re, 1e-3, 1e-3), h0 = amp_gain(n, re, 0, 10e-3), h2 = amp_gain(n, re, 108.0, 1e-3);
    check(h1 > 250 && h1 < 600, "NE592 gain 1 (G1A-G1B joined)", "%.0f (onsemi: 250-600, typ 400)", h1);
    check(h2 > 80 && h2 < 120, "NE592 gain 1.4E4/(Z+32), Z=108", "%.1f (formula 100)", h2);
    check(fabs(h0) < 1e-9, "NE592 nothing between G1A, G1B", "%.3g", h0);
    n->cls->destroy(n);
}

/* ------------------------------------------------------------------------ */
/* The 1050 section with a head on J6                                        */
/* ------------------------------------------------------------------------ */

typedef struct {
    block_t blk;
    port_t  port;
    double  amp, pw50;          /* peak EMF of one isolated transition across the whole winding, V; s */
    const double *tt;           /* flux transition times, s */
    int     ntt;
} head_t;

static const block_class_t HEAD_CLASS = { .type = "test-tm50-head", .title = "test head" };
static const block_class_t BOARD_CLASS = { .type = "test-1050-board", .title = "test board" };

/* The readback of an inductive head: one Lorentzian pulse per transition, alternate signs
 * (the isolated-pulse model; the amplitude and width are this test's, see NOTES.md). */
static double head_emf(const head_t *h, double t) {
    double e = 0;
    for (int k = 0; k < h->ntt; k++) {
        double x = 2 * (t - h->tt[k]) / h->pw50;
        if (x > 40 || x < -40) continue;
        e += (k & 1 ? -1 : 1) * h->amp / (1 + x * x);
    }
    return e;
}

static void head_fill(head_t *h, ps_t t0, ps_t span) {
    float a[PIN_RUN_MAX], b[PIN_RUN_MAX];
    int n = (int)(span / (50 * NS)) + 1;
    if (n > PIN_RUN_MAX) n = PIN_RUN_MAX;
    for (int i = 0; i < n; i++) {
        double e = head_emf(h, ((double)t0 + i * 50e3) * 1e-12);
        a[i] = (float)(e / 2);
        b[i] = (float)(-e / 2);
    }
    pin_drive_samples(&h->port, J6_HEAD_1, a, n, 20e6, t0);
    pin_drive_samples(&h->port, J6_HEAD_3, b, n, 20e6, t0);
}

#define MAXE 4096
typedef struct {
    int net;
    bool last;
    int n;
    ps_t t[MAXE];
    bool lv[MAXE];
} edges_t;

typedef struct {
    rw1050_t *rw;
    edges_t raw, tp5, tp16, wtrans, busy, u15q2, erase;
    int n_tp1, n_tp3;
    double tp1_min, tp1_max, tp3_min, tp3_max;
    ps_t win0, win1;            /* the amplitude window */
    double ia_min, ia_max, ib_min, ib_max, ie_max, ct_max;
    ps_t cur_t[MAXE];           /* head current reversals */
    int ncur;
    int cur_sign;
    double cur_mag_min;
    block_t *u11;
    const port_t *j6;           /* the board's J6: the levels the mechanism reads (links/tm50.h) */
    int jw_steps, jw_rev, jw_end, jw_erase;
} probe_t;

static void edge_watch(edges_t *e, const rw1050_t *rw, ps_t t) {
    bool l = rw1050_level(rw, e->net);
    if (l != e->last && e->n < MAXE) { e->t[e->n] = t; e->lv[e->n] = l; e->n++; }
    e->last = l;
}

static void probe_fn(void *ctx, const rw1050_t *rw, ps_t t) {
    probe_t *p = ctx;
    edge_watch(&p->raw, rw, t);
    edge_watch(&p->tp5, rw, t);
    edge_watch(&p->tp16, rw, t);
    edge_watch(&p->wtrans, rw, t);
    edge_watch(&p->busy, rw, t);
    edge_watch(&p->u15q2, rw, t);
    if (t >= p->win0 && t < p->win1) {
        double v1 = rw1050_volts(rw, p->n_tp1), v3 = rw1050_volts(rw, p->n_tp3);
        if (v1 < p->tp1_min) p->tp1_min = v1;
        if (v1 > p->tp1_max) p->tp1_max = v1;
        if (v3 < p->tp3_min) p->tp3_min = v3;
        if (v3 > p->tp3_max) p->tp3_max = v3;
    }
    double ia, ib, ie;
    rw1050_head_currents(rw, &ia, &ib, &ie);
    double d = ia - ib;
    int s = d > 1e-3 ? 1 : d < -1e-3 ? -1 : 0;
    if (s && s != p->cur_sign) {
        if (p->ncur < MAXE) p->cur_t[p->ncur++] = t;
        p->cur_sign = s;
    }
    if (fabs(d) > 1e-3 && fabs(d) < p->cur_mag_min) p->cur_mag_min = fabs(d);
    if (ia < p->ia_min) p->ia_min = ia;
    if (ia > p->ia_max) p->ia_max = ia;
    if (ib < p->ib_min) p->ib_min = ib;
    if (ib > p->ib_max) p->ib_max = ib;
    if (ie > p->ie_max) p->ie_max = ie;
    double ct = rw1050_volts(rw, rw1050_net(rw, "HEAD_CT"));
    if (ct > p->ct_max) p->ct_max = ct;
    /* J6 as the TM50 block reads it: write current while CT is held high and exactly one end is
     * pulled low; erase while CT is high and the erase pin pulled low */
    if (p->j6) {
        const drive_t *o = p->j6->out;
        bool cth = DRV_STRENGTH(o[J6_CT]) >= S_RES && DRV_LEVEL(o[J6_CT]);
        bool e1 = DRV_STRENGTH(o[J6_HEAD_1]) >= S_STRONG && !DRV_LEVEL(o[J6_HEAD_1]);
        bool e3 = DRV_STRENGTH(o[J6_HEAD_3]) >= S_STRONG && !DRV_LEVEL(o[J6_HEAD_3]);
        if (cth && e1 != e3) {
            int end = e1 ? 1 : 3;
            if (end != p->jw_end) { p->jw_rev++; p->jw_end = end; }
            p->jw_steps++;
        }
        if (cth && DRV_STRENGTH(o[J6_ERASE]) >= S_STRONG && !DRV_LEVEL(o[J6_ERASE])) p->jw_erase++;
    }
}

typedef struct {
    graph_t g;
    block_t board;
    port_t  j6;
    head_t  head;
    rw1050_t *rw;
    probe_t pr;
    block_t *u11;               /* the rest of the board's U11, 74LS02: ERASE = NOR(N INT WRT BUSY, 2Q) */
    bool    wg;
    const double *wd;           /* write data pulses (s), 250 ns each */
    int     nwd;
} bench_t;

static void edges_init(edges_t *e, const rw1050_t *rw, const char *net) {
    memset(e, 0, sizeof *e);
    e->net = rw1050_net(rw, net);
    e->last = rw1050_level(rw, e->net);
}

static void probe_reset(bench_t *b) {
    probe_t *p = &b->pr;
    memset(p, 0, sizeof *p);
    p->rw = b->rw;
    p->j6 = &b->j6;
    edges_init(&p->raw, b->rw, "N_READ_DATA");
    edges_init(&p->tp5, b->rw, "TP5");
    edges_init(&p->tp16, b->rw, "TP16");
    edges_init(&p->wtrans, b->rw, "WRITE_TRANS");
    edges_init(&p->busy, b->rw, "INT_WRT_BUSY");
    edges_init(&p->u15q2, b->rw, "N_U15_5");
    p->n_tp1 = rw1050_net(b->rw, "TP1");
    p->n_tp3 = rw1050_net(b->rw, "TP3");
    p->tp1_min = p->tp3_min = 1e9;
    p->tp1_max = p->tp3_max = -1e9;
    p->ia_min = p->ib_min = 1e9;
    p->ia_max = p->ib_max = p->ie_max = p->ct_max = -1e9;
    p->cur_mag_min = 1e9;
}

static bool bench_init(bench_t *b, const rw1050_variant_t *var, bool head_in) {
    memset(b, 0, sizeof *b);
    graph_init(&b->g);
    b->board.cls = &BOARD_CLASS;
    snprintf(b->board.name, sizeof b->board.name, "1050");
    if (!port_init_wires(&b->j6, &b->board, "J6", TM50_HEAD_FAMILY, J6_PINS) || !port_init_runs(&b->j6)) return false;
    b->board.ports = &b->j6;
    b->board.nports = 1;
    head_t *h = &b->head;
    h->blk.cls = &HEAD_CLASS;
    h->blk.self = h;
    snprintf(h->blk.name, sizeof h->blk.name, "head");
    if (!port_init_wires(&h->port, &h->blk, "P6", TM50_HEAD_FAMILY, J6_PINS) || !port_init_runs(&h->port)) return false;
    h->blk.ports = &h->port;
    h->blk.nports = 1;
    h->amp = 1.55e-3;               /* calibrated: TP1 about 300 mV p-p as Sams prints (see NOTES.md) */
    h->pw50 = 1.5e-6;               /* assumption (see NOTES.md) */
    graph_add(&b->g, &b->board);
    graph_add(&b->g, &h->blk);
    if (head_in && !graph_link(&b->g, &b->j6, &h->port)) return false;
    b->rw = rw1050_create(&b->j6, var);
    if (!b->rw) return false;
    b->u11 = sn7402_create();
    rw1050_power(b->rw, 5.0, 12.0);
    rw1050_drive(b->rw, "N_RESET", DRV_HI);
    rw1050_drive(b->rw, "NWRT", DRV_HI);
    rw1050_drive(b->rw, "WRITE_DATA", DRV_LO);
    rw1050_drive(b->rw, "ERASE", DRV_LO);
    head_fill(h, 0, 1 * US);
    probe_reset(b);
    rw1050_set_probe(b->rw, probe_fn, &b->pr);
    return rw1050_start(b->rw);
}

static void bench_free(bench_t *b) {
    rw1050_destroy(b->rw);
    b->u11->cls->destroy(b->u11);
    port_free(&b->j6);
    port_free(&b->head.port);
}

/* U11 gate 1 (pins 1-3) on the rest of the board: ERASE = NOR(N INT WRT BUSY, U15 2Q). */
static void u11_update(bench_t *b) {
    port_t *p = &b->u11->ports[0];
    for (int k = 1; k <= 14; k++) p->in[k] = DRIVE(S_Z, 1);
    p->in[14] = DRIVE(S_SUPPLY, 1);
    p->in[7] = DRIVE(S_SUPPLY, 0);
    p->in[2] = DRIVE(S_STRONG, rw1050_level(b->rw, rw1050_net(b->rw, "N_INT_WRT_BUSY")));
    p->in[3] = DRIVE(S_STRONG, rw1050_level(b->rw, rw1050_net(b->rw, "N_U15_5")));
    b->u11->cls->settle(b->u11);
    rw1050_drive(b->rw, "ERASE", p->out[1]);
}

/* Runs to `until` in 1 us chunks (the head's runs are filled for each; U11 answers between). */
static void bench_run(bench_t *b, ps_t until) {
    until = (until + RW1050_DT - 1) / RW1050_DT * RW1050_DT;    /* whole steps (rw1050_run takes no part step) */
    while (rw1050_now(b->rw) < until) {
        ps_t t = rw1050_now(b->rw), span = 1 * US;
        if (t + span > until) span = until - t;
        head_fill(&b->head, t, span);
        /* the FDC's write data: a 250 ns high pulse at each time in wd */
        ps_t end = t + span;
        for (ps_t s = t; s < end;) {
            ps_t next = end;
            bool hi = false;
            for (int i = 0; i < b->nwd; i++) {
                /* on the section's step grid: rw1050_run only takes whole steps */
                ps_t a = (ps_t)llround(b->wd[i] * 1e12 / RW1050_DT) * RW1050_DT, z = a + 250 * NS;
                if (s >= a && s < z) { hi = true; if (z < next) next = z; }
                else if (a > s && a < next) next = a;
            }
            rw1050_drive(b->rw, "WRITE_DATA", DRV_BIT(hi));
            rw1050_run(b->rw, next);
            s = rw1050_now(b->rw);
            if (s < next) break;
        }
        u11_update(b);
    }
}

/* FM: 8 us bit cells, a clock transition at the start of every cell and a data one in the
 * middle for each 1. MFM: 4 us cells, data in the middle, a clock at the start between two 0s. */
static int fm_flux(const uint8_t *bytes, int n, double t0, double *tt) {
    int k = 0;
    for (int i = 0; i < n; i++)
        for (int bit = 7; bit >= 0; bit--) {
            double c = t0 + (i * 8 + (7 - bit)) * 8e-6;
            tt[k++] = c;
            if ((bytes[i] >> bit) & 1) tt[k++] = c + 4e-6;
        }
    return k;
}

static int mfm_flux(const uint8_t *bytes, int n, double t0, double *tt) {
    int k = 0, prev = 0;
    for (int i = 0; i < n; i++)
        for (int bit = 7; bit >= 0; bit--) {
            double c = t0 + (i * 8 + (7 - bit)) * 4e-6;
            int d = (bytes[i] >> bit) & 1;
            if (!d && !prev) tt[k++] = c;
            if (d) tt[k++] = c + 2e-6;
            prev = d;
        }
    return k;
}

/* RAW READ pulses (falling edges of N_READ_DATA) after t_from, matched in order to the flux
 * transitions from the third on: the count and the spread of the delays. */
/* One RAW READ pulse per flux transition, each a fixed time after it. The first transition after
 * the quiet lead-in is left out (the chain's coupling capacitors and the comparator settle on it,
 * as on the real board, which is why a track starts with a run of sync bytes), and so is what the
 * chain does after the last one (the signal stopping dead can give a stray pulse): the pulses
 * counted are those from the second transition to 6 us after the last. */
static void read_check(const char *name, const probe_t *p, const double *tt, int ntt, double tol_us) {
    double d[MAXE];
    int nd = 0;
    ps_t from = (ps_t)(tt[1] * 1e12), to = (ps_t)(tt[ntt - 1] * 1e12) + 6 * US;
    ps_t fall[MAXE];
    int nf = 0, stray = 0;
    for (int i = 0; i < p->raw.n; i++) {
        if (p->raw.lv[i]) continue;
        if (p->raw.t[i] >= from && p->raw.t[i] < to) fall[nf++] = p->raw.t[i];
        else if (p->raw.t[i] >= to) stray++;
    }
    /* each flux transition's pulse: the first fall in (t_k, t_k + 6 us) not yet taken */
    int j = 0, matched = 0;
    double dsum = 0;
    for (int k = 1; k < ntt && j < nf; k++) {
        ps_t tk = (ps_t)(tt[k] * 1e12);
        while (j < nf && fall[j] <= tk) j++;
        if (j < nf && fall[j] < tk + 6 * US && (k + 1 >= ntt || fall[j] <= (ps_t)(tt[k + 1] * 1e12) + 3 * US)) {
            if (k >= 2) { d[nd++] = (double)(fall[j] - tk) * 1e-6; dsum += d[nd - 1]; }
            matched++;
            j++;
        }
    }
    double mean = nd ? dsum / nd : 0, dmax = 0;
    for (int i = 0; i < nd; i++) if (fabs(d[i] - mean) > dmax) dmax = fabs(d[i] - mean);
    bool ok = nf == ntt - 1 && matched == ntt - 1 && dmax <= tol_us && stray <= 1;
    check(ok, name, "%d flux transitions after the first, %d RAW READ pulses, %d matched, delay %.2f us +- %.3f us "
          "(limit %.2f); %d after the end", ntt - 1, nf, matched, mean, dmax, tol_us, stray);
}

static double pulse_width_low(const edges_t *e, int which) {
    int seen = 0;
    for (int i = 0; i + 1 < e->n; i++)
        if (!e->lv[i] && e->lv[i + 1] && seen++ == which) return (double)(e->t[i + 1] - e->t[i]) * 1e-12;
    return -1;
}

static int falls(const edges_t *e, ps_t from) {
    int n = 0;
    for (int i = 0; i < e->n; i++) if (!e->lv[i] && e->t[i] >= from) n++;
    return n;
}

/* ------------------------------------------------------------------------ */
/* DC                                                                        */
/* ------------------------------------------------------------------------ */

static void test_dc(void) {
    printf("-- operating point (idle, reading, no flux) against Sams CD13's printed voltages\n");
    static const struct { const char *net; double sams, tol; const char *where; } pts[] = {
        { "+6V", 6.0, 0.4, "[3] CR11" },
        { "+12VS", 11.8, 0.6, "[4] (Q1 B 11.8)" },
        { "HEAD_CT", 5.0, 0.7, "Q1 C" },
        { "N_U22_1", 5.6, 0.7, "U22 pin 1" },
        { "N_U22_14", 5.6, 0.7, "U22 pin 14" },
        { "N_U22_7", 8.6, 0.5, "U22 pin 7" },
        { "N_U22_8", 9.0, 0.5, "U22 pin 8" },
        { "N_U23_7", 9.0, 0.5, "U23 pin 7" },
        { "TP2", 6.2, 0.4, "U23 pin 14" },
        { "TP4", 6.3, 0.4, "U24 pin 3" },
        { "N_U21_1", 11.8, 0.6, "U21 pin 1" },
        { "N_U21_8", 11.8, 0.6, "U21 pin 8" },
        { "N_Q1_B", 11.8, 0.6, "Q1 B" },
        { "N_U21_9", 0.7, 0.3, "U21 pin 9" },
        { "N_Q2_B", 4.8, 0.7, "Q2 B" },
        { "N_Q2_E", 4.1, 0.7, "Q2 E" },
        { "N_Q2_C", 11.1, 0.7, "Q2 C" },
    };
    for (int variant = 0; variant < 2; variant++) {
        bench_t b;
        rw1050_variant_t v = { .cr5_on_5v = variant == 1 };
        bool ok = bench_init(&b, &v, true);
        check(ok, variant ? "operating point (CR5 on +5V)" : "operating point (CR5 on +6V)", "%s", ok ? "found" : "no DC solution");
        if (!ok) { bench_free(&b); continue; }
        bench_run(&b, 50 * US);
        for (size_t i = 0; i < sizeof pts / sizeof pts[0]; i++) {
            double vv = rw1050_volts(b.rw, rw1050_net(b.rw, pts[i].net));
            char nm[48];
            snprintf(nm, sizeof nm, "%s %s", variant ? "dc(+5V)" : "dc", pts[i].net);
            if (variant == 0) check(fabs(vv - pts[i].sams) <= pts[i].tol, nm, "%.2f V (Sams %s: %.1f V)", vv, pts[i].where, pts[i].sams);
            else if (!strcmp(pts[i].net, "HEAD_CT") || !strncmp(pts[i].net, "N_U22_1", 7))
                printf("INFO  %-34s %.2f V (Sams %s: %.1f V)\n", nm, vv, pts[i].where, pts[i].sams);
        }
        bench_free(&b);
    }
}

/* ------------------------------------------------------------------------ */
/* Reading                                                                   */
/* ------------------------------------------------------------------------ */

static double tt_buf[MAXE];

static void test_read(void) {
    printf("-- read chain\n");
    static const uint8_t data[] = { 0x00, 0xFF, 0xA5, 0x3C, 0xC7, 0x00 };
    bench_t b;
    clock_t c0 = clock();
    if (!bench_init(&b, NULL, true)) { check(false, "read FM", "no bench"); return; }
    int n = fm_flux(data, (int)sizeof data, 20e-6, tt_buf);
    b.head.tt = tt_buf;
    b.head.ntt = n;
    b.pr.win0 = 100 * US; b.pr.win1 = 300 * US;
    double span = tt_buf[n - 1] * 1e12 + 20e6;
    bench_run(&b, (ps_t)span);
    double secs = (double)(clock() - c0) / CLOCKS_PER_SEC;
    read_check("read FM: one RAW READ per transition", &b.pr, tt_buf, n, 0.15);
    double tp1 = b.pr.tp1_max - b.pr.tp1_min, tp3 = b.pr.tp3_max - b.pr.tp3_min;
    check(tp1 > 0.2 && tp1 < 0.4, "read FM: TP1 p-p", "%.0f mV (Sams 300 mV; the head's EMF is calibrated to it)", tp1 * 1e3);
    check(tp3 / tp1 > 2.3 && tp3 / tp1 < 4.3, "read FM: TP3 p-p", "%.2f V, TP3/TP1 %.2f (Sams 1.0 V / 0.3 V = 3.3)", tp3, tp3 / tp1);
    double w = pulse_width_low(&b.pr.tp16, 3), want = log(2.0) * 10e3 * 270e-12;
    check(fabs(w - want) < 0.02 * want, "read: TP16 window", "%.3f us low (ln2 R39 C17 = %.3f us)", w * 1e6, want * 1e6);
    double rw0 = pulse_width_low(&b.pr.raw, 4), rw1 = pulse_width_low(&b.pr.raw, 5);
    check(rw0 > 100e-9 && rw1 > 100e-9 && rw0 < 500e-9 && rw1 < 500e-9, "read: RAW READ pulse width",
          "%.0f and %.0f ns (WD279X: 100 ns minimum)", rw0 * 1e9, rw1 * 1e9);
    check(b.pr.jw_steps == 0 && b.pr.jw_erase == 0, "read: J6 shows no write or erase",
          "%d steps with one end pulled low, %d with erase (links/tm50.h levels)", b.pr.jw_steps, b.pr.jw_erase);
    printf("INFO  read FM: %.0f us simulated in %.2f s\n", span * 1e-6, secs);
    bench_free(&b);

    static const uint8_t mdata[] = { 0x00, 0x00, 0xA1, 0xFE, 0x4E, 0x00, 0x6D, 0xB6 };
    if (!bench_init(&b, NULL, true)) { check(false, "read MFM", "no bench"); return; }
    n = mfm_flux(mdata, (int)sizeof mdata, 20e-6, tt_buf);
    b.head.tt = tt_buf;
    b.head.ntt = n;
    bench_run(&b, (ps_t)(tt_buf[n - 1] * 1e12 + 20e6));
    read_check("read MFM: one RAW READ per transition", &b.pr, tt_buf, n, 0.25);
    bench_free(&b);
}

/* ------------------------------------------------------------------------ */
/* Writing                                                                   */
/* ------------------------------------------------------------------------ */

static double wd_buf[MAXE];

static void test_write(void) {
    printf("-- write and erase chain\n");
    bench_t b;
    if (!bench_init(&b, NULL, true)) { check(false, "write", "no bench"); return; }
    /* WG on at 20 us; FM data for about 600 us; WG off; then 2 ms more */
    static const uint8_t data[] = { 0x00, 0xFF, 0x5A, 0x00, 0xFF, 0x5A, 0x00, 0xFF, 0x5A };
    int n = fm_flux(data, (int)sizeof data, 30e-6, wd_buf);
    b.wd = wd_buf;
    b.nwd = n;
    bench_run(&b, 20 * US);
    probe_reset(&b);
    rw1050_drive(b.rw, "NWRT", DRV_LO);
    ps_t wg_on = rw1050_now(b.rw);
    ps_t wg_off = (ps_t)(wd_buf[n - 1] * 1e12) + 10 * US;
    bench_run(&b, wg_off);
    rw1050_drive(b.rw, "NWRT", DRV_HI);
    bench_run(&b, wg_off + 1500 * US);
    probe_t *p = &b.pr;

    /* one reversal per WD pulse (plus the one as the current first comes on) */
    int rev = p->ncur;
    check(rev == n || rev == n + 1, "write: head current reversals", "%d WD pulses, %d reversals of i(J6-1) - i(J6-3)", n, rev);
    double ipk = fmax(p->ia_max, p->ib_max);
    check(ipk > 3e-3 && ipk < 5e-3 && p->cur_mag_min > 2.5e-3, "write: write current",
          "%.2f mA per half winding (from CR8: (4.7 V - VBE) / R40 1.0K), smallest %.2f mA", ipk * 1e3, p->cur_mag_min * 1e3);
    /* reversals follow the WD pulses' rising edges, through U18B, U17 and U21 */
    double lag = 0, lagmax = 0;
    int nl = 0;
    for (int i = 0; i < n && i + (rev - n) < p->ncur; i++) {
        double l = (double)(p->cur_t[i + (rev - n)] - (ps_t)(wd_buf[i] * 1e12)) * 1e-12;
        lag += l; nl++;
        if (l > lagmax) lagmax = l;
    }
    check(p->jw_rev == rev, "write: J6 levels follow the current",
          "%d changes of the end pulled low on J6 (links/tm50.h), %d current reversals", p->jw_rev, rev);
    check(p->jw_erase > 0, "write: J6 erase pin pulled low", "%d steps", p->jw_erase);
    check(nl && lagmax < 200e-9, "write: reversal follows WD", "mean %.0f ns, max %.0f ns after the WD edge", lag / nl * 1e9, lagmax * 1e9);

    /* INT WRT BUSY: from WG on to K R55 C39 after the last WRITE TRANS rising edge */
    ps_t busy_on = 0, busy_off = 0, last_wt = 0;
    for (int i = 0; i < p->busy.n; i++) { if (p->busy.lv[i] && !busy_on) busy_on = p->busy.t[i]; if (!p->busy.lv[i]) busy_off = p->busy.t[i]; }
    for (int i = 0; i < p->wtrans.n; i++) if (p->wtrans.lv[i]) last_wt = p->wtrans.t[i];
    double tb = (double)(busy_off - last_wt) * 1e-12, want_b = SN74123_K * 28.7e3 * 0.1e-6;
    check(busy_on >= wg_on && busy_on - wg_on < 100 * NS, "write: INT WRT BUSY on with WG", "%.0f ns after NWRT falls",
          (double)(busy_on - wg_on) * 1e-3);
    check(fabs(tb - want_b) < 0.01 * want_b, "write: INT WRT BUSY hold", "%.1f us after the last WRITE TRANS rise (K R55 C39 = %.1f us)",
          tb * 1e6, want_b * 1e6);
    /* ERASE: U15B's 2Q holds it off for K R54 C38 after WG on; then on until INT WRT BUSY ends */
    ps_t q2_on = 0, q2_off = 0;
    for (int i = 0; i < p->u15q2.n; i++) { if (p->u15q2.lv[i] && !q2_on) q2_on = p->u15q2.t[i]; if (!p->u15q2.lv[i] && !q2_off) q2_off = p->u15q2.t[i]; }
    double te = (double)(q2_off - q2_on) * 1e-12, want_e = SN74123_K * 13.3e3 * 0.1e-6;
    check(fabs(te - want_e) < 0.01 * want_e, "write: erase delay (U15B 2Q)", "%.1f us (K R54 C38 = %.1f us)", te * 1e6, want_e * 1e6);
    check(p->ie_max > 50e-3 && p->ie_max < 90e-3, "write: erase current", "%.1f mA through the erase coil (about 12 V / (R2 150 + 1.5))",
          p->ie_max * 1e3);
    check(p->ct_max > 11.0, "write: centre tap on +12VS", "%.2f V at most (Q1 on while busy)", p->ct_max);
    int during = falls(&p->raw, wg_on) - falls(&p->raw, busy_off);
    check(busy_off > wg_on && during == 0, "write: no read pulses while busy", "%d RAW READ pulses from WG on to INT WRT BUSY off",
          during);
    /* After it the read chain comes back from the write (its coupling capacitors recharge) with no
     * flux under the head: the comparator then marks the drift, as a real chain marks noise. */
    printf("INFO  write: after INT WRT BUSY ends    %d RAW READ pulses in the next %.0f us with no flux (recovery)\n",
           falls(&p->raw, busy_off), (double)(wg_off + 1500 * US - busy_off) * 1e-6);
    bench_free(&b);

    /* the erase current itself, sampled through the busy time */
    if (!bench_init(&b, NULL, true)) return;
    b.wd = wd_buf; b.nwd = n;
    bench_run(&b, 20 * US);
    rw1050_drive(b.rw, "NWRT", DRV_LO);
    bench_run(&b, 20 * US + (ps_t)(want_e * 1e12) - 20 * US);
    double ie;
    rw1050_head_currents(b.rw, NULL, NULL, &ie);
    check(fabs(ie) < 1e-3, "write: no erase before the delay", "%.2f mA, %.0f us after WG on", ie * 1e3, want_e * 1e6 - 20);
    bench_run(&b, 20 * US + (ps_t)(want_e * 1e12) + 20 * US);
    rw1050_head_currents(b.rw, NULL, NULL, &ie);
    check(ie > 50e-3, "write: erase after the delay", "%.1f mA, %.0f us after WG on", ie * 1e3, want_e * 1e6 + 20);
    bench_free(&b);
}

/* ------------------------------------------------------------------------ */
/* Faults                                                                    */
/* ------------------------------------------------------------------------ */

/* RAW READ pulses for a short FM pattern with `fault` applied before the start. */
static int read_with(const char *fault, const rw1050_variant_t *v, bool head_in, double *tp16w) {
    static const uint8_t data[] = { 0xFF, 0x5A };
    bench_t b;
    if (!bench_init(&b, v, head_in)) return -1;
    if (fault) {
        const char *why = rw1050_fault(b.rw, fault);
        if (why) { printf("      (%s: %s)\n", fault, why); bench_free(&b); return -2; }
        rw1050_start(b.rw);
    }
    int n = fm_flux(data, (int)sizeof data, 20e-6, tt_buf);
    b.head.tt = tt_buf;
    b.head.ntt = n;
    bench_run(&b, (ps_t)(tt_buf[n - 1] * 1e12 + 15e6));
    int r = falls(&b.pr.raw, 20 * US);
    if (tp16w) *tp16w = pulse_width_low(&b.pr.tp16, 2);
    bench_free(&b);
    return r;
}

static void test_faults(void) {
    printf("-- faults\n");
    int good = read_with(NULL, NULL, true, NULL);
    check(good > 20, "fault: none (reference)", "%d RAW READ pulses", good);
    static const char *const dead[] = {
        "U22:removed", "U23:removed", "U24:removed", "U19:removed", "U20:removed", "U18:removed",
        "U22.10:open", "U23.10:open", "U24.8:open", "U19.14:open", "U20.16:open", "U18.14:open",
        "U17:removed", "R7:open", "CR1:open", "R16:open", "C9:open",
        "R19:open", "R39:open", "CR11:short",
    };
    for (size_t i = 0; i < sizeof dead / sizeof dead[0]; i++) {
        int r = read_with(dead[i], NULL, true, NULL);
        char nm[48];
        snprintf(nm, sizeof nm, "fault: %s", dead[i]);
        check(r >= 0 && r <= 2, nm, "%d RAW READ pulses (no reading)", r);
    }
    /* one side of a differential pair's coupling open: the stage after it works on the other
     * input alone (half the signal), and the comparator still marks every peak */
    static const char *const half[] = { "C7:open", "C8:open", "C11:open", "C10:open" };
    for (size_t i = 0; i < sizeof half / sizeof half[0]; i++) {
        int r = read_with(half[i], NULL, true, NULL);
        char nm[48];
        snprintf(nm, sizeof nm, "fault: %s", half[i]);
        check(r >= good - 1 && r <= good + 1, nm, "%d RAW READ pulses (still reads, on one side of the pair)", r);
    }
    int r = read_with(NULL, NULL, false, NULL);
    check(r == 0, "fault: head unplugged", "%d RAW READ pulses", r);
    /* the drive held in reset: +12VS off (Q2, Q3), so no +6 V and no head bias */
    {
        bench_t b;
        static const uint8_t data[] = { 0xFF, 0x5A };
        bench_init(&b, NULL, true);
        rw1050_drive(b.rw, "N_RESET", DRV_LO);
        rw1050_start(b.rw);
        int n = fm_flux(data, 2, 20e-6, tt_buf);
        b.head.tt = tt_buf; b.head.ntt = n;
        bench_run(&b, (ps_t)(tt_buf[n - 1] * 1e12 + 15e6));
        double v12s = rw1050_volts(b.rw, rw1050_net(b.rw, "+12VS")), v6 = rw1050_volts(b.rw, rw1050_net(b.rw, "+6V"));
        check(v12s < 1.0 && falls(&b.pr.raw, 20 * US) == 0, "fault: N RESET held low",
              "+12VS %.2f V, +6V %.2f V, %d RAW READ pulses", v12s, v6, falls(&b.pr.raw, 20 * US));
        bench_free(&b);
    }
    /* a wrong part value moves the read window */
    double w;
    read_with("C17=330p", NULL, true, &w);
    double want = log(2.0) * 10e3 * 330e-12;
    check(fabs(w - want) < 0.02 * want, "fault: C17 330p for 270p", "TP16 window %.3f us (ln2 R39 C17 = %.3f us)", w * 1e6, want * 1e6);
    read_with("R39=12.1k", NULL, true, &w);
    want = log(2.0) * 12.1e3 * 270e-12;
    check(fabs(w - want) < 0.02 * want, "fault: R39 12.1K for 10K", "TP16 window %.3f us (ln2 R39 C17 = %.3f us)", w * 1e6, want * 1e6);

    /* the write side */
    static const struct { const char *fault; const char *what; int expect; } wf[] = {
        { "U21:removed", "no write current", 0 },
        { "U17:removed", "no write current", 0 },
        { "U18:removed", "no reversals", 0 },
        { "R40:open", "no write current", 0 },
        { "CR8:open", "write current changed", 2 },
        { "U15:removed", "no erase, no busy", 1 },
        { "Q1:open", "weak erase", 3 },
    };
    static const uint8_t data[] = { 0xFF, 0x5A };
    int n = fm_flux(data, 2, 30e-6, wd_buf);
    for (size_t i = 0; i < sizeof wf / sizeof wf[0]; i++) {
        bench_t b;
        bench_init(&b, NULL, true);
        const char *why = rw1050_fault(b.rw, wf[i].fault);
        if (why) { check(false, wf[i].fault, "not taken: %s", why); bench_free(&b); continue; }
        rw1050_start(b.rw);
        b.wd = wd_buf; b.nwd = n;
        bench_run(&b, 20 * US);
        probe_reset(&b);
        rw1050_drive(b.rw, "NWRT", DRV_LO);
        bench_run(&b, (ps_t)(wd_buf[n - 1] * 1e12) + 500 * US);
        probe_t *p = &b.pr;
        double ipk = fmax(p->ia_max, p->ib_max);
        char nm[48];
        snprintf(nm, sizeof nm, "fault: %s", wf[i].fault);
        bool ok = false;
        switch (wf[i].expect) {
        case 0: ok = p->ncur <= 1 || ipk < 0.5e-3; break;
        case 1: ok = p->busy.n == 0 && p->ie_max < 1e-3; break;
        case 2: ok = ipk > 0 && fabs(ipk - 3.9e-3) > 0.5e-3; break;
        case 3: ok = p->ie_max < 40e-3; break;
        }
        check(ok, nm, "%s: %d reversals, %.2f mA write, %.1f mA erase, busy edges %d", wf[i].what, p->ncur, ipk * 1e3,
              p->ie_max * 1e3, p->busy.n);
        bench_free(&b);
    }
    double wb, we;
    bench_t b;
    bench_init(&b, NULL, true);
    const char *w1 = rw1050_fault(b.rw, "R55=14.35k"), *w2 = rw1050_fault(b.rw, "C38=0.22u");
    if (w1 || w2) printf("      (%s)\n", w1 ? w1 : w2);
    rw1050_nominal_widths(b.rw, NULL, &wb, &we);
    check(fabs(wb - SN74123_K * 14.35e3 * 0.1e-6) < 1e-9 && fabs(we - SN74123_K * 13.3e3 * 0.22e-6) < 1e-9,
          "fault: nominal widths follow values", "busy %.1f us, erase delay %.1f us", wb * 1e6, we * 1e6);
    bench_free(&b);
}

/* ------------------------------------------------------------------------ */
/* On the TM50 mechanism block                                               */
/* ------------------------------------------------------------------------ */

/* The section's J6 linked to the TM50-1 block's (links/tm50.h), the spindle turning at 288 RPM
 * through a belt stand-in, a disk in, the lever down, the head on track 0. The mechanism runs in
 * the graph in 1 us slices, the section after it over the same slice (the head's runs hold 4 us). */
typedef struct {
    bench_t  b;
    block_t *m;
    block_t  belt;
    port_t   hub;
} tmbench_t;

static const block_class_t BELT_CLASS = { .type = "test-belt", .title = "belt" };

static bool tm_init(tmbench_t *t) {
    memset(t, 0, sizeof *t);
    if (!bench_init(&t->b, NULL, false)) return false;
    t->m = tm50_create();
    if (!t->m) return false;
    t->belt.cls = &BELT_CLASS;
    t->belt.self = t;
    snprintf(t->belt.name, sizeof t->belt.name, "belt");
    if (!port_init_wires(&t->hub, &t->belt, "HUB", SPINDLE_BELT_FAMILY, BELT_PINS) || !port_init_runs(&t->hub)) return false;
    t->belt.ports = &t->hub;
    t->belt.nports = 1;
    float rpm = 288.0f;
    pin_drive_samples(&t->hub, BELT_SPEED, &rpm, 1, 4e6, 0);
    graph_add(&t->b.g, t->m);
    graph_add(&t->b.g, &t->belt);
    if (!graph_link(&t->b.g, &t->hub, block_port(t->m, "HUB"))) return false;
    if (!tm50_insert_blank(t->m, false)) return false;
    tm50_set_lever(t->m, true);
    if (block_set(t->m, "head", "0")) return false;
    if (!graph_link(&t->b.g, &t->b.j6, block_port(t->m, "J6"))) return false;
    return rw1050_start(t->b.rw);
}

static void tm_run(tmbench_t *t, ps_t until) {
    while (rw1050_now(t->b.rw) < until) {
        ps_t to = rw1050_now(t->b.rw) + 1 * US;
        if (to > until) to = until;
        graph_run(&t->b.g, to);
        bench_run(&t->b, to);
    }
}

static void tm_free(tmbench_t *t) {
    graph_unlink(&t->b.g, &t->b.j6);
    graph_unlink(&t->b.g, &t->hub);
    bench_free(&t->b);
    port_free(&t->hub);
    TM50_BLOCK.destroy(t->m);
}

/* reversals of the surface's magnetization from sample a to sample b */
static int surface_reversals(const flux_track_t *f, long a, long b) {
    int n = 0;
    for (long i = a + 1; i <= b && i < f->samples; i++) if (flux_get(f, (int)i) != flux_get(f, (int)(i - 1))) n++;
    return n;
}

static void test_tm50(void) {
    printf("-- on the TM50-1 block\n");
    /* read: an FM pattern recorded all round track 0, 4 us cells */
    {
        tmbench_t t;
        if (!tm_init(&t)) { check(false, "tm50: bench", "no bench"); return; }
        static const uint8_t pat[] = { 0x00, 0xFF, 0xA5, 0x3C };
        int ncell = 52083;              /* 208.33 ms / 4 us */
        uint8_t *cells = calloc((size_t)ncell / 8 + 1, 1);
        for (int c = 0; c < ncell; c++) {
            int bit = c / 2, byte = bit / 8 % (int)sizeof pat;
            int one = c % 2 == 0 || (pat[byte] >> (7 - bit % 8) & 1);    /* clock cell, data cell */
            if (one) cells[c >> 3] |= (uint8_t)(0x80 >> (c & 7));
        }
        check(tm50_load_track(t.m, 0, cells, ncell), "tm50: track loaded", "%d cells", ncell);
        free(cells);
        ps_t a = 100 * US, z = 500 * US;
        tm_run(&t, a);
        probe_reset(&t.b);
        t.b.pr.win0 = a; t.b.pr.win1 = z;
        tm_run(&t, z);
        /* the surface passing under the head, one sample per 0.25 us at 288 RPM, against the
         * pulses that came out (the chain's 3.2 us delay moves the window) */
        const flux_track_t *f = tm50_surface(t.m, 0);
        long sa = (long)(a / 250000) - 13, sz = (long)(z / 250000) - 13;
        int want = f ? surface_reversals(f, sa, sz) : -1, got = falls(&t.b.pr.raw, a);
        check(want > 50 && abs(got - want) <= 1, "tm50: read back pulse for pulse",
              "%d RAW READ pulses for %d reversals under the head in %.0f us", got, want, (double)(z - a) * 1e-6);
        double tp1 = t.b.pr.tp1_max - t.b.pr.tp1_min;
        printf("INFO  tm50: TP1 %.0f mV p-p from the TM50 block's head (head_mv 4.0; Sams 300 mV)\n", tp1 * 1e3);
        check(t.b.pr.jw_steps == 0, "tm50: no write current while reading", "%d steps", t.b.pr.jw_steps);
        tm_free(&t);
    }
    /* write: FM data with the write gate on lays down one reversal per WD pulse; erase after
     * U15B's delay */
    {
        tmbench_t t;
        if (!tm_init(&t)) { check(false, "tm50: bench", "no bench"); return; }
        static const uint8_t data[] = { 0x00, 0xFF, 0x5A, 0x00, 0xFF, 0x5A };
        int n = fm_flux(data, (int)sizeof data, 40e-6, wd_buf);
        t.b.wd = wd_buf; t.b.nwd = n;
        tm_run(&t, 30 * US);
        probe_reset(&t.b);
        rw1050_drive(t.b.rw, "NWRT", DRV_LO);
        ps_t wg_on = rw1050_now(t.b.rw), wg_off = (ps_t)(wd_buf[n - 1] * 1e12) + 10 * US;
        tm_run(&t, wg_off);
        bool wrote = tm50_writing(t.m), erased = tm50_erasing(t.m);
        rw1050_drive(t.b.rw, "NWRT", DRV_HI);
        tm_run(&t, wg_off + 600 * US);
        const flux_track_t *f = tm50_surface(t.m, 0);
        int rev = f ? surface_reversals(f, (long)(wg_on / 250000), (long)(wg_off / 250000)) : -1;
        check(tm50_written(t.m) && wrote && abs(rev - n) <= 1, "tm50: write lays down the WD pulses",
              "%d WD pulses, %d reversals on the surface, %d head current reversals", n, rev, t.b.pr.ncur);
        check(!erased, "tm50: no erase before U15B's delay", "not erasing yet %.0f us after WG on (K R54 C38 = %.1f us)",
              (double)(wg_off - wg_on) * 1e-6, SN74123_K * 13.3e3 * 0.1e-6 * 1e6);
        check(tm50_erasing(t.m) && !tm50_writing(t.m), "tm50: erase on, write current off after WG",
              "erasing %d, writing %d, %.0f us after WG off (INT WRT BUSY holds)", tm50_erasing(t.m), tm50_writing(t.m), 600.0);
        tm_run(&t, wg_off + 1100 * US);
        check(!tm50_erasing(t.m), "tm50: erase off with INT WRT BUSY", "erasing %d", tm50_erasing(t.m));
        tm_free(&t);
    }
}

static void test_variants(void) {
    printf("-- open items\n");
    static const uint8_t data[] = { 0x00, 0xFF, 0xA5 };
    bench_t b;
    rw1050_variant_t v = { .c2_68pf = true };
    if (!bench_init(&b, &v, true)) return;
    int n = fm_flux(data, 3, 20e-6, tt_buf);
    b.head.tt = tt_buf; b.head.ntt = n;
    b.pr.win0 = 60 * US; b.pr.win1 = 200 * US;
    bench_run(&b, (ps_t)(tt_buf[n - 1] * 1e12 + 15e6));
    printf("INFO  C2 68 pF (Atari sheet as read): TP1 %.1f mV p-p with the head that gives 300 mV with .68 uF (Sams)\n",
           (b.pr.tp1_max - b.pr.tp1_min) * 1e3);
    bench_free(&b);
}

int main(void) {
    clock_t c0 = clock();
    test_oneshots();
    test_amps();
    test_dc();
    test_read();
    test_write();
    test_faults();
    test_tm50();
    test_variants();
    printf("%d checks, %d failed (%.1f s)\n", checks, fails, (double)(clock() - c0) / CLOCKS_PER_SEC);
    return fails ? 1 : 0;
}
