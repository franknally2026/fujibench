/* a1050_supply_test.c - the 1050's power section on the bench, fed by the Atari 9 V AC adapter
 * through a cable into J13, to show that the rails come up with the adapter plugged in and go
 * down when it is pulled out, the wall plug or the power switch is off, or the winding is dead.
 *
 * The test fixture is a block holding only the 1050's supply section, read from the net list in
 * ~/git/AtariSim/a1050_dev/netlist_official/circuit.json (Atari's drawing, sheet 4 and the rail
 * users on sheets 1 and 3), with the Sams Computerfacts CD13 reading (netlist_sams/) as a variant:
 *
 *   J13 1 (PIN) ---------------------------- AC1 ---+--|>|-- CR17 --+-- VRAW (Q7 IN) -- C67 4700u, C63 .1
 *   J13 2/3 (SLEEVE) -- S1 ----------------- AC2 ---+--|>|-- CR18 --+
 *   C62 .1 AC1-AC2;  CR20 GND->AC1, CR19 GND->AC2 (the bridge's low side)
 *   doubler: CR15 VRAW -> N_C71_P;  C71 4700u N_C71_P(+) to AC2;  CR16 N_C71_P -> N_Q8_IN (Q8 IN),
 *            C68 4700u, C66 .1
 *   Q7 7805 -> +5V: C69 47u, C64 .1, R70 180 + CR21 POWER LED, the logic
 *   Q8 7812 -> +12V: C70 47u, C65 .1, C42 47u, C55 .01, the stepper and spindle motor
 *   L4 100u +12V -> +12VF: C21 4.7u, C1 C12 C14 C19 .01, the read chain (U22, U23, U24)
 *   Q3 2N4403 +12VF -> +12VS (switched on by Q2 from RESET): R35 1k to GND, R6 360 -> +6V,
 *   CR11 6.2 V zener on +6V, C23 .01; +6V: C6 C13 C22 .01.
 *
 * The Sams variant ("sams"): C68 and C71 6800 uF (Sams: "6800uF (4700uF in some versions)"),
 * and the motor and stepper on L4's far side (Sams' SRC2_12V) instead of on the regulator's
 * output. Which of the two splits of the +12 V rail is right is OPEN (compare_official_vs_sams.txt).
 *
 * What is not in the net list, and what stands in for it (see NOTES.md):
 * - MR501 / BY251 bridge diodes and the 1N4001 / 1N5392 doubler diodes: fujibench's 1N4001 model.
 * - The regulators: chips/reg78xx (ST L78 L7805C / L7812C table values).
 * - Q3 as a closed switch of 2 ohm while +5V is above 4.5 V (RESET's 555 delay is not modelled).
 * - The loads the net list cannot give (chip supply currents, the motor and stepper): resistors,
 *   set per test as named conditions. The idle and busy conditions are FITTED so the raw rails
 *   land on the two pairs Sams prints (p. 6: 11.1 V / 22.4 V; schematic: 9.8 V / 17.8 V); the
 *   ripple that follows is the model's prediction, compared with Sams' printed 80 mV / 150 mV.
 *
 * Usage: a1050_supply_test [r5 r12 r12f]  (extra: a single operating point at those loads) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "analog.h"
#include "blocks/atari_9vac/atari_9vac.h"
#include "chips/reg78xx.h"
#include "graph/block.h"
#include "links/ac_power_9v.h"

static int fails;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL: %s\n", what); fails++; } else printf("  ok: %s\n", what); } while (0)

#define DT_PS 25000000u                   /* the adapter's sample period: 25 us */
#define DT    25e-6

enum { V_VRAW, V_Q8IN, V_5, V_12, V_12F, V_12S, V_6, V_NUM };
static const char *const VNAME[V_NUM] = { "VRAW", "N_Q8_IN", "+5V", "+12V", "+12VF", "+12VS", "+6V" };

typedef struct {
    double lo[V_NUM], hi[V_NUM], sum[V_NUM];
    double ac_sq;                       /* the jack's terminal voltage squared, summed */
    double ac1_lo, ac1_hi;              /* AC1 against the board's GND (Sams' AC1 waveform) */
    double led_i;
    long   n;
} stats_t;

typedef struct {
    block_t blk;
    port_t  j13;
    an_ckt_t c;
    reg78xx_t q7, q8;
    int node[V_NUM], n_ac1, n_j2, n_led;
    an_elem_t *xfmr, *s1, *q7in, *q7out, *q8in, *q8out, *q3, *rl5, *rl12, *rl12f;
    bool s1_on, q3_on, sams;
    stats_t st;
} sup_t;

static ps_t sup_step(block_t *b);
static const block_class_t SUPPLY_FIXTURE = { .type = "a1050-supply-fixture", .title = "1050 supply section (test)", .step = sup_step };

static an_elem_t *add(an_ckt_t *c, int kind, const char *ref, const char *a, const char *b, double v) {
    int k = an_add(c, kind, ref, an_node(c, a), an_node(c, b), 0, v);
    return &c->e[k];
}

static void build(sup_t *s, bool sams, double r5, double r12, double r12f) {
    an_ckt_t *c = &s->c;
    an_init(c);
    c->gmin = 1e-8;          /* 10 nS (100 Mohm) from every node to ground: the bridge leaves AC1/AC2 floating between conduction */
    c->be = true;            /* backward Euler: the trapezoidal rule rings on the doubler once the source is gone */
    s->sams = sams;
    double cdbl = sams ? 6800e-6 : 4700e-6;
    s->xfmr = add(c, AN_V, "XFMR", "AC1", "N_J13_2", 0);          /* the adapter, through the cable */
    s->xfmr->p[0] = 1;
    s->s1 = add(c, AN_R, "S1", "N_J13_2", "AC2", 0.01);
    add(c, AN_C, "C62", "AC1", "AC2", 0.1e-6);
    const char *br[4][3] = { { "CR17", "AC1", "VRAW" }, { "CR18", "AC2", "VRAW" }, { "CR19", "GND", "AC2" }, { "CR20", "GND", "AC1" } };
    for (int i = 0; i < 4; i++) add(c, AN_D, br[i][0], br[i][1], br[i][2], 0)->dio = AN_1N4001;
    add(c, AN_C, "C67", "VRAW", "GND", 4700e-6);
    add(c, AN_C, "C63", "VRAW", "GND", 0.1e-6);
    add(c, AN_D, "CR15", "VRAW", "N_C71_P", 0)->dio = AN_1N4001;
    add(c, AN_C, "C71", "N_C71_P", "AC2", cdbl);
    add(c, AN_D, "CR16", "N_C71_P", "N_Q8_IN", 0)->dio = AN_1N4001;
    add(c, AN_C, "C68", "N_Q8_IN", "GND", cdbl);
    add(c, AN_C, "C66", "N_Q8_IN", "GND", 0.1e-6);
    /* Q7: its input current drawn from VRAW, its output a source behind RO = 17 mOhm */
    s->q7in = add(c, AN_I, "Q7.IN", "VRAW", "GND", 0);
    s->q7out = add(c, AN_V, "Q7.OUT", "+5V", "GND", 0);
    s->q7out->p[0] = 0.017;
    add(c, AN_C, "C69", "+5V", "GND", 47e-6);
    add(c, AN_C, "C64", "+5V", "GND", 0.1e-6);
    add(c, AN_R, "R70", "+5V", "N_CR21_A", 180);
    add(c, AN_D, "CR21", "N_CR21_A", "GND", 0)->dio = AN_LED_RED;
    s->rl5 = add(c, AN_R, "LOAD5", "+5V", "GND", r5);
    s->q8in = add(c, AN_I, "Q8.IN", "N_Q8_IN", "GND", 0);
    s->q8out = add(c, AN_V, "Q8.OUT", "+12V", "GND", 0);
    s->q8out->p[0] = 0.018;
    add(c, AN_C, "C70", "+12V", "GND", 47e-6);
    add(c, AN_C, "C65", "+12V", "GND", 0.1e-6);
    add(c, AN_C, sams ? "C42(SRC2)" : "C42", sams ? "+12VF" : "+12V", "GND", 47e-6);
    add(c, AN_C, "C55", sams ? "+12VF" : "+12V", "GND", 0.01e-6);
    add(c, AN_L, "L4", "+12V", "+12VF", 100e-6);
    s->rl12 = add(c, AN_R, "LOAD12", sams ? "+12VF" : "+12V", "GND", r12);    /* stepper + motor */
    add(c, AN_C, "C21", "+12VF", "GND", 4.7e-6);
    add(c, AN_C, "C1+C12+C14+C19", "+12VF", "GND", 0.04e-6);
    s->rl12f = add(c, AN_R, "LOAD12F", "+12VF", "GND", r12f);                  /* read chain */
    s->q3 = add(c, AN_R, "Q3", "+12VF", "+12VS", 2.0);
    add(c, AN_R, "R35", "+12VS", "GND", 1000);
    add(c, AN_C, "C23", "+12VS", "GND", 0.01e-6);
    add(c, AN_R, "R6", "+12VS", "+6V", 360);
    add(c, AN_Z, "CR11", "GND", "+6V", 0)->dio = an_zener(6.2);
    add(c, AN_C, "C6+C13+C22", "+6V", "GND", 0.03e-6);
    for (int i = 0; i < V_NUM; i++) s->node[i] = an_node(c, VNAME[i]);
    s->n_ac1 = an_node(c, "AC1");
    s->n_j2 = an_node(c, "N_J13_2");
    s->n_led = an_node(c, "N_CR21_A");
    reg78xx_init(&s->q7, &REG_L7805C);
    reg78xx_init(&s->q8, &REG_L7812C);
    s->s1_on = true;
    s->q3_on = false;
    s->q3->fault = AN_OPEN;
    an_tran_begin(c, DT);
}

static double v(const sup_t *s, int which) { return an_v(&s->c, s->node[which]); }

/* One sample: the source from the cable (or none), the regulators, then the circuit. */
static void sample(sup_t *s, ps_t t) {
    an_ckt_t *c = &s->c;
    const ac9v_source_t *src = ac9v_source(&s->j13);
    double emf;
    bool live = src && ac9v_sample(port_in_run(&s->j13, AC9V_PIN), t, &emf);
    int want = live ? AN_OK : AN_OPEN;
    if (s->xfmr->fault != want || (live && s->xfmr->p[0] != src->r_ohm)) {
        s->xfmr->fault = want;
        if (live) s->xfmr->p[0] = src->r_ohm;
        an_changed(c);
    }
    if (live) s->xfmr->value = emf;
    int sw = s->s1_on ? AN_OK : AN_OPEN;
    if (s->s1->fault != sw) { s->s1->fault = sw; an_changed(c); }
    /* Q3: on once +5V is up (RESET high), off below */
    bool q3 = v(s, V_5) > 4.5;
    if (q3 != s->q3_on) { s->q3_on = q3; s->q3->fault = q3 ? AN_OK : AN_OPEN; an_changed(c); }
    /* the regulators: output current through RO from the last solve */
    double i5 = (s->q7out->value - v(s, V_5)) / s->q7out->p[0];
    double i12 = (s->q8out->value - v(s, V_12)) / s->q8out->p[0];
    s->q7out->value = reg78xx_eval(&s->q7, v(s, V_VRAW), i5);
    s->q8out->value = reg78xx_eval(&s->q8, v(s, V_Q8IN), i12);
    s->q7in->value = s->q7.iin;
    s->q8in->value = s->q8.iin;
    if (!an_tran_step(c)) {
        for (int i = 1; i < c->nnodes; i++) printf("    %s = %.4f\n", c->node_name[i] ? c->node_name[i] : "(internal)", an_v(c, i));
        printf("    q7 %.4f q8 %.4f q3 %d\n", s->q7out->value, s->q8out->value, s->q3_on);
        printf("FAIL: the circuit did not solve at t = %.6f s\n", (double)t * 1e-12); fails++; exit(1); }
    stats_t *st = &s->st;
    for (int i = 0; i < V_NUM; i++) {
        double x = v(s, i);
        if (x < st->lo[i]) st->lo[i] = x;
        if (x > st->hi[i]) st->hi[i] = x;
        st->sum[i] += x;
    }
    double ac = an_v(c, s->n_ac1) - an_v(c, s->n_j2);
    st->ac_sq += ac * ac;
    double a1 = an_v(c, s->n_ac1);
    if (a1 < st->ac1_lo) st->ac1_lo = a1;
    if (a1 > st->ac1_hi) st->ac1_hi = a1;
    st->led_i += (v(s, V_5) - an_v(c, s->n_led)) / 180.0;
    st->n++;
}

static ps_t sup_step(block_t *b) {
    sup_t *s = b->self;
    for (int j = 0; j < AC9V_SPAN; j++) sample(s, b->now + (ps_t)j * DT_PS);
    return b->now + (ps_t)AC9V_SPAN * DT_PS;
}

static void stats_reset(stats_t *st) {
    memset(st, 0, sizeof *st);
    for (int i = 0; i < V_NUM; i++) { st->lo[i] = 1e9; st->hi[i] = -1e9; }
    st->ac1_lo = 1e9; st->ac1_hi = -1e9;
}
static double mean(const stats_t *st, int i) { return st->n ? st->sum[i] / st->n : 0; }
static double pp(const stats_t *st, int i) { return st->hi[i] - st->lo[i]; }

static void run(graph_t *g, sup_t *s, double seconds, bool measure_last_half) {
    ps_t until = g->now + (ps_t)(seconds * 1e12 + 0.5);
    if (measure_last_half) {
        graph_run(g, until - (ps_t)(seconds * 0.5e12));
        stats_reset(&s->st);
    }
    graph_run(g, until);
}

static void report(const char *what, const sup_t *s) {
    const stats_t *st = &s->st;
    printf("%s\n", what);
    for (int i = 0; i < V_NUM; i++)
        printf("    %-8s mean %7.3f V  min %7.3f  max %7.3f  p-p %7.1f mV\n", VNAME[i], mean(st, i), st->lo[i], st->hi[i],
               pp(st, i) * 1e3);
    printf("    jack     %.2f V AC rms;  AC1 against GND %.2f .. %.2f V (%.1f V p-p)\n", st->n ? sqrt(st->ac_sq / st->n) : 0,
           st->ac1_lo, st->ac1_hi, st->ac1_hi - st->ac1_lo);
    printf("    Q7 out %.3f A, Q8 out %.3f A, POWER LED %.1f mA\n", s->q7.iout, s->q8.iout, st->n ? st->led_i / st->n * 1e3 : 0);
}

/* After the supply has been cut (unplugged, mains off, S1 off, a dead winding): +5V leaves
 * regulation within 100 ms, +12V within a second (the doubler's 4700 uF carries it longer), and
 * every regulated rail is below 0.5 V five seconds on, the caps drained by the loads alone. The
 * raw caps keep a volt or two once the regulators stop drawing, as real ones do. */
static void cut(graph_t *g, sup_t *s, const char *how) {
    char what[160];
    run(g, s, 0.1, true);
    snprintf(what, sizeof what, "%s: +5V out of regulation within 100 ms (%.2f V)", how, s->st.hi[V_5]);
    CHECK(s->st.hi[V_5] < REG_L7805C.vo_min, what);
    run(g, s, 0.9, true);
    snprintf(what, sizeof what, "%s: +12V out of regulation within 1 s (%.2f V)", how, s->st.hi[V_12]);
    CHECK(s->st.hi[V_12] < REG_L7812C.vo_min, what);
    run(g, s, 4.0, true);
    double top = 0;
    for (int i = V_5; i < V_NUM; i++) if (s->st.hi[i] > top) top = s->st.hi[i];
    snprintf(what, sizeof what, "%s: every regulated rail below 0.5 V 3 to 5 s on (highest %.2f V; left on the raw caps: "
             "VRAW %.2f V, N_Q8_IN %.2f V)", how, top, s->st.hi[V_VRAW], s->st.hi[V_Q8IN]);
    CHECK(top < 0.5, what);
}

static sup_t *fixture(graph_t *g, bool sams, double r5, double r12, double r12f) {
    sup_t *s = calloc(1, sizeof *s);
    s->blk.cls = &SUPPLY_FIXTURE;
    s->blk.self = s;
    snprintf(s->blk.name, sizeof s->blk.name, "1050 supply");
    port_init_wires(&s->j13, &s->blk, "J13", AC9V_FAMILY, AC9V_PINS);
    s->blk.ports = &s->j13;
    s->blk.nports = 1;
    build(s, sams, r5, r12, r12f);
    stats_reset(&s->st);
    graph_add(g, &s->blk);
    return s;
}

static void fixture_free(graph_t *g, sup_t *s) {
    graph_remove(g, &s->blk);
    an_free(&s->c);
    port_free(&s->j13);
    free(s);
}

/* The loads (ohms) of the two named conditions, fitted to Sams' printed raw rails; see the header
 * and NOTES.md. LOAD12F stands for the read chain's three chips (U22 LM733, U23 NE592, U24 LM311):
 * 40 mA, an ASSUMPTION (their data sheets were not fetched). */
#define R12F 300.0
#define IDLE_R5 5.5         /* 0.91 A on +5V (the logic; the LED's 17 mA is R70/CR21) */
#define IDLE_R12 150.0      /* 0.08 A on +12V: motor off, stepper idle */
#define BUSY_R5 5.5
#define BUSY_R12 22.0       /* 0.55 A on +12V: motor and stepper on */

int main(int argc, char **argv) {
    graph_t g;
    graph_init(&g);
    block_t *x = atari_9vac_create();
    graph_add(&g, x);
    port_t *plug = block_port(x, "PLUG");

    if (argc == 4) {             /* one operating point, for fitting */
        sup_t *s = fixture(&g, false, atof(argv[1]), atof(argv[2]), atof(argv[3]));
        graph_link(&g, plug, &s->j13);
        run(&g, s, 3.0, true);
        report("operating point", s);
        fixture_free(&g, s);
        x->cls->destroy(x);
        return 0;
    }

    /* ---- Atari's net list, idle: plugged in, the rails come up ---- */
    sup_t *s = fixture(&g, false, IDLE_R5, IDLE_R12, R12F);
    CHECK(graph_link(&g, plug, &s->j13) != NULL, "the adapter's plug goes into J13");
    run(&g, s, 3.0, true);
    report("official net list, idle (plugged in, S1 on, 1.5 s to 3 s):", s);
    stats_t *st = &s->st;
    CHECK(st->lo[V_5] >= REG_L7805C.vo_min && st->hi[V_5] <= REG_L7805C.vo_max, "+5V within the L7805C's 4.75..5.25 V");
    CHECK(st->lo[V_12] >= REG_L7812C.vo_min && st->hi[V_12] <= REG_L7812C.vo_max, "+12V within the L7812C's 11.4..12.6 V");
    CHECK(fabs(mean(st, V_12F) - mean(st, V_12)) < 0.1, "+12VF follows +12V through L4");
    CHECK(mean(st, V_12S) > 11.5 && mean(st, V_12S) < 12.0, "+12VS up through Q3 (Sams: 11.8 V at U21 pin 1)");
    CHECK(fabs(mean(st, V_6) - 6.2) < 0.3, "+6V held by CR11 (Sams: 6.0 V, zener 6.2 V)");
    CHECK(fabs(mean(st, V_VRAW) - 11.1) < 0.5, "VRAW near Sams p. 6 (11.1 V)");
    CHECK(fabs(mean(st, V_Q8IN) - 22.4) < 1.0, "doubler near Sams p. 6 (22.4 V)");
    CHECK(mean(st, V_Q8IN) - st->lo[V_Q8IN] < 2 * pp(st, V_Q8IN) && st->lo[V_Q8IN] - mean(st, V_12) > REG_L7812C.vd,
          "the 7812 stays out of dropout");
    double led = st->led_i / st->n * 1e3;
    CHECK(led > 10 && led < 20, "the POWER LED lit (R70 180 ohm)");
    double idle_rip_raw = pp(st, V_VRAW), idle_rip_dbl = pp(st, V_Q8IN);

    /* ---- unplug: everything goes down ---- */
    graph_unlink(&g, &s->j13);
    cut(&g, s, "unplugged");
    report("unplugged, 3 s to 5 s after:", s);
    CHECK(s->j13.in[AC9V_PIN] == DRV_Z && s->j13.in[AC9V_SLEEVE] == DRV_Z, "unplugged: J13 sees no supply");

    /* ---- plugged back: up again ---- */
    graph_link(&g, plug, &s->j13);
    run(&g, s, 2.0, true);
    CHECK(s->st.lo[V_5] >= REG_L7805C.vo_min && s->st.lo[V_12] >= REG_L7812C.vo_min, "plugged back in: +5V and +12V back");

    /* ---- the wall plug ---- */
    block_set(x, "mains", "off");
    cut(&g, s, "adapter out of the wall");
    block_set(x, "mains", "on");
    run(&g, s, 2.0, true);
    CHECK(s->st.lo[V_5] >= REG_L7805C.vo_min, "back in the wall: up");

    /* ---- S1, the 1050's own power switch ---- */
    s->s1_on = false;
    cut(&g, s, "S1 off (it breaks AC2)");
    s->s1_on = true;
    run(&g, s, 2.0, true);
    CHECK(s->st.lo[V_5] >= REG_L7805C.vo_min && s->st.lo[V_12] >= REG_L7812C.vo_min, "S1 on: up");

    /* ---- the adapter's faults ---- */
    block_set(x, "fault", "open-winding");
    cut(&g, s, "open winding");
    block_set(x, "fault", "low-output");
    block_set(x, "low_ratio", "0.5");
    run(&g, s, 3.0, true);
    report("low output (EMF x 0.5 = 6.0 V rms open circuit), idle:", s);
    CHECK(s->st.lo[V_Q8IN] - s->st.hi[V_12] < REG_L7812C.vd + 0.01 && s->st.lo[V_12] < REG_L7812C.vo_min,
          "low output: the 7812 drops out, +12V sags below 11.4 V");
    CHECK(s->st.lo[V_5] < REG_L7805C.vo_min, "low output: +5V out of regulation");
    /* where each rail gives out, as the EMF falls */
    double first12 = 0, first5 = 0;
    for (int k = 95; k >= 40; k -= 5) {
        char r[8];
        snprintf(r, sizeof r, "%.2f", k / 100.0);
        block_set(x, "low_ratio", r);
        run(&g, s, 2.0, true);
        if (!first12 && s->st.lo[V_12] < REG_L7812C.vo_min) first12 = k / 100.0;
        if (!first5 && s->st.lo[V_5] < REG_L7805C.vo_min) first5 = k / 100.0;
    }
    printf("low output, idle: +12V leaves 11.4 V at EMF x %.2f (%.1f V rms), +5V leaves 4.75 V at x %.2f (%.1f V rms)\n",
           first12, 12 * first12, first5, 12 * first5);
    CHECK(first12 > 0 && first12 < 0.95 && first5 > 0 && first5 < 0.95, "low output: both rails hold at x 0.95 and give out further down");
    block_set(x, "fault", "none");
    run(&g, s, 2.0, true);
    CHECK(s->st.lo[V_5] >= REG_L7805C.vo_min && s->st.lo[V_12] >= REG_L7812C.vo_min, "fault cleared: up");

    /* ---- busy: motor and stepper on ---- */
    s->rl12->value = BUSY_R12;
    an_changed(&s->c);
    run(&g, s, 3.0, true);
    report("official net list, busy (+12V motor and stepper on):", s);
    st = &s->st;
    CHECK(st->lo[V_5] >= REG_L7805C.vo_min && st->lo[V_12] >= REG_L7812C.vo_min, "busy: +5V and +12V in regulation");
    CHECK(fabs(mean(st, V_VRAW) - 9.8) < 0.6, "busy: VRAW near the schematic's 9.8 V");
    CHECK(fabs(mean(st, V_Q8IN) - 17.8) < 1.0, "busy: doubler near the schematic's 17.8 V");
    printf("ripple p-p: VRAW idle %.0f mV busy %.0f mV (Sams 80 mV); doubler idle %.0f mV busy %.0f mV (Sams 150 mV)\n",
           idle_rip_raw * 1e3, pp(st, V_VRAW) * 1e3, idle_rip_dbl * 1e3, pp(st, V_Q8IN) * 1e3);
    /* Sams' printed ripple cannot be had with this load: 80 mV on 4700 uF at 120 Hz is about 45 mA
     * (I = C dV f), against the 0.9 A the 7805 must give for VRAW to sit at Sams' 11.1 V. The
     * test holds the model to its own physics: the ripple is of the size the charge drawn between
     * peaks makes, VRAW's at most I / (120 Hz C), the doubler's at most I / (60 Hz C). */
    CHECK(idle_rip_raw < (s->q7.iout + 0.2) / (120 * 4700e-6) && idle_rip_raw > 0.3, "idle: VRAW ripple of the size its load makes");
    CHECK(idle_rip_dbl < 0.15 / (60 * 4700e-6) && idle_rip_dbl > 0.15, "idle: doubler ripple of the size its load makes");
    CHECK(idle_rip_dbl < 4 * 0.150, "idle: doubler ripple within 4x of Sams' 150 mV");
    double ac_rms = sqrt(st->ac_sq / st->n);
    CHECK(ac_rms > 9.5 && ac_rms < 11.5, "the pack's output under the drive's load near Sams' 10.9 V AC");
    CHECK(st->ac1_lo > -1.5 && st->ac1_lo < -0.5, "AC1 bottoms out one diode drop below GND (Sams: -1.0 V)");
    fixture_free(&g, s);

    /* ---- Sams' reading: the other +12 V split and 6800 uF ---- */
    s = fixture(&g, true, BUSY_R5, BUSY_R12, R12F);
    graph_link(&g, plug, &s->j13);
    run(&g, s, 3.0, true);
    report("Sams' net list, busy (motor and stepper behind L4, C68/C71 6800 uF):", s);
    st = &s->st;
    CHECK(st->lo[V_5] >= REG_L7805C.vo_min && st->lo[V_12] >= REG_L7812C.vo_min, "Sams variant: +5V and +12V in regulation");
    CHECK(mean(st, V_12F) < mean(st, V_12) && mean(st, V_12) - mean(st, V_12F) < 0.2,
          "Sams variant: the motor's current through L4 (its DC drop small)");
    graph_unlink(&g, &s->j13);
    cut(&g, s, "Sams variant, unplugged");

    char why[200];
    CHECK(graph_audit(&g, why, sizeof why) == 0, "graph audit clean");
    fixture_free(&g, s);
    x->cls->destroy(x);
    printf("%s\n", fails ? "a1050_supply: FAILED" : "a1050_supply: all passed");
    return fails != 0;
}
