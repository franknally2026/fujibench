/* spindle_rig.c - the 1050 spindle servo test rig: see spindle_rig.h. */
#include "spindle_rig.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "analog.h"
#include "links/chip_pins.h"
#include "links/spindle_belt.h"
#include "links/tm50_motor.h"
#include "blocks/lm2917/lm2917.h"
#include "blocks/tm50_spindle/tm50_spindle.h"

#define DT_PS  5000000ull                 /* 5 us */
#define DT     5e-6

/* TIP110 dies (see spindle_rig.h). */
static const an_bjt_model_t TIP110_DRIVER = { 1e-13, 60, 1, 100, 2e-11, 1e-11 };
static const an_bjt_model_t TIP110_OUTPUT = { 5e-13, 60, 1, 100, 1e-10, 5e-11 };

/* U5 pins the board solves for, and how it stands for each */
enum { PI_2, PI_3, PI_4, PI_10, PI_N };

struct rig {
    block_t   blk;                          /* the board */
    port_t    j1;
    block_t  *u5;
    block_t  *spindle;
    block_t   mech;                         /* the mechanism stand-in */
    port_t    hub;
    graph_t   g;
    an_ckt_t  c;
    bool      dc_done;
    rig_cfg_t cfg;
    bool      motor_on;
    /* sources */
    int e_i[PI_N];                          /* U5 current pins 2, 3, 4, 10 */
    int e_v5, e_i8, e_v8, e_i9, e_v9;
    int e_m1, e_m2, e_tach, e_ctl;
    int n_u5[15];                           /* the node under each U5 pin */
    int n_m1, n_m2, n_j1_3;
    pin_run_t pres[15];                     /* what the board presents on U5's pins */
};

static const block_class_t RIG_BOARD, RIG_MECH;

static int N(rig_t *r, const char *name) { return an_node(&r->c, name); }

static int part(rig_t *r, int kind, const char *ref, const char *a, const char *b, double v) {
    return an_add(&r->c, kind, ref, N(r, a), N(r, b), 0, v);
}

static void build(rig_t *r) {
    an_ckt_t *c = &r->c;
    an_init(c);
    c->be = true;
    an_add(c, AN_V, "+12V", N(r, "+12V"), 0, 0, 12.0);
    an_add(c, AN_V, "+12VS", N(r, "+12VS"), 0, 0, 11.9);
    int l6 = part(r, AN_L, "L6", "+12V", "Q6C", 3.3e-6);
    c->e[l6].p[0] = 0.05;
    part(r, AN_C, "C43", "Q6C", "0", 47e-6);
    part(r, AN_R, "R61", "+12V", "U5_9", 470);
    part(r, AN_C, "C51", "U5_9", "0", 1e-6);
    part(r, AN_R, "R66", "U5_9", "VR2_TOP", 402);
    int vr2 = an_add(c, AN_POT, "VR2", N(r, "VR2_BOT"), N(r, "VR2_TOP"), N(r, "U5_10"), 2000);
    c->e[vr2].p[0] = r->cfg.vr2;
    part(r, AN_D, "CR22", "VR2_BOT", "0", 0);
    part(r, AN_R, "R68", "U5_9", "U5_11", 1e6);
    part(r, AN_R, "R69", "J1_3", "U5_11", 20e3);
    part(r, AN_C, "C50", "U5_11", "0", 0.01e-6);
    part(r, AN_C, "C47", "U5_2", "0", 0.01e-6);
    part(r, AN_R, "R81", "U5_3", "0", r->cfg.r81);
    part(r, AN_C, "C72", "U5_3", "DRIVE", 0.022e-6);
    part(r, AN_R, "R71", "U5_3", "R71_C46", 1e6);
    part(r, AN_C, "C46", "R71_C46", "DRIVE", 0.1e-6);
    part(r, AN_R, "R65", "U5_5", "0", 470);
    part(r, AN_C, "C48", "DRIVE", "0", 0.01e-6);
    part(r, AN_C, "C49", "+12VS", "DRIVE", 150e-12);
    part(r, AN_R, "R62", r->cfg.r62_to_gnd ? "0" : "+12VS", "DRIVE", 1000);
    an_add(c, AN_NPN, "Q4", N(r, "DRIVE"), N(r, "Q4B"), 0, 0);              /* C B E */
    part(r, AN_R, "R63", "MCTL", "Q4B", 4700);
    part(r, AN_R, "R64", "MOTOR_RET", "Q4B", 4700);
    if (!r->cfg.q6_open && !r->cfg.q6_short) {
        int qa = an_add(c, AN_NPN, "Q6A", N(r, "Q6C"), N(r, "DRIVE"), N(r, "Q6M"), 0);
        int qb = an_add(c, AN_NPN, "Q6B", N(r, "Q6C"), N(r, "Q6M"), N(r, "MOTOR+"), 0);
        c->e[qa].bjt = TIP110_DRIVER;
        c->e[qb].bjt = TIP110_OUTPUT;
        part(r, AN_R, "Q6R1", "DRIVE", "Q6M", 8000);
        part(r, AN_R, "Q6R2", "Q6M", "MOTOR+", 120);
    } else if (r->cfg.q6_short) {
        part(r, AN_R, "Q6CE", "Q6C", "MOTOR+", 0.05);
        part(r, AN_R, "Q6BE", "DRIVE", "MOTOR+", 8120);          /* the shunt resistors stay */
    } else {
        part(r, AN_R, "Q6BE", "DRIVE", "MOTOR+", 8120);          /* C-E open: the base resistors */
    }
    part(r, AN_C, "C44", "MOTOR+", "MOTOR_RET", 2.2e-6);
    part(r, AN_C, "C45", "MOTOR+", "MOTOR_RET", 0.1e-6);
    part(r, AN_D, "CR14", "MOTOR_RET", "MOTOR+", 0);
    part(r, AN_R, "R80", "MOTOR_RET", "0", 1.0);
    part(r, AN_R, "R79", "MOTOR+", "LED_A", 360);
    int led = part(r, AN_D, "LED", "LED_A", "0", 0);
    c->e[led].dio = AN_LED_RED;
    r->e_ctl = an_add(c, AN_V, "MCTL", N(r, "MCTL"), 0, 0, 3.2);

    /* U5 */
    static const int ipin[PI_N] = { 2, 3, 4, 10 };
    static const char *const inode[PI_N] = { "U5_2", "U5_3", "U5_3", "U5_10" };
    for (int i = 0; i < PI_N; i++) r->e_i[i] = an_add(c, AN_I, "U5i", 0, N(r, inode[i]), 0, 0);
    r->e_v5 = an_add(c, AN_V, "U5.5", N(r, "U5_5"), 0, 0, 0);
    r->e_i8 = an_add(c, AN_I, "U5.8i", 0, N(r, "DRIVE"), 0, 0);
    r->e_v8 = an_add(c, AN_V, "U5.8v", N(r, "DRIVE"), 0, 0, 0);
    r->e_i9 = an_add(c, AN_I, "U5.9i", 0, N(r, "U5_9"), 0, 0);
    r->e_v9 = an_add(c, AN_V, "U5.9v", N(r, "U5_9"), 0, 0, 0);
    c->e[r->e_v5].fault = c->e[r->e_v8].fault = c->e[r->e_v9].fault = AN_OPEN;
    (void)ipin;
    memset(r->n_u5, 0, sizeof r->n_u5);
    r->n_u5[2] = N(r, "U5_2"); r->n_u5[3] = r->n_u5[4] = N(r, "U5_3"); r->n_u5[5] = N(r, "U5_5");
    r->n_u5[8] = N(r, "DRIVE"); r->n_u5[9] = N(r, "U5_9"); r->n_u5[10] = N(r, "U5_10");
    r->n_u5[11] = N(r, "U5_11");

    /* J1: the motor's current and the tachometer's voltage */
    r->e_m1 = an_add(c, AN_I, "J1.1", 0, N(r, "MOTOR+"), 0, 0);
    r->e_m2 = an_add(c, AN_I, "J1.2", 0, N(r, "MOTOR_RET"), 0, 0);
    r->e_tach = an_add(c, AN_V, "J1.3", N(r, "J1_3"), 0, 0, 0);
    c->e[r->e_tach].fault = AN_OPEN;
    r->n_m1 = N(r, "MOTOR+"); r->n_m2 = N(r, "MOTOR_RET"); r->n_j1_3 = N(r, "J1_3");
}

/* A source that is there or not. */
static void source(rig_t *r, int e, bool there, double v) {
    an_elem_t *x = &r->c.e[e];
    int f = there ? AN_OK : AN_OPEN;
    if (x->fault != f) { x->fault = f; an_changed(&r->c); }
    x->value = there ? v : 0;
}

static double last(const pin_run_t *p) { return p && p->n ? p->v[p->n - 1] : NAN; }

static void present(rig_t *r, int k, double v, bool sum, ps_t at) {
    pin_run_t *p = &r->pres[k];
    p->v[0] = (float)v;
    p->n = 1;
    p->rate = 1.0 / DT;
    p->at = at;
    p->seq++;
    p->sum = sum;
    port_present_run(&r->u5->ports[0], k, p);
}

static ps_t board_step(block_t *b) {
    rig_t *r = b->self;
    an_ckt_t *c = &r->c;
    ps_t t = b->now + DT_PS;
    port_t *u = &r->u5->ports[0];

    /* what U5 and the motor put out over this step */
    static const int ipin[PI_N] = { 2, 3, 4, 10 };
    for (int i = 0; i < PI_N; i++) {
        const pin_run_t *p = &u->run[ipin[i]];
        c->e[r->e_i[i]].value = p->n && p->sum ? last(p) : 0;
    }
    const pin_run_t *p5 = &u->run[5], *p8 = &u->run[8], *p9 = &u->run[9];
    source(r, r->e_v5, p5->n && !p5->sum, last(p5));
    source(r, r->e_v8, p8->n && !p8->sum, last(p8));
    c->e[r->e_i8].value = p8->n && p8->sum ? last(p8) : 0;
    source(r, r->e_v9, p9->n && !p9->sum, last(p9));
    c->e[r->e_i9].value = p9->n && p9->sum ? last(p9) : 0;
    const pin_run_t *m1 = port_in_run(&r->j1, TM50_MOTOR_P), *m2 = port_in_run(&r->j1, TM50_MOTOR_RET);
    const pin_run_t *tach = port_in_run(&r->j1, TM50_TACH_N);
    c->e[r->e_m1].value = m1 && m1->sum ? last(m1) : 0;
    c->e[r->e_m2].value = m2 && m2->sum ? last(m2) : 0;
    source(r, r->e_tach, tach && !tach->sum, last(tach));
    source(r, r->e_ctl, true, r->motor_on ? 0.1 : 3.2);

    if (!r->dc_done) {
        if (!an_dc(c)) { fprintf(stderr, "rig: no operating point\n"); exit(2); }
        an_tran_begin(c, DT);
        r->dc_done = true;
    } else if (!an_tran_step(c)) {
        fprintf(stderr, "rig: transient step failed at %.6f s\n", (double)t * 1e-12);
        exit(2);
    }

    /* what the board presents to U5: the voltage on a current pin, the current on a voltage pin */
    for (int k = 1; k <= 14; k++) {
        if (!r->n_u5[k]) continue;
        const pin_run_t *own = &u->run[k];
        int e = k == 5 ? r->e_v5 : k == 8 ? r->e_v8 : k == 9 ? r->e_v9 : -1;
        if (e >= 0 && own->n && !own->sum && c->e[e].br >= 0) present(r, k, c->x[c->e[e].br], true, t);
        else present(r, k, an_v(c, r->n_u5[k]), false, t);
    }
    u->in[1] = u->in[12] = DRIVE(S_SUPPLY, 0);       /* TACH+ and GND on the ground line */
    /* J1: the board's nets on the motor's lead */
    float v1 = (float)an_v(c, r->n_m1), v2 = (float)an_v(c, r->n_m2), v4 = 0;
    pin_drive_samples(&r->j1, TM50_MOTOR_P, &v1, 1, 1.0 / DT, t);
    pin_drive_samples(&r->j1, TM50_MOTOR_RET, &v2, 1, 1.0 / DT, t);
    pin_drive_samples(&r->j1, TM50_TACH_P, &v4, 1, 1.0 / DT, t);

    r->u5->now = t;
    r->u5->cls->settle(r->u5);
    return t;
}

static ps_t mech_step(block_t *b) {
    rig_t *r = b->self;
    r->hub.out[BELT_CLAMPED] = DRV_BIT(r->cfg.clamped);
    return b->now + 50000000ull;                      /* 50 us */
}

static const block_class_t RIG_BOARD = { .type = "spindle-rig", .title = "1050 servo rig", .step = board_step };
static const block_class_t RIG_MECH = { .type = "hub-stand-in", .title = "TM50 hub stand-in", .step = mech_step };

rig_t *rig_new(const rig_cfg_t *cfg) {
    rig_t *r = calloc(1, sizeof *r);
    r->cfg = *cfg;
    r->blk.cls = &RIG_BOARD;
    r->blk.self = r;
    snprintf(r->blk.name, sizeof r->blk.name, "1050 rig");
    port_init_wires(&r->j1, &r->blk, "J1", TM50_MOTOR_FAMILY, TM50_MOTOR_PINS);
    port_init_runs(&r->j1);
    r->blk.ports = &r->j1;
    r->blk.nports = 1;
    r->mech.cls = &RIG_MECH;
    r->mech.self = r;
    snprintf(r->mech.name, sizeof r->mech.name, "hub");
    port_init_wires(&r->hub, &r->mech, "HUB", SPINDLE_BELT_FAMILY, BELT_PINS);
    port_init_runs(&r->hub);
    r->mech.ports = &r->hub;
    r->mech.nports = 1;
    r->u5 = lm2917_create();
    r->spindle = tm50_spindle_create();
    build(r);
    graph_init(&r->g);
    graph_add(&r->g, &r->blk);
    graph_add(&r->g, r->spindle);
    graph_add(&r->g, &r->mech);
    if (!graph_link(&r->g, &r->j1, block_port(r->spindle, "P1")) ||
        !graph_link(&r->g, &r->hub, block_port(r->spindle, "HUB"))) {
        fprintf(stderr, "rig: cable refused\n");
        exit(2);
    }
    return r;
}

void rig_free(rig_t *r) {
    graph_unlink(&r->g, &r->j1);
    graph_unlink(&r->g, &r->hub);
    r->spindle->cls->destroy(r->spindle);
    r->u5->cls->destroy(r->u5);
    port_free(&r->j1);
    port_free(&r->hub);
    an_free(&r->c);
    free(r);
}

block_t *rig_spindle(rig_t *r) { return r->spindle; }
void rig_motor(rig_t *r, bool on) { r->motor_on = on; }
void rig_clamp(rig_t *r, bool clamped) { r->cfg.clamped = clamped; }
double rig_time(const rig_t *r) { return (double)r->blk.now * 1e-12; }

void rig_run(rig_t *r, double seconds) {
    ps_t until = r->blk.now + (ps_t)llround(seconds * 1e12);
    graph_run(&r->g, until);
}

double rig_measure_rpm(rig_t *r, double seconds) {
    const double slice = 0.5e-3;
    int n = (int)llround(seconds / slice);
    double a0 = tm50_spindle_angle(r->spindle), turns = 0;
    for (int i = 0; i < n; i++) {
        rig_run(r, slice);
        double a = tm50_spindle_angle(r->spindle), d = a - a0;
        if (d < -0.5) d += 1; else if (d > 0.5) d -= 1;
        turns += d;
        a0 = a;
    }
    return turns / (n * slice) * 60.0;
}

double rig_hub_rpm(const rig_t *r) {
    const pin_run_t *p = port_in_run(&r->hub, BELT_SPEED);
    return p && p->n ? p->v[p->n - 1] : 0;
}
double rig_motor_rpm(const rig_t *r) { return tm50_spindle_motor_rpm(r->spindle); }
double rig_motor_current(const rig_t *r) { return tm50_spindle_current(r->spindle); }
double rig_v(const rig_t *r, const char *node) {
    an_ckt_t *c = (an_ckt_t *)&r->c;
    return an_v(c, an_node(c, node));
}
