/* tm50_spindle_test.c - the TM50 spindle block on its own: a supply block puts a fixed voltage
 * across P1 (as runs, the way a board does), a hub block clamps a diskette or not. Checks the
 * motor's steady speed against its own equations, the tachometer's frequency and size, the
 * current's runs, the belt (grip, slip, missing), the faults, unplugging, and the parameters. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "links/chip_pins.h"
#include "links/spindle_belt.h"
#include "links/tm50_motor.h"
#include "blocks/tm50_spindle/tm50_spindle.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

#define TWO_PI 6.283185307179586

typedef struct { block_t blk; port_t j1; double volts; } supply_t;
typedef struct { block_t blk; port_t hub; bool clamped; } hub_t;

static ps_t supply_step(block_t *b) {
    supply_t *s = b->self;
    float v1 = (float)s->volts, v0 = 0;
    ps_t at = b->now + 5000000ull;
    pin_drive_samples(&s->j1, TM50_MOTOR_P, &v1, 1, 2e5, at);
    pin_drive_samples(&s->j1, TM50_MOTOR_RET, &v0, 1, 2e5, at);
    pin_drive_samples(&s->j1, TM50_TACH_P, &v0, 1, 2e5, at);
    return at;
}
static ps_t hub_step(block_t *b) {
    hub_t *h = b->self;
    h->hub.out[BELT_CLAMPED] = DRV_BIT(h->clamped);
    return b->now + 50000000ull;
}
static const block_class_t SUPPLY = { .type = "test-supply", .title = "supply", .step = supply_step };
static const block_class_t HUB = { .type = "test-hub", .title = "hub", .step = hub_step };

typedef struct { graph_t g; supply_t s; hub_t h; block_t *m; } setup_t;

static void setup(setup_t *t, double volts, bool clamped) {
    memset(t, 0, sizeof *t);
    graph_init(&t->g);
    t->s.blk.cls = &SUPPLY; t->s.blk.self = &t->s; t->s.volts = volts;
    port_init_wires(&t->s.j1, &t->s.blk, "J1", TM50_MOTOR_FAMILY, TM50_MOTOR_PINS);
    port_init_runs(&t->s.j1);
    t->s.blk.ports = &t->s.j1; t->s.blk.nports = 1;
    t->h.blk.cls = &HUB; t->h.blk.self = &t->h; t->h.clamped = clamped;
    port_init_wires(&t->h.hub, &t->h.blk, "HUB", SPINDLE_BELT_FAMILY, BELT_PINS);
    port_init_runs(&t->h.hub);
    t->h.blk.ports = &t->h.hub; t->h.blk.nports = 1;
    t->m = tm50_spindle_create();
    graph_add(&t->g, &t->s.blk); graph_add(&t->g, &t->h.blk); graph_add(&t->g, t->m);
    graph_link(&t->g, &t->s.j1, block_port(t->m, "P1"));
    graph_link(&t->g, &t->h.hub, block_port(t->m, "HUB"));
}
static void run(setup_t *t, double s) { graph_run(&t->g, t->g.now + (ps_t)llround(s * 1e12)); }
static void teardown(setup_t *t) {
    graph_unlink(&t->g, &t->s.j1); graph_unlink(&t->g, &t->h.hub);
    t->m->cls->destroy(t->m); port_free(&t->s.j1); port_free(&t->h.hub);
}
static double runv(const pin_run_t *r) { return r && r->n ? r->v[r->n - 1] : NAN; }

/* Counts the tach's rising zero crossings over `secs`, and its peak. */
static double tach(setup_t *t, double secs, double *peak) {
    int n = (int)llround(secs / 5e-6), ups = 0;
    double prev = 0, pk = 0;
    for (int i = 0; i < n; i++) {
        run(t, 5e-6);
        double v = runv(port_in_run(&t->s.j1, TM50_TACH_N));
        if (isnan(v)) { *peak = NAN; return 0; }
        if (prev < 0 && v >= 0) ups++;
        if (fabs(v) > pk) pk = fabs(v);
        prev = v;
    }
    *peak = pk;
    return ups / secs;
}

static char params_got[1024];
static void put(void *c, const char *k, const char *v) {
    (void)c;
    size_t n = strlen(params_got);
    snprintf(params_got + n, sizeof params_got - n, "%s=%s;", k, v);
}

int main(void) {
    /* steady speed on 7 V, no diskette: w = (V - R I) / Ke with Ke I = the friction torques */
    setup_t t;
    setup(&t, 7.0, false);
    run(&t, 1.5);
    double i_want = (1.0e-3 + 6.0e-3 / 4.0) / 0.0282;
    double wm_want = (7.0 - 11.0 * i_want) / 0.0282, hub_want = wm_want / 4.0 * 60 / TWO_PI;
    double hub = tm50_spindle_rpm(t.m), cur = tm50_spindle_current(t.m);
    printf("7 V, no diskette: hub %.1f RPM (equations %.1f), %.3f A (%.3f)\n", hub, hub_want, cur, i_want);
    CHECK(fabs(hub / hub_want - 1) < 0.01, "steady speed %.1f vs %.1f", hub, hub_want);
    CHECK(fabs(cur - i_want) < 0.005, "current %.3f vs %.3f", cur, i_want);
    const pin_run_t *r1 = port_in_run(&t.s.j1, TM50_MOTOR_P), *r2 = port_in_run(&t.s.j1, TM50_MOTOR_RET);
    CHECK(r1 && r1->sum && r2 && r2->sum && fabs(runv(r1) + cur) < 1e-6 && fabs(runv(r2) - cur) < 1e-6,
          "the armature current is on P1-1 (minus) and P1-2 (plus) as current runs");
    const pin_run_t *hr = port_in_run(&t.h.hub, BELT_SPEED);
    CHECK(hr && fabs(runv(hr) - hub) < 0.01, "HUB pin 1 carries the hub's RPM (%.2f)", runv(hr));

    /* the tachometer: 18 cycles a motor turn, 6 V peak at 300 RPM at the hub, in proportion */
    double pk, f = tach(&t, 0.2, &pk);
    double mrps = tm50_spindle_motor_rpm(t.m) / 60.0;
    printf("tach %.0f Hz (18 x %.2f turns/s = %.0f), %.2f V peak (%.2f)\n", f, mrps, 18 * mrps, pk, 6.0 * hub / 300.0);
    CHECK(fabs(f - 18 * mrps) < 0.02 * 18 * mrps, "tach frequency %.0f Hz", f);
    CHECK(fabs(pk - 6.0 * hub / 300.0) < 0.02 * pk, "tach amplitude %.2f V", pk);

    /* a diskette clamped: slower (more current, more drop on the armature) */
    t.h.clamped = true;
    run(&t, 1.0);
    double hub_c = tm50_spindle_rpm(t.m), i_c = tm50_spindle_current(t.m);
    printf("clamped: hub %.1f RPM, %.3f A\n", hub_c, i_c);
    CHECK(hub_c < hub - 20 && fabs(i_c - (1.0e-3 + 30.0e-3 / 4.0) / 0.0282) < 0.005, "clamped load: %.1f RPM, %.3f A", hub_c, i_c);

    /* faults on the tachometer */
    block_set(t.m, "tach", "open");
    run(&t, 0.01);
    CHECK(port_in_run(&t.s.j1, TM50_TACH_N) == NULL, "an open tach puts out a run");
    block_set(t.m, "tach", "short");
    tach(&t, 0.01, &pk);
    CHECK(pk == 0, "a shorted tach puts out %.3f V", pk);
    block_set(t.m, "tach", "ok");

    /* the belt: slipping (disk slower than the motor), then gone (disk stops, motor runs free) */
    block_set(t.m, "belt_slip", "0.85");
    run(&t, 1.0);
    double hub_s = tm50_spindle_rpm(t.m), belt = tm50_spindle_motor_rpm(t.m) / 4.0;
    printf("belt slip 0.85: hub %.1f RPM, belt speed %.1f RPM\n", hub_s, belt);
    CHECK(hub_s < 0.9 * belt, "a slipping belt: hub %.1f, belt %.1f", hub_s, belt);
    block_set(t.m, "belt_slip", "0");
    block_set(t.m, "belt", "off");
    run(&t, 1.0);
    printf("no belt: hub %.2f RPM, motor %.0f RPM\n", tm50_spindle_rpm(t.m), tm50_spindle_motor_rpm(t.m));
    CHECK(tm50_spindle_rpm(t.m) < 0.5 && tm50_spindle_motor_rpm(t.m) > 4 * hub, "no belt");
    block_set(t.m, "belt", "on");
    run(&t, 1.0);
    CHECK(fabs(tm50_spindle_rpm(t.m) - hub_c) < 1.0, "belt back on: %.1f RPM", tm50_spindle_rpm(t.m));

    /* the hub's cable pulled: no clamp felt, the mechanism sees no speed */
    graph_unlink(&t.g, &t.h.hub);
    run(&t, 1.0);
    CHECK(fabs(tm50_spindle_rpm(t.m) - hub) < 1.0, "unplugged hub: no diskette load (%.1f)", tm50_spindle_rpm(t.m));
    CHECK(port_in_run(&t.h.hub, BELT_SPEED) == NULL, "an unplugged hub carries a speed");
    graph_link(&t.g, &t.h.hub, block_port(t.m, "HUB"));

    /* the lead pulled: no current, the drive coasts to a stop */
    graph_unlink(&t.g, &t.s.j1);
    run(&t, 2.0);
    printf("lead pulled: %.3f A, hub %.2f RPM\n", tm50_spindle_current(t.m), tm50_spindle_rpm(t.m));
    CHECK(tm50_spindle_current(t.m) == 0 && tm50_spindle_rpm(t.m) < 0.5, "unplugged lead");
    CHECK(port_in_run(&t.s.j1, TM50_TACH_N) == NULL, "an unplugged lead carries the tach");
    graph_link(&t.g, &t.s.j1, block_port(t.m, "P1"));

    /* an open winding: no current, no turning */
    block_set(t.m, "winding", "open");
    run(&t, 1.0);
    CHECK(tm50_spindle_current(t.m) == 0 && tm50_spindle_rpm(t.m) < 0.5, "open winding turns");
    teardown(&t);

    /* parameters: refused out of range, read back as set */
    block_t *m = tm50_spindle_create();
    CHECK(block_set(m, "belt_slip", "1.5") != NULL, "belt_slip 1.5 taken");
    CHECK(block_set(m, "tach", "loose") != NULL, "tach loose taken");
    CHECK(block_set(m, "ratio", "4.5") == NULL && block_set(m, "tach_cycles", "24") == NULL, "parameters refused");
    const char *got = params_got;
    m->cls->params(m, put, NULL);
    CHECK(strstr(got, "ratio=4.5;") && strstr(got, "tach_cycles=24;") && strstr(got, "belt=on;"), "params: %s", got);
    m->cls->destroy(m);

    printf("%s\n", fails ? "tm50_spindle: FAILED" : "tm50_spindle: all passed");
    return fails != 0;
}
