/* chain1050.c - the 1050's head side part by part: see chain1050.h. The joining follows
 * tests/blocks/a1050_rw_test.c's bench on the TM50-1 block. */
#include "chain1050.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rw1050.h"
#include "links/chip_pins.h"
#include "blocks/tm50/tm50.h"
#include "blocks/sn7402/sn7402.h"
#include "links/tm50.h"
#include "links/spindle_belt.h"

#define US ((ps_t)1000000)
#define MAXRAW 32

enum { BP_J6, BP_J10, BP_J11, BP_J14, BP_J15, BP_HUB, BP_N };

struct chain1050 {
    graph_t   g;                /* the mechanism and the board's side of its leads */
    block_t   board;
    port_t    bp[BP_N];
    block_t  *tm;
    block_t  *u11;
    rw1050_t *rw;
    int       n_raw, raw_last;
    double    raw[MAXRAW];
    int       nraw;
    bool      started;
    ps_t      base;             /* drive time (ps) at the section's and the mechanism's time 0 */
};

static const block_class_t BOARD = { .type = "atari1050-heads", .title = "1050 board, head side" };

static void probe(void *ctx, const rw1050_t *rw, ps_t t) {
    chain1050_t *c = ctx;
    int lv = rw1050_level(rw, c->n_raw);
    if (c->raw_last == 1 && lv == 0 && c->nraw < MAXRAW) c->raw[c->nraw++] = (double)(t + c->base) * 1e-3;
    c->raw_last = lv;
}

static void load_disk(chain1050_t *c, const drive1050_t *d) {
    tm50_eject(c->tm);
    if (!d->disk_in) return;
    tm50_insert_blank(c->tm, d->wp_tab);
    int n = d->rev_samples;
    uint8_t *bits = calloc((size_t)(n + 7) / 8, 1);
    if (!bits) return;
    for (int ht = 0; ht < D1050_SLOTS && ht < TM50_SLOTS; ht++) {
        const flux_track_t *s = &d->surf[ht];
        if (!s->mag) continue;
        memset(bits, 0, (size_t)(n + 7) / 8);
        for (int i = 0; i < n; i++)
            if (flux_get(s, i) != flux_get(s, i ? i - 1 : n - 1)) bits[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
        tm50_load_track(c->tm, ht, bits, n);
    }
    free(bits);
}

chain1050_t *chain1050_create(const drive1050_t *d) {
    chain1050_t *c = calloc(1, sizeof *c);
    if (!c) return NULL;
    graph_init(&c->g);
    c->board.cls = &BOARD;
    c->board.self = c;
    snprintf(c->board.name, sizeof c->board.name, "1050 heads");
    static const struct { const char *name, *family; int pins; } P[BP_N] = {
        { "J6", TM50_HEAD_FAMILY, J6_PINS }, { "J10", TM50_T00_FAMILY, J10_PINS },
        { "J11", TM50_WPROT_FAMILY, J11_PINS }, { "J14", TM50_ENABLE_FAMILY, J14_PINS },
        { "J15", TM50_STEPPER_FAMILY, J15_PINS }, { "HUB", SPINDLE_BELT_FAMILY, BELT_PINS },
    };
    bool ok = true;
    for (int i = 0; i < BP_N; i++) ok = ok && port_init_wires(&c->bp[i], &c->board, P[i].name, P[i].family, P[i].pins);
    ok = ok && port_init_runs(&c->bp[BP_J6]) && port_init_runs(&c->bp[BP_HUB]);
    c->board.ports = c->bp;
    c->board.nports = BP_N;
    c->tm = ok ? tm50_create() : NULL;
    c->u11 = ok ? sn7402_create() : NULL;
    if (!c->tm || !c->u11) { chain1050_destroy(c, NULL); return NULL; }
    graph_add(&c->g, &c->board);
    graph_add(&c->g, c->tm);
    static const char *const tmp[BP_N] = { "J6", "J10", "J11", "J14", "J15", "HUB" };
    for (int i = 0; i < BP_N; i++) ok = ok && graph_link(&c->g, &c->bp[i], block_port(c->tm, tmp[i]));
    char v[40];
    snprintf(v, sizeof v, "%.17g", d->x); ok = ok && !block_set(c->tm, "head", v);
    snprintf(v, sizeof v, "%.17g", d->step_ms); ok = ok && !block_set(c->tm, "step_ms", v);
    snprintf(v, sizeof v, "%.17g", d->settle_ms); ok = ok && !block_set(c->tm, "settle_ms", v);
    snprintf(v, sizeof v, "%.17g", d->t00_edge); ok = ok && !block_set(c->tm, "t00_edge", v);
    c->rw = ok ? rw1050_create(&c->bp[BP_J6], NULL) : NULL;
    if (!c->rw) { chain1050_destroy(c, NULL); return NULL; }
    rw1050_power(c->rw, 5.0, 12.0);
    rw1050_drive(c->rw, "N_RESET", DRV_HI);
    rw1050_drive(c->rw, "NWRT", DRV_HI);
    rw1050_drive(c->rw, "WRITE_DATA", DRV_LO);
    rw1050_drive(c->rw, "ERASE", DRV_LO);
    c->n_raw = rw1050_net(c->rw, "N_READ_DATA");
    c->raw_last = rw1050_level(c->rw, c->n_raw);
    rw1050_set_probe(c->rw, probe, c);
    load_disk(c, d);
    tm50_set_lever(c->tm, d->lever_down);
    if (!rw1050_start(c->rw)) { chain1050_destroy(c, NULL); return NULL; }
    return c;
}

void chain1050_reload(chain1050_t *c, const drive1050_t *d) { load_disk(c, d); }

void chain1050_destroy(chain1050_t *c, drive1050_t *d) {
    if (!c) return;
    if (d && c->tm) {           /* the carriage and what the drive wrote go back */
        d->x = tm50_head_position(c->tm);
        d->v = 0;
        for (int ht = 0; ht < D1050_SLOTS && ht < TM50_SLOTS; ht++) {
            const flux_track_t *s = tm50_surface(c->tm, ht);
            if (!s || !d->disk_in) continue;
            flux_track_t *o = &d->surf[ht];
            if (!o->mag && !flux_track_alloc(o, d->rev_samples)) continue;
            for (int i = 0; i < o->samples; i++)
                flux_set(o, i, flux_get(s, (int)((int64_t)i * s->samples / o->samples)));
        }
    }
    for (int i = 0; i < BP_N; i++) if (c->bp[i].link) graph_unlink(&c->g, &c->bp[i]);
    if (c->rw) rw1050_destroy(c->rw);
    if (c->u11) c->u11->cls->destroy(c->u11);
    if (c->tm) TM50_BLOCK.destroy(c->tm);
    for (int i = 0; i < BP_N; i++) port_free(&c->bp[i]);
    free(c);
}

/* U11 gate 1 (pins 1-3): ERASE = NOR(N INT WRT BUSY, U15 2Q). */
static void u11(chain1050_t *c) {
    port_t *p = &c->u11->ports[0];
    for (int k = 1; k <= 14; k++) p->in[k] = DRIVE(S_Z, 1);
    p->in[14] = DRIVE(S_SUPPLY, 1);
    p->in[7] = DRIVE(S_SUPPLY, 0);
    p->in[2] = DRIVE(S_STRONG, rw1050_level(c->rw, rw1050_net(c->rw, "N_INT_WRT_BUSY")));
    p->in[3] = DRIVE(S_STRONG, rw1050_level(c->rw, rw1050_net(c->rw, "N_U15_5")));
    c->u11->cls->settle(c->u11);
    rw1050_drive(c->rw, "ERASE", p->out[1]);
}

int chain1050_clock(chain1050_t *c, double t_ns, uint8_t phases, bool wg, const double *wd, int nwd,
                    bool reset, double rpm, bool lever_down, double *raw, int max) {
    ps_t td = (ps_t)llround(t_ns) * 1000;
    if (!c->started) { c->started = true; c->base = td; }
    ps_t t0 = td - c->base, t1 = t0 + US;          /* the section's and the mechanism's own time */
    /* the board's side of the leads */
    port_t *j15 = &c->bp[BP_J15], *j10 = &c->bp[BP_J10], *j11 = &c->bp[BP_J11], *j14 = &c->bp[BP_J14];
    for (int k = 0; k < 4; k++) j15->out[J15_PH1 + k] = (phases >> k) & 1 ? DRIVE(S_STRONG, 0) : DRV_Z;
    j15->out[J15_CT13] = j15->out[J15_CT24] = DRIVE(S_STRONG, 1);
    j10->out[J10_LED_A] = DRIVE(S_RES, 1);          /* R57 150 to +5V */
    j10->out[J10_LED_K] = DRIVE(S_STRONG, 0);
    j10->out[J10_PT_C] = DRIVE(S_STRONG, 1);
    j10->out[J10_PT_E] = DRV_Z;
    j11->out[J11_LED_A] = DRIVE(S_RES, 1);          /* JP5, R82 150 to +5V */
    j11->out[J11_LED_K] = DRIVE(S_STRONG, 0);
    j11->out[J11_PT_E] = DRIVE(S_STRONG, 0);
    j11->out[J11_PT_C] = DRV_Z;
    j14->out[J14_COM] = DRIVE(S_STRONG, 0);
    float r = (float)rpm;
    pin_drive_samples(&c->bp[BP_HUB], BELT_SPEED, &r, 1, 4e6, t0);
    tm50_set_lever(c->tm, lever_down);
    graph_run(&c->g, t1);

    /* the read and write chain over the same microsecond, the WD pulses of the clock before
     * 1 us later, 250 ns high each */
    rw1050_drive(c->rw, "N_RESET", DRV_BIT(!reset));
    rw1050_drive(c->rw, "NWRT", DRV_BIT(!wg));
    c->nraw = 0;
    ps_t s = rw1050_now(c->rw) > t0 ? rw1050_now(c->rw) : t0;
    if (rw1050_now(c->rw) < t0) rw1050_run(c->rw, t0);
    while (s < t1) {
        ps_t next = t1;
        bool hi = false;
        for (int i = 0; i < nwd; i++) {
            double at = (wd[i] + 1000.0) * 1000.0 - (double)c->base;
            if (at < 0) continue;
            ps_t a = (ps_t)llround(at / RW1050_DT) * RW1050_DT, z = a + 250000;
            if (s >= a && s < z) { hi = true; if (z < next) next = z; }
            else if (a > s && a < next) next = a;
        }
        rw1050_drive(c->rw, "WRITE_DATA", DRV_BIT(hi));
        rw1050_run(c->rw, next);
        ps_t now = rw1050_now(c->rw);
        if (now <= s) break;
        s = now;
    }
    u11(c);
    int n = c->nraw < max ? c->nraw : max;
    memcpy(raw, c->raw, (size_t)n * sizeof *raw);
    return n;
}

double chain1050_head(const chain1050_t *c) { return tm50_head_position(c->tm); }
bool   chain1050_t00_lit(const chain1050_t *c) { return tm50_t00_lit(c->tm); }
bool   chain1050_wp_lit(const chain1050_t *c) { return tm50_wp_lit(c->tm); }
double chain1050_volts(const chain1050_t *c, const char *net) { return rw1050_volts(c->rw, rw1050_net(c->rw, net)); }
