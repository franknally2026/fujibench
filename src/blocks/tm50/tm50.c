/* tm50.c - the Tandon TM50-1 mechanism of an Atari 1050 as a block: see tm50.h.
 *
 * Sources (local copies, hashes: refs/drives/1050/SOURCES.md and datasheets/):
 *   [FSM]  Atari 1050 Field Service Manual FD100330 (AKH rebuilt copy): p. 1-6 mechanism, p. 4-10
 *          stepper drive signals, p. 4-11 diskette enable and track 00 signals, p. 4-15 write
 *          protect signal, p. 6A-1/6A-2 drive specification (288 RPM +-3 %, track to track 40 ms
 *          max, head settling 30 ms max, head voltage 1F 10 mV max at track 00, 2F 3 mV min at
 *          track 39); schematic sheets 1 and 3 (connectors J6, J10, J11, J14, J15).
 *   [OFF]  a1050_dev/netlist_official (the official sheets read), [SAMS] Sams Computerfacts CD13
 *          (independent schematic, interconnect diagram, measured values).
 *   [HRM]  Altirra Hardware Reference Manual 10.16 "1050 hardware", table 69 and "Track
 *          stepping", "Track 0 sensor".
 *   [ALT]  Altirra diskdrivefull.cpp (GPL; read as reference only, nothing copied): the 1050 head
 *          range 0..90 half tracks, the phase table.
 *   [FLUX] fujibench flux.h/.c: pulse widths 1.3 us outer, 2.2 us inner track.
 * Values marked [?] are assumptions, to be measured on the real mechanism. */
#include "tm50.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "links/chip_pins.h"
#include "graph/state.h"

#define PI          3.14159265358979323846
#define TICK_PS     250000ull           /* the mechanism's step: one flux sample at 288 RPM */
#define TICK_S      0.25e-6
#define WIN         160                 /* samples each side of the head a pulse reaches (40 us) */
#define REVQ        512                 /* reversals held around the head */
/* Track radii: track 0 at 57.150 mm, 48 tpi (track 39 at 36.513 mm), as the TEAC FD-55
 * specification gives for the 5.25" format (xf551_dev/floppy [T] p. 108); the 1050 writes the same
 * format [?: the TM50's own radii are undocumented]. Half track ht is ht / 2 tracks in. */
#define R0_MM       57.150
#define PITCH_MM    (25.4 / 48.0)
#define PW_OUTER_US 1.3                 /* [FLUX] flux_head_init */
#define PW_INNER_US 2.2

typedef struct {
    block_t  blk;
    port_t   ports[TM50_NPORTS];
    flux_track_t surf[TM50_SLOTS];
    /* ---- saved from here ---- */
    /* parameters */
    bool     lever_down;
    bool     t00_blocks;        /* the flag blocks the light on track 0/0.5 (HRM) */
    int      t00_fault;         /* 0 none; 1 dark (dead LED, dirty or open photo transistor); 2 lit (flag bent off the path) */
    double   t00_edge, step_ms, settle_ms, friction, head_mv;
    int      stop;
    /* the diskette */
    bool     disk_in, wp_tab, written;
    /* the carriage: position (half tracks) and speed, and the stepper's dynamics */
    double   x, v, w2, sigma;
    /* the disk */
    double   disk_abs;          /* samples turned since power on, unwrapped */
    double   disk_rpm;
    bool     clamped, wcur, erasing, t00_lit, wp_lit;
    /* the head's view of the surface: reversals within WIN of the head */
    int64_t  rev_pos[REVQ];
    int8_t   rev_sign[REVQ];
    int      rev_head, rev_n;
    int64_t  scan;
    int      scan_prev, ctx_slot;
    bool     ctx_valid;
    float    hist[TM50_EMF_HISTORY];
} tm50_t;

static tm50_t *self(const block_t *b) { return b->self; }
static bool at_least(drive_t d, int strength, int level) { return DRV_STRENGTH(d) >= strength && DRV_LEVEL(d) == level; }

/* ------------------------------------------------------------------------ */
/* The stepper's dynamics                                                    */
/* ------------------------------------------------------------------------ */

/* A half step is a damped oscillation about the new detent: the envelope decays to 5 % in settle_ms
 * (sigma = 3 / settle), and the stiffness is chosen so that a single half step from rest first
 * reaches the new detent after step_ms (found by running the same pull as stepper() uses). */
static double first_arrival(double w2, double sigma) {
    double x = -1.0, v = 0.0, dt = 2e-6;
    for (double t = 0; t < 0.5; t += dt) {
        v += (-w2 * sin(x * PI / 2) * 2.0 / PI - 2.0 * sigma * v) * dt;
        x += v * dt;
        if (x >= 0) return t;
    }
    return 1.0;
}

static void dynamics(tm50_t *d) {
    double sigma = 3.0 / (d->settle_ms * 1e-3), tr = d->step_ms * 1e-3;
    double lo = 1.0, hi = 1e6;              /* ringing frequency wd, rad/s */
    for (int i = 0; i < 60; i++) {
        double wd = sqrt(lo * hi);
        if (first_arrival(wd * wd + sigma * sigma, sigma) > tr) lo = wd; else hi = wd;
    }
    double wd = sqrt(lo * hi);
    d->sigma = sigma;
    d->w2 = wd * wd + sigma * sigma;
}

/* Phase k (J15 pin k + 1) holds the rotor at half tracks k, k + 4, ...: the pull of each energized
 * phase is a sine of the electrical angle (90 degrees per half track), its slope at the detent
 * w2. */
static void stepper(tm50_t *d) {
    const drive_t *in = d->ports[TM50_J15].in;
    double f = 0;
    for (int k = 0; k < 4; k++) {
        int ct = (k & 1) ? J15_CT24 : J15_CT13;
        if (at_least(in[J15_PH1 + k], S_STRONG, 0) && at_least(in[ct], S_STRONG, 1))
            f -= sin((d->x - k) * PI / 2) * 2.0 / PI;
    }
    f *= d->w2;
    double vn = d->v + (f - 2.0 * d->sigma * d->v) * TICK_S;
    if (d->friction > 0) {                  /* dry friction on the rails */
        double df = d->friction * TICK_S;
        if (fabs(vn) > df) vn -= copysign(df, vn);
        else vn = 0;
    }
    d->v = vn;
    d->x += vn * TICK_S;
    if (d->x < 0) { d->x = 0; if (d->v < 0) d->v = 0; }
    if (d->x > d->stop) { d->x = d->stop; if (d->v > 0) d->v = 0; }
}

/* ------------------------------------------------------------------------ */
/* The diskette                                                              */
/* ------------------------------------------------------------------------ */

static void free_surfaces(tm50_t *d) {
    for (int t = 0; t < TM50_SLOTS; t++) flux_track_free(&d->surf[t]);
}

void tm50_eject(block_t *b) {
    tm50_t *d = self(b);
    free_surfaces(d);
    d->disk_in = d->wp_tab = d->written = false;
    d->ctx_valid = false;
}

bool tm50_insert_blank(block_t *b, bool write_protect_tab) {
    tm50_t *d = self(b);
    tm50_eject(b);
    d->disk_in = true;
    d->wp_tab = write_protect_tab;
    return true;
}

void tm50_set_write_protect_tab(block_t *b, bool on) { self(b)->wp_tab = on; }
void tm50_set_lever(block_t *b, bool down) { self(b)->lever_down = down; }

static flux_track_t *slot(tm50_t *d, int ht, bool make) {
    if (!d->disk_in || ht < 0 || ht >= TM50_SLOTS) return NULL;
    flux_track_t *t = &d->surf[ht];
    if (!t->mag && make && !flux_track_alloc(t, TM50_REV_SAMPLES)) return NULL;
    return t->mag ? t : NULL;
}

bool tm50_load_track(block_t *b, int ht, const uint8_t *bits, int nbits) {
    tm50_t *d = self(b);
    if (nbits <= 0) return false;
    flux_track_t *t = slot(d, ht, true);
    if (!t) return false;
    memset(t->mag, 0, ((size_t)t->samples + 7) / 8);
    flux_write_cells(t, bits, nbits);
    d->ctx_valid = false;
    return true;
}

const flux_track_t *tm50_surface(const block_t *b, int ht) { return slot(self(b), ht, false); }

double tm50_head_position(const block_t *b) { return self(b)->x; }
int    tm50_halftrack(const block_t *b) { return (int)lround(self(b)->x); }
double tm50_disk_rpm(const block_t *b) { return self(b)->disk_rpm; }
bool   tm50_clamped(const block_t *b) { return self(b)->clamped; }
bool   tm50_writing(const block_t *b) { return self(b)->wcur; }
bool   tm50_erasing(const block_t *b) { return self(b)->erasing; }
bool   tm50_written(const block_t *b) { return self(b)->written; }
bool   tm50_t00_lit(const block_t *b) { return self(b)->t00_lit; }
bool   tm50_wp_lit(const block_t *b) { return self(b)->wp_lit; }

/* ------------------------------------------------------------------------ */
/* The head                                                                  */
/* ------------------------------------------------------------------------ */

static int sample(const flux_track_t *t, int64_t i) {
    if (!t) return 0;
    int64_t k = i % TM50_REV_SAMPLES;
    if (k < 0) k += TM50_REV_SAMPLES;
    return flux_get(t, (int)k);
}

/* The EMF of the reversals around the head: an isolated reversal gives a Lorentzian pulse of
 * height a and half-height width pw (samples), its sign the direction of the reversal. */
static double emf(tm50_t *d, const flux_track_t *t, int ht) {
    int64_t here = (int64_t)floor(d->disk_abs);
    if (!d->ctx_valid || d->ctx_slot != ht) {
        d->rev_n = 0;
        d->scan = here - WIN;
        d->scan_prev = sample(t, d->scan);
        d->ctx_slot = ht;
        d->ctx_valid = true;
    }
    while (d->scan < here + WIN) {
        d->scan++;
        int bit = sample(t, d->scan);
        if (bit != d->scan_prev && d->rev_n < REVQ) {
            int k = (d->rev_head + d->rev_n++) % REVQ;
            d->rev_pos[k] = d->scan;
            d->rev_sign[k] = (int8_t)(bit ? 1 : -1);
        }
        d->scan_prev = bit;
    }
    while (d->rev_n && (double)d->rev_pos[d->rev_head] < d->disk_abs - WIN) {
        d->rev_head = (d->rev_head + 1) % REVQ;
        d->rev_n--;
    }
    double r = (R0_MM - ht * PITCH_MM / 2) / R0_MM;
    double a = d->head_mv * 1e-3 * (d->disk_rpm / TM50_NOMINAL_RPM) * r;
    double pw = (PW_OUTER_US + (PW_INNER_US - PW_OUTER_US) * ht / 78.0) / FLUX_SAMPLE_US;
    double e = 0;
    for (int i = 0; i < d->rev_n; i++) {
        int k = (d->rev_head + i) % REVQ;
        double u = 2.0 * ((double)d->rev_pos[k] - d->disk_abs) / pw;
        e += d->rev_sign[k] / (1.0 + u * u);
    }
    return a * e;
}

/* ------------------------------------------------------------------------ */
/* The mechanism                                                             */
/* ------------------------------------------------------------------------ */

static ps_t tm50_step(block_t *b) {
    tm50_t *d = self(b);
    ps_t now = b->now;
    port_t *j6 = &d->ports[TM50_J6], *j10 = &d->ports[TM50_J10], *j11 = &d->ports[TM50_J11];
    port_t *j14 = &d->ports[TM50_J14], *hub = &d->ports[TM50_HUB];

    stepper(d);

    /* The hub turns as the belt drives it; the disk turns with it while clamped. */
    const pin_run_t *r = port_in_run(hub, BELT_SPEED);
    double rpm = r ? r->v[r->n - 1] : 0.0;
    if (rpm < 0) rpm = 0;                   /* [?] a motor turned backwards is not modelled */
    d->clamped = d->lever_down && d->disk_in;
    d->disk_rpm = d->clamped ? rpm : 0.0;
    hub->out[BELT_CLAMPED] = DRV_BIT(d->clamped);
    hub->out[BELT_SPEED] = DRV_Z;

    /* J14: COM on N.C. with the lever down, on N.O. with it up ([FSM] p. 4-11) */
    int closed = d->lever_down ? J14_NC : J14_NO, open = d->lever_down ? J14_NO : J14_NC;
    j14->out[closed] = j14->in[J14_COM];
    j14->out[J14_COM] = j14->in[closed];
    j14->out[open] = DRV_Z;

    /* J10: the flag interrupts the light below t00_edge (or, "passes", lets it through only
     * there). The LED needs its anode current ([?] from S_RES up: 150 ohm on the 1050) and its
     * cathode grounded. */
    bool led10 = at_least(j10->in[J10_LED_A], S_RES, 1) && at_least(j10->in[J10_LED_K], S_STRONG, 0);
    bool in_window = d->x < d->t00_edge;
    d->t00_lit = led10 && (d->t00_blocks ? !in_window : in_window);
    if (d->t00_fault == 1) d->t00_lit = false;      /* dark: the light never arrives */
    else if (d->t00_fault == 2) d->t00_lit = led10; /* lit: nothing ever interrupts it */
    j10->out[J10_PT_E] = d->t00_lit && at_least(j10->in[J10_PT_C], S_RES, 1) ? DRIVE(S_RES, 1) : DRV_Z;
    j10->out[J10_LED_A] = j10->out[J10_LED_K] = j10->out[J10_PT_C] = DRV_Z;

    /* J11: light through the disk's notch; a tab blocks it; no disk, nothing in the way */
    bool led11 = at_least(j11->in[J11_LED_A], S_RES, 1) && at_least(j11->in[J11_LED_K], S_STRONG, 0);
    d->wp_lit = led11 && !(d->disk_in && d->wp_tab);
    j11->out[J11_PT_C] = d->wp_lit && at_least(j11->in[J11_PT_E], S_RES, 0) ? DRIVE(S_RES, 0) : DRV_Z;
    j11->out[J11_LED_A] = j11->out[J11_PT_E] = j11->out[J11_LED_K] = DRV_Z;

    /* The head: loaded by the pressure pad while clamped [?: the TM50's head load is the lever's]. */
    const drive_t *h = j6->in;
    bool ct = at_least(h[J6_CT], S_RES, 1);
    bool end1 = at_least(h[J6_HEAD_1], S_STRONG, 0), end3 = at_least(h[J6_HEAD_3], S_STRONG, 0);
    d->wcur = ct && end1 != end3;
    d->erasing = ct && at_least(h[J6_ERASE], S_STRONG, 0);
    for (int pin = 1; pin <= J6_PINS; pin++) j6->out[pin] = DRV_Z;

    int ht = (int)lround(d->x);
    bool on_track = fabs(d->x - ht) <= 0.25 && ht >= 0 && ht < TM50_SLOTS;   /* [?] */
    double a0 = d->disk_abs;
    d->disk_abs += d->disk_rpm / TM50_NOMINAL_RPM * (TICK_S * 1e6 / FLUX_SAMPLE_US);

    if (d->wcur) {
        if (d->clamped && on_track && d->disk_abs > a0) {
            flux_track_t *t = slot(d, ht, true);
            if (t) {
                for (int64_t i = (int64_t)floor(a0) + 1; i <= (int64_t)floor(d->disk_abs); i++) {
                    int64_t k = i % TM50_REV_SAMPLES;
                    flux_set(t, (int)k, end1 ? 1 : 0);
                }
                d->written = true;
            }
        }
        d->ctx_valid = false;
        pin_drive_no_samples(j6, J6_HEAD_1);
        pin_drive_no_samples(j6, J6_HEAD_3);
        memset(d->hist, 0, sizeof d->hist);
        return now + TICK_PS;
    }

    double e = 0;
    if (d->clamped && on_track) e = emf(d, slot(d, ht, false), ht);
    else d->ctx_valid = false;
    memmove(d->hist, d->hist + 1, sizeof d->hist - sizeof d->hist[0]);
    d->hist[TM50_EMF_HISTORY - 1] = (float)e;
    float v1[TM50_EMF_HISTORY], v3[TM50_EMF_HISTORY];
    for (int i = 0; i < TM50_EMF_HISTORY; i++) { v1[i] = d->hist[i] / 2; v3[i] = -d->hist[i] / 2; }
    ps_t at = now >= (TM50_EMF_HISTORY - 1) * TICK_PS ? now - (TM50_EMF_HISTORY - 1) * TICK_PS : 0;
    pin_drive_samples(j6, J6_HEAD_1, v1, TM50_EMF_HISTORY, TM50_EMF_RATE, at);
    pin_drive_samples(j6, J6_HEAD_3, v3, TM50_EMF_HISTORY, TM50_EMF_RATE, at);
    return now + TICK_PS;
}

static void tm50_plugged(block_t *b, port_t *p) {
    (void)b;
    if (p->link) return;
    for (int pin = 1; pin <= p->npins; pin++) { p->out[pin] = DRV_Z; pin_drive_no_samples(p, pin); }
}

/* ------------------------------------------------------------------------ */
/* Parameters                                                                */
/* ------------------------------------------------------------------------ */

static const char *number(const char *v, double lo, double hi, double *out) {
    char *end;
    double x = strtod(v, &end);
    if (end == v || *end || x < lo || x > hi) return "out of range";
    *out = x;
    return NULL;
}

static const char *tm50_set(block_t *b, const char *key, const char *value) {
    tm50_t *d = self(b);
    const char *why;
    double x;
    if (!strcmp(key, "lever")) {
        if (!strcmp(value, "down")) d->lever_down = true;
        else if (!strcmp(value, "up")) d->lever_down = false;
        else return "lever is down or up";
        return NULL;
    }
    if (!strcmp(key, "t00_flag")) {
        if (!strcmp(value, "blocks")) d->t00_blocks = true;
        else if (!strcmp(value, "passes")) d->t00_blocks = false;
        else return "t00_flag is blocks or passes";
        return NULL;
    }
    if (!strcmp(key, "t00_fault")) {
        if (!strcmp(value, "none")) d->t00_fault = 0;
        else if (!strcmp(value, "dark")) d->t00_fault = 1;
        else if (!strcmp(value, "lit")) d->t00_fault = 2;
        else return "t00_fault is none, dark or lit";
        return NULL;
    }
    if (!strcmp(key, "t00_edge")) return number(value, 0, TM50_SLOTS - 1, &d->t00_edge);
    if (!strcmp(key, "stop")) {
        if ((why = number(value, 2, TM50_SLOTS - 1, &x))) return why;
        if (x != floor(x)) return "stop is a whole number of half tracks";
        d->stop = (int)x;
        if (d->x > d->stop) d->x = d->stop;
        return NULL;
    }
    if (!strcmp(key, "step_ms")) { if ((why = number(value, 0.1, 100, &d->step_ms))) return why; dynamics(d); return NULL; }
    if (!strcmp(key, "settle_ms")) { if ((why = number(value, 0.1, 500, &d->settle_ms))) return why; dynamics(d); return NULL; }
    if (!strcmp(key, "friction")) return number(value, 0, 1e7, &d->friction);
    if (!strcmp(key, "head_mv")) return number(value, 0, 100, &d->head_mv);
    if (!strcmp(key, "head")) {
        if ((why = number(value, 0, d->stop, &x))) return why;
        d->x = x;
        d->v = 0;
        return NULL;
    }
    return "no such parameter";
}

static void tm50_params(block_t *b, void (*put)(void *ctx, const char *key, const char *value), void *ctx) {
    tm50_t *d = self(b);
    char v[32];
    put(ctx, "lever", d->lever_down ? "down" : "up");
    put(ctx, "t00_flag", d->t00_blocks ? "blocks" : "passes");
    static const char *const t00f[] = { "none", "dark", "lit" };
    put(ctx, "t00_fault", t00f[d->t00_fault]);
    snprintf(v, sizeof v, "%.17g", d->t00_edge); put(ctx, "t00_edge", v);
    snprintf(v, sizeof v, "%d", d->stop); put(ctx, "stop", v);
    snprintf(v, sizeof v, "%.17g", d->step_ms); put(ctx, "step_ms", v);
    snprintf(v, sizeof v, "%.17g", d->settle_ms); put(ctx, "settle_ms", v);
    snprintf(v, sizeof v, "%.17g", d->friction); put(ctx, "friction", v);
    snprintf(v, sizeof v, "%.17g", d->head_mv); put(ctx, "head_mv", v);
    snprintf(v, sizeof v, "%.17g", d->x); put(ctx, "head", v);
}

/* ------------------------------------------------------------------------ */
/* Life                                                                      */
/* ------------------------------------------------------------------------ */

block_t *tm50_create(void) {
    static const struct { const char *name, *family; int pins; } P[TM50_NPORTS] = {
        { "J6", TM50_HEAD_FAMILY, J6_PINS }, { "J10", TM50_T00_FAMILY, J10_PINS },
        { "J11", TM50_WPROT_FAMILY, J11_PINS }, { "J14", TM50_ENABLE_FAMILY, J14_PINS },
        { "J15", TM50_STEPPER_FAMILY, J15_PINS }, { "HUB", SPINDLE_BELT_FAMILY, BELT_PINS },
    };
    tm50_t *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    bool ok = true;
    for (int i = 0; i < TM50_NPORTS; i++)
        ok = ok && port_init_wires(&d->ports[i], &d->blk, P[i].name, P[i].family, P[i].pins);
    ok = ok && port_init_runs(&d->ports[TM50_J6]) && port_init_runs(&d->ports[TM50_HUB]);
    if (!ok) {
        for (int i = 0; i < TM50_NPORTS; i++) port_free(&d->ports[i]);
        free(d);
        return NULL;
    }
    d->blk.cls = &TM50_BLOCK;
    d->blk.self = d;
    snprintf(d->blk.name, sizeof d->blk.name, "TM50-1");
    d->blk.ports = d->ports;
    d->blk.nports = TM50_NPORTS;
    d->lever_down = false;
    d->t00_blocks = true;       /* [HRM] 10.16 "hooked up inverted" (the FSM p. 4-11 labels disagree) */
    d->t00_edge = 1.5;          /* [HRM] active on tracks 0 and 0.5; the edge between 0.5 and 1 [?] */
    d->stop = 90;               /* [ALT] head range 0..90 half tracks; the real stop is unmeasured [?] */
    d->step_ms = 5.0;           /* [?] within the firmware's 10 ms per half step (plan 4 step 7) */
    d->settle_ms = 15.0;        /* [?] within the firmware's 20 ms settle; [FSM] 6A-1: 30 ms max */
    d->head_mv = 4.0;           /* [?] fitted inside [FSM] 6A-2: 1F <= 10 mV p-p at track 00,
                                 * 2F >= 3 mV p-p at track 39 (tm50_test checks both) */
    d->x = 40.0;                /* [?] wherever it was left: Altirra starts it on track 20 */
    dynamics(d);
    return &d->blk;
}

static void tm50_destroy(block_t *b) {
    tm50_t *d = self(b);
    free_surfaces(d);
    for (int i = 0; i < TM50_NPORTS; i++) port_free(&d->ports[i]);
    free(d);
}

/* ---- save states: the mechanism, its settings, and the disk's surfaces as they now are ---- */
static void tm50_save(block_t *b, state_out_t *o) {
    tm50_t *d = self(b);
    state_put_struct(o, "TM50-1 mechanism", d, offsetof(tm50_t, lever_down), sizeof *d, NULL, 0);
    for (int t = 0; t < TM50_SLOTS; t++) {
        const flux_track_t *f = &d->surf[t];
        state_u32(o, f->mag ? (uint32_t)f->samples : 0);
        if (f->mag) state_blob(o, f->mag, ((size_t)f->samples + 7) / 8);
    }
}

static const char *tm50_load(block_t *b, state_in_t *in) {
    tm50_t *d = self(b);
    free_surfaces(d);
    if (!state_get_struct(in, "TM50-1 mechanism", d, offsetof(tm50_t, lever_down), sizeof *d, NULL, 0)) return NULL;
    for (int t = 0; t < TM50_SLOTS; t++) {
        uint32_t n = state_get_u32(in);
        if (!state_ok(in)) return NULL;
        if (!n) continue;
        if (n != TM50_REV_SAMPLES) return "its diskette is damaged in the state file";
        if (!flux_track_alloc(&d->surf[t], (int)n)) return "out of memory";
        state_get_blob(in, d->surf[t].mag, ((size_t)n + 7) / 8);
    }
    return NULL;
}

const block_class_t TM50_BLOCK = {
    .type = "tm50", .title = "Tandon TM50-1 mechanism (Atari 1050)",
    .create = tm50_create, .destroy = tm50_destroy,
    .step = tm50_step, .plugged = tm50_plugged,
    .set = tm50_set, .params = tm50_params,
    .state_version = 1, .save = tm50_save, .load = tm50_load,
};
