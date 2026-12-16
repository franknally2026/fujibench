/* floppy525.c - a double sided 5.25 inch minifloppy drive mechanism as a block: see floppy525.h.
 *
 * Sources (local copies and hashes: refs/drives/floppy/SOURCES.md):
 *   [T] TEAC FD-55BV specification (FD-55B family: double sided, 48 tpi, 300 RPM).
 *       Page numbers are the document's own (PDF page = document page - 98).
 *   [S] Shugart SA455/SA465 Reference Manual 39409-1, October 1984 (PDF pages).
 * Values marked [?] are not from either: assumptions to be measured on the real mechanism. */
#include "floppy525.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "graph/state.h"

#define TICK_PS        125000ull        /* the drive's own step: 125 ns */
#define TICK_US        0.125
#define MS_PS          1000000000ull
#define REV_MS         200.0            /* [T] p. 107: index detection cycle 200 ms at 300 RPM */
/* The carriage moves one track in MOVE_MS. [T] p. 119: TRACK 00 "becomes valid more than 5.8 ms
 * after the effective receival of the STEP pulse"; taken here as the travel time of one track
 * (an inference: the manual states it as the host's minimum wait). */
#define MOVE_MS        5.8
/* Step timing limits ([T] p. 116 and figure 104, [S] 2.2.6): pulses in the same direction 6 ms
 * apart at least (3 ms on the 96 tpi SA465), 21 ms when the direction changes. */
#define STEP_MIN_MS_48 6.0
#define STEP_MIN_MS_96 3.0
#define REVERSE_MIN_MS 21.0
#define RD_PULSE_TICKS 8                /* [T] figure 107: READ DATA pulse 1 +- 0.5 us */
#define READY_TOL      0.06             /* [T] p. 120: index interval within +-6 % */
/* With no index edge for this long the ready logic gives up. [?] The TEAC text gives only the
 * conditions for becoming ready, not how a lost index is noticed. */
#define READY_LOSS_MS  (2.0 * REV_MS)
/* Track radii, [T] p. 108: track 00 at 57.150 mm (side 0) and 55.033 mm (side 1), track 39 at
 * 36.513 and 34.396 mm. The read chain (flux.h) takes 0 = outermost, 1 = innermost. */
#define R_OUTER_MM     57.150
#define R_INNER_MM     34.396

enum { T00_OK, T00_STUCK_ON, T00_STUCK_OFF };

typedef struct {
    block_t  blk;
    port_t   ports[2];
    flux_track_t surf[2][FLOPPY525_SLOTS];
    /* ---- saved from here ---- */
    /* parameters (straps and the unit's own figures) */
    int      ds;                /* DRIVE SELECT strap 0-3 */
    bool     ml;                /* ML strap: the spindle also runs while the indicator is lit */
    bool     pin34_ready;       /* RY strap on (READY on pin 34); off = XT, pin 34 left open */
    bool     term;              /* terminator network in its socket */
    int      tracks;            /* 40 (48 tpi) or 80 (96 tpi) */
    double   rpm, spinup_ms, spindown_ms, index_ms;
    bool     door_closed;
    /* the disk */
    bool     disk_in, wp_tab, index_hole, written;
    /* the mechanism */
    double   spin;              /* spindle, fraction of the unit's rated speed */
    double   angle;             /* disk position, samples past the index hole */
    int      cyl, target;       /* carriage position; where the steps have sent it */
    /* Faults a repair meets (user-set): the track 00 sensor stuck or misplaced, sticky or seized
     * head rails (old grease), a dirty or worn head (the read chain's gain and noise). */
    int      t00_fault;         /* T00_OK, T00_STUCK_ON, T00_STUCK_OFF */
    int      t00_cyl;           /* the cylinder where the sensor reports; -1: never reached */
    double   rails_drag;        /* travel time per track, times MOVE_MS (1 = healthy) */
    bool     rails_seized;
    ps_t     move_left;         /* until the carriage reaches the next track toward target */
    ps_t     last_step;
    int      last_dir;
    bool     stepped;
    uint32_t violations;
    int      side;
    bool     step_low, wd_low, hole, writing, ready, led, powered;
    int      write_pol, idx_count, rd_left;
    ps_t     last_hole;
    flux_head_t head;
} fdd_t;

static fdd_t *self(const block_t *b) { return b->self; }
static bool strong(drive_t v, int level) { return DRV_STRENGTH(v) >= S_STRONG && DRV_LEVEL(v) == level; }
static int  max_cyl(const fdd_t *d) { return d->tracks + 1; }  /* inner stopper: [?] two past the last track */

/* ------------------------------------------------------------------------ */
/* The disk                                                                  */
/* ------------------------------------------------------------------------ */

static void free_surfaces(fdd_t *d) {
    for (int s = 0; s < 2; s++)
        for (int t = 0; t < FLOPPY525_SLOTS; t++) flux_track_free(&d->surf[s][t]);
}

void floppy525_eject(block_t *b) {
    fdd_t *d = self(b);
    free_surfaces(d);
    d->disk_in = d->wp_tab = d->written = false;
    d->index_hole = true;
}

bool floppy525_insert_blank(block_t *b, bool write_protect_tab) {
    fdd_t *d = self(b);
    floppy525_eject(b);
    d->disk_in = true;
    d->wp_tab = write_protect_tab;
    return true;
}

void floppy525_set_write_protect_tab(block_t *b, bool on) { self(b)->wp_tab = on; }
void floppy525_set_index_hole(block_t *b, bool seen) { self(b)->index_hole = seen; }

static flux_track_t *slot(fdd_t *d, int side, int track, bool make) {
    if (side < 0 || side > 1 || track < 0 || track >= FLOPPY525_SLOTS) return NULL;
    flux_track_t *t = &d->surf[side][track];
    if (!t->mag && make && !flux_track_alloc(t, FLOPPY525_REV_SAMPLES)) return NULL;
    return t->mag ? t : NULL;
}

bool floppy525_load_track(block_t *b, int side, int track, const uint8_t *bits, int nbits) {
    fdd_t *d = self(b);
    if (!d->disk_in || nbits <= 0) return false;
    flux_track_t *t = slot(d, side, track, true);
    if (!t) return false;
    memset(t->mag, 0, ((size_t)t->samples + 7) / 8);
    flux_write_cells(t, bits, nbits);
    return true;
}

bool floppy525_load_flux(block_t *b, int side, int track, const flux_track_t *src) {
    fdd_t *d = self(b);
    if (!d->disk_in || !src || src->samples != FLOPPY525_REV_SAMPLES) return false;
    flux_track_t *t = slot(d, side, track, true);
    if (!t) return false;
    memcpy(t->mag, src->mag, ((size_t)t->samples + 7) / 8);
    return true;
}

const flux_track_t *floppy525_surface(const block_t *b, int side, int track) {
    return slot(self(b), side, track, false);
}
bool     floppy525_disk_in(const block_t *b) { return self(b)->disk_in; }
bool     floppy525_written(const block_t *b) { return self(b)->written; }
double   floppy525_speed(const block_t *b) { const fdd_t *d = self(b); return d->spin * d->rpm / 300.0; }
int      floppy525_cylinder(const block_t *b) { return self(b)->cyl; }
int      floppy525_head(const block_t *b) { return self(b)->side; }
bool     floppy525_ready(const block_t *b) { return self(b)->ready; }
bool     floppy525_led(const block_t *b) { return self(b)->led; }
uint32_t floppy525_step_violations(const block_t *b) { return self(b)->violations; }

/* ------------------------------------------------------------------------ */
/* The drive                                                                 */
/* ------------------------------------------------------------------------ */

static void let_go(fdd_t *d) {
    for (int pin = 1; pin <= FLOPPY34_PINS; pin++) d->ports[FLOPPY525_J1].out[pin] = DRV_Z;
    for (int pin = 1; pin <= FPWR_PINS; pin++) d->ports[FLOPPY525_J2].out[pin] = DRV_Z;
}

/* An input as the drive's receiver sees it: the controller pulls it low or lets the drive's own
 * pull-ups (terminator, or the receiver's 56k [T] figure 102) hold it high. */
static bool low(const fdd_t *d, int pin) {
    return !DRV_LEVEL(drive_join(d->ports[FLOPPY525_J1].in[pin], DRV_PULLUP));
}

static void spindle(fdd_t *d, bool driven) {
    double dt_ms = TICK_US / 1000.0;
    if (driven) { d->spin += dt_ms / d->spinup_ms; if (d->spin > 1.0) d->spin = 1.0; }
    else        { d->spin -= dt_ms / d->spindown_ms; if (d->spin < 0.0) d->spin = 0.0; }
}

/* The carriage follows the steps at one track per MOVE_MS, while the stepper has +12 V. */
static void carriage(fdd_t *d, bool v12) {
    if (d->target == d->cyl || !v12 || d->rails_seized) return;
    ps_t travel = (ps_t)(MOVE_MS * d->rails_drag * MS_PS);
    if (!d->move_left) d->move_left = travel;
    d->move_left = d->move_left > TICK_PS ? d->move_left - TICK_PS : 0;
    if (!d->move_left) {
        d->cyl += d->target > d->cyl ? 1 : -1;
        if (d->target != d->cyl) d->move_left = travel;
    }
}

static double radius(const fdd_t *d) {
    double pitch = 25.4 / (d->tracks == 80 ? 96.0 : 48.0);
    double r0 = d->side ? 55.033 : R_OUTER_MM;
    double x = (R_OUTER_MM - (r0 - d->cyl * pitch)) / (R_OUTER_MM - R_INNER_MM);
    return x < 0 ? 0 : x > 1 ? 1 : x;
}

static ps_t fdd_step(block_t *b) {
    fdd_t *d = self(b);
    port_t *j1 = &d->ports[FLOPPY525_J1], *j2 = &d->ports[FLOPPY525_J2];
    const drive_t *pw = j2->in;
    ps_t now = b->now;

    /* The drive's 0 V is one net: J2's two returns and J1's odd pins. */
    bool gnd_j2 = strong(pw[FPWR_GND_12], 0) || strong(pw[FPWR_GND_5], 0);
    bool gnd_j1 = false;
    for (int pin = 1; pin <= FLOPPY34_PINS; pin += 2) gnd_j1 |= strong(j1->in[pin], 0);
    bool gnd = gnd_j1 || gnd_j2;
    bool v5 = gnd && strong(pw[FPWR_5V], 1), v12 = gnd && strong(pw[FPWR_12V], 1);
    bool clamped = d->disk_in && d->door_closed;

    let_go(d);
    for (int pin = 1; pin <= FLOPPY34_PINS; pin += 2) j1->out[pin] = gnd_j2 ? DRIVE(S_SUPPLY, 0) : DRV_Z;
    j2->out[FPWR_GND_12] = j2->out[FPWR_GND_5] = gnd_j1 ? DRIVE(S_SUPPLY, 0) : DRV_Z;

    double rev = clamped ? d->spin * d->rpm / 300.0 : 0.0;     /* the disk, fraction of 300 RPM */
    double samples = rev * TICK_US / FLUX_SAMPLE_US;
    double angle0 = d->angle;
    d->angle += samples;
    if (d->angle >= FLOPPY525_REV_SAMPLES) d->angle -= FLOPPY525_REV_SAMPLES;
    bool hole = clamped && d->index_hole && d->angle < d->index_ms * 1000.0 / FLUX_SAMPLE_US;
    bool hole_edge = hole && !d->hole;
    d->hole = hole;

    if (!v5) {                  /* no logic: nothing drives the motor, nothing answers */
        d->powered = d->ready = d->led = d->writing = false;
        d->idx_count = d->rd_left = 0;
        spindle(d, false);
        return now + TICK_PS;
    }
    if (!d->powered) {          /* the logic comes up: inputs as they stand are no edges */
        d->powered = true;
        d->step_low = low(d, F34_STEP);
        d->wd_low = low(d, F34_WDATA);
    }

    bool sel = low(d, f34_ds_pin(d->ds));
    d->led = sel;               /* indicator condition 1 ([T] table 104): DRIVE SELECT */
    bool motor_cmd = low(d, F34_MOTOR_ON) || (d->ml && d->led);
    spindle(d, motor_cmd && v12);

    /* READY ([T] p. 120) */
    if (!clamped || !motor_cmd || rev < 0.5) {
        d->ready = false;
        d->idx_count = 0;
    } else if (hole_edge) {
        if (d->idx_count) {
            double ms = (double)(now - d->last_hole) / (double)MS_PS;
            bool in_tol = ms >= REV_MS * (1 - READY_TOL) && ms <= REV_MS * (1 + READY_TOL);
            d->ready = in_tol;
        }
        d->idx_count++;
        d->last_hole = now;
    } else if (d->idx_count && (double)(now - d->last_hole) / (double)MS_PS > READY_LOSS_MS) {
        d->ready = false;
        d->idx_count = 0;
    }

    bool wp = d->disk_in && d->wp_tab;      /* no disk: the notch sensor sees light, [?] */
    bool write_mode = sel && low(d, F34_WGATE) && !wp;      /* [T] p. 116 (5)(b) */
    /* TRACK 00 from the sensor: where it sits (t00_cyl, 0 when aligned), or stuck either way. The
     * drive's own step-out inhibit follows the sensor, as on the real unit, so a misplaced
     * sensor stops a restore early, and one never reached lets the carriage sit on the stop. */
    bool at_sensor = d->t00_cyl >= 0 && d->cyl == d->t00_cyl && d->target == d->t00_cyl;
    bool trk00 = d->t00_fault == T00_STUCK_ON ? true : d->t00_fault == T00_STUCK_OFF ? false : at_sensor;

    /* STEP: the trailing edge moves the head ([T] p. 116 (4)) */
    bool step_low = low(d, F34_STEP);
    if (d->step_low && !step_low && sel && !write_mode) {
        int dir = low(d, F34_DIR) ? 1 : -1;
        if (!(dir < 0 && trk00)) {
            if (d->stepped) {
                double gap = (double)(now - d->last_step) / (double)MS_PS;
                double min = dir != d->last_dir ? REVERSE_MIN_MS : d->tracks == 80 ? STEP_MIN_MS_96 : STEP_MIN_MS_48;
                if (gap < min) d->violations++;
            }
            d->stepped = true;
            d->last_step = now;
            d->last_dir = dir;
            if (v12) {
                d->target += dir;
                if (d->target < 0) d->target = 0;
                if (d->target > max_cyl(d)) d->target = max_cyl(d);
            }
        }
    }
    d->step_low = step_low;
    carriage(d, v12);
    bool moving = d->target != d->cyl;

    /* SIDE ONE SELECT, effective while selected; the read chain starts afresh on the other head */
    if (sel) {
        int side = low(d, F34_SIDE1) ? 1 : 0;
        if (side != d->side) { d->side = side; flux_head_reset(&d->head); }
    }

    /* Write or read the surface under the head */
    bool wd_low = low(d, F34_WDATA);
    d->head.pos = angle0;
    if (write_mode) {
        if (!d->writing) { d->writing = true; d->write_pol = d->head.pol; }
        if (wd_low && !d->wd_low) d->write_pol ^= 1;       /* the leading edge reverses the current */
        flux_track_t *t = clamped && !moving ? slot(d, d->side, d->cyl, samples > 0) : NULL;
        flux_head_write(&d->head, t, TICK_US, samples, d->write_pol);
        if (t && samples > 0) d->written = true;
        d->rd_left = 0;
    } else {
        if (d->writing) { d->writing = false; flux_head_reset(&d->head); }
        flux_track_t *t = clamped && !moving ? slot(d, d->side, d->cyl, false) : NULL;
        flux_head_read(&d->head, t, TICK_US, samples, radius(d), rev);
        if (d->rd_left) d->rd_left--;
        if (flux_head_pulse(&d->head)) d->rd_left = RD_PULSE_TICKS;
    }
    d->wd_low = wd_low;

    /* Outputs: open collector, only while selected ([T] p. 115 (1)(c)) */
    drive_t *o = j1->out;
    if (sel) {
        if (hole && d->ready) o[F34_INDEX] = DRV_LO;
        if (trk00) o[F34_TRK00] = DRV_LO;
        if (wp) o[F34_WPT] = DRV_LO;
        if (d->rd_left && d->ready && !d->writing) o[F34_RDATA] = DRV_LO;
        if (d->pin34_ready && d->ready) o[F34_READY] = DRV_LO;
    }
    /* Terminators to +5 V ([T] p. 111, figure 102) */
    o[f34_ds_pin(d->ds)] = DRV_PULLUP;
    if (d->term) {
        static const int net[] = { F34_IN_USE, F34_MOTOR_ON, F34_DIR, F34_STEP, F34_WDATA, F34_WGATE, F34_SIDE1 };
        for (size_t i = 0; i < sizeof net / sizeof net[0]; i++) o[net[i]] = DRV_PULLUP;
    }
    return now + TICK_PS;
}

static void fdd_plugged(block_t *b, port_t *p) {
    if (!p->link)
        for (int pin = 1; pin <= p->npins; pin++) p->out[pin] = DRV_Z;
    (void)b;
}

/* ------------------------------------------------------------------------ */
/* Parameters                                                                */
/* ------------------------------------------------------------------------ */

static const char *onoff(const char *v, bool *out) {
    if (!strcmp(v, "on")) *out = true;
    else if (!strcmp(v, "off")) *out = false;
    else return "on or off";
    return NULL;
}

static const char *number(const char *v, double lo, double hi, double *out) {
    char *end;
    double x = strtod(v, &end);
    if (end == v || *end || x < lo || x > hi) return "out of range";
    *out = x;
    return NULL;
}

static const char *fdd_set(block_t *b, const char *key, const char *value) {
    fdd_t *d = self(b);
    if (!strcmp(key, "ds")) {
        if (strlen(value) != 1 || value[0] < '0' || value[0] > '3') return "ds is 0, 1, 2 or 3";
        d->ds = value[0] - '0';
        return NULL;
    }
    if (!strcmp(key, "ml")) return onoff(value, &d->ml);
    if (!strcmp(key, "terminator")) return onoff(value, &d->term);
    if (!strcmp(key, "pin34")) {
        if (!strcmp(value, "ready")) d->pin34_ready = true;
        else if (!strcmp(value, "open")) d->pin34_ready = false;
        else return "pin34 is ready or open";
        return NULL;
    }
    if (!strcmp(key, "tracks")) {
        if (!strcmp(value, "40")) d->tracks = 40;
        else if (!strcmp(value, "80")) d->tracks = 80;
        else return "tracks is 40 or 80";
        if (d->target > max_cyl(d)) d->target = d->cyl = max_cyl(d);
        return NULL;
    }
    if (!strcmp(key, "rpm")) return number(value, 100, 400, &d->rpm);
    if (!strcmp(key, "spinup_ms")) return number(value, 1, 10000, &d->spinup_ms);
    if (!strcmp(key, "spindown_ms")) return number(value, 1, 60000, &d->spindown_ms);
    if (!strcmp(key, "index_ms")) return number(value, 0.1, 50, &d->index_ms);
    if (!strcmp(key, "t00_fault")) {
        if (!strcmp(value, "none")) d->t00_fault = T00_OK;
        else if (!strcmp(value, "stuck-on")) d->t00_fault = T00_STUCK_ON;
        else if (!strcmp(value, "stuck-off")) d->t00_fault = T00_STUCK_OFF;
        else return "t00_fault is none, stuck-on or stuck-off";
        return NULL;
    }
    if (!strcmp(key, "t00_cyl")) {
        double c;
        const char *why = number(value, -1, 3, &c);
        if (why) return why;
        d->t00_cyl = (int)c;
        return NULL;
    }
    if (!strcmp(key, "rails_drag")) return number(value, 1, 100, &d->rails_drag);
    if (!strcmp(key, "rails_seized")) return onoff(value, &d->rails_seized);
    if (!strcmp(key, "head_gain")) {
        double v;
        const char *why = number(value, 0.05, 2, &v);
        if (!why) d->head.gain = (float)v;
        return why;
    }
    if (!strcmp(key, "head_noise")) {
        double v;
        const char *why = number(value, 0, 50, &v);
        if (!why) d->head.noise = (float)v;
        return why;
    }
    if (!strcmp(key, "door")) {
        if (!strcmp(value, "closed")) d->door_closed = true;
        else if (!strcmp(value, "open")) d->door_closed = false;
        else return "door is closed or open";
        return NULL;
    }
    return "no such parameter";
}

static void fdd_params(block_t *b, void (*put)(void *ctx, const char *key, const char *value), void *ctx) {
    fdd_t *d = self(b);
    char v[32];
    snprintf(v, sizeof v, "%d", d->ds); put(ctx, "ds", v);
    put(ctx, "ml", d->ml ? "on" : "off");
    put(ctx, "pin34", d->pin34_ready ? "ready" : "open");
    put(ctx, "terminator", d->term ? "on" : "off");
    put(ctx, "tracks", d->tracks == 80 ? "80" : "40");
    snprintf(v, sizeof v, "%.17g", d->rpm); put(ctx, "rpm", v);
    snprintf(v, sizeof v, "%.17g", d->spinup_ms); put(ctx, "spinup_ms", v);
    snprintf(v, sizeof v, "%.17g", d->spindown_ms); put(ctx, "spindown_ms", v);
    snprintf(v, sizeof v, "%.17g", d->index_ms); put(ctx, "index_ms", v);
    put(ctx, "door", d->door_closed ? "closed" : "open");
    static const char *const t00[] = { "none", "stuck-on", "stuck-off" };
    put(ctx, "t00_fault", t00[d->t00_fault]);
    snprintf(v, sizeof v, "%d", d->t00_cyl); put(ctx, "t00_cyl", v);
    snprintf(v, sizeof v, "%.17g", d->rails_drag); put(ctx, "rails_drag", v);
    put(ctx, "rails_seized", d->rails_seized ? "on" : "off");
    snprintf(v, sizeof v, "%.9g", (double)d->head.gain); put(ctx, "head_gain", v);
    snprintf(v, sizeof v, "%.9g", (double)d->head.noise); put(ctx, "head_noise", v);
}

/* ------------------------------------------------------------------------ */
/* Life                                                                      */
/* ------------------------------------------------------------------------ */

block_t *floppy525_create(void) {
    fdd_t *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    if (!port_init_wires(&d->ports[FLOPPY525_J1], &d->blk, "J1", FLOPPY34_FAMILY, FLOPPY34_PINS) ||
        !port_init_wires(&d->ports[FLOPPY525_J2], &d->blk, "J2", FLOPPY_POWER_FAMILY, FPWR_PINS)) {
        port_free(&d->ports[0]); port_free(&d->ports[1]); free(d);
        return NULL;
    }
    d->blk.cls = &FLOPPY525_BLOCK;
    d->blk.self = d;
    snprintf(d->blk.name, sizeof d->blk.name, "FDD");
    d->blk.ports = d->ports;
    d->blk.nports = 2;
    d->ds = 0;                  /* as the XF551's mechanism answers; a retail FD-55 ships on DS1 */
    d->term = true;             /* [T] p. 111: shipped with every terminator fitted */
    d->tracks = 40;
    d->rpm = 300.0;
    d->spinup_ms = 300.0;       /* [S] 1.3.2: typical motor start time 300 ms ([T]: within 400 ms) */
    d->spindown_ms = 500.0;     /* [?] coasting to rest: in neither manual */
    d->index_ms = 3.75;         /* [T] figure 106: 2-5.5 ms; the middle of the range [?] */
    d->door_closed = true;
    d->t00_fault = T00_OK;
    d->t00_cyl = 0;
    d->rails_drag = 1.0;
    d->rails_seized = false;
    d->index_hole = true;
    flux_head_init(&d->head, 0xF55B1u);
    let_go(d);
    return &d->blk;
}

static void fdd_destroy(block_t *b) {
    fdd_t *d = self(b);
    free_surfaces(d);
    port_free(&d->ports[0]);
    port_free(&d->ports[1]);
    free(d);
}

/* ---- save states: the mechanism, its straps, and the disk's surfaces as they now are ---- */
static void fdd_save(block_t *b, state_out_t *o) {
    fdd_t *d = self(b);
    state_put_struct(o, "5.25 floppy drive", d, offsetof(fdd_t, ds), sizeof *d, NULL, 0);
    for (int s = 0; s < 2; s++)
        for (int t = 0; t < FLOPPY525_SLOTS; t++) {
            const flux_track_t *f = &d->surf[s][t];
            state_u32(o, f->mag ? (uint32_t)f->samples : 0);
            if (f->mag) state_blob(o, f->mag, ((size_t)f->samples + 7) / 8);
        }
}

static const char *fdd_load(block_t *b, state_in_t *in) {
    fdd_t *d = self(b);
    free_surfaces(d);
    if (!state_get_struct(in, "5.25 floppy drive", d, offsetof(fdd_t, ds), sizeof *d, NULL, 0)) return NULL;
    for (int s = 0; s < 2; s++)
        for (int t = 0; t < FLOPPY525_SLOTS; t++) {
            uint32_t n = state_get_u32(in);
            if (!state_ok(in)) return NULL;
            if (!n) continue;
            if (n != FLOPPY525_REV_SAMPLES) return "its diskette is damaged in the state file";
            if (!flux_track_alloc(&d->surf[s][t], (int)n)) return "out of memory";
            state_get_blob(in, d->surf[s][t].mag, ((size_t)n + 7) / 8);
        }
    return NULL;
}

const block_class_t FLOPPY525_BLOCK = {
    .type = "floppy525", .title = "5.25\" floppy drive",
    .create = floppy525_create, .destroy = fdd_destroy,
    .step = fdd_step, .plugged = fdd_plugged,
    .set = fdd_set, .params = fdd_params,
    .state_version = 1, .save = fdd_save, .load = fdd_load,
};
