/* tm50_spindle.c - TM50 spindle drive (motor, tachometer, belt, flywheel): see tm50_spindle.h.
 *
 * Defaults, and where each comes from:
 *
 *   r_arm        11 ohm             Sams CD13 p.6: "11 ohms between pins 1 and 2" of P1.
 *   l_arm        1 mH               ASSUMPTION (not published; sets only the current's 90 us lag).
 *   ke           0.0282 V s/rad     DERIVED from Sams' running voltages: Q4 base 0.2 V with R63/R64
 *                (motor shaft)      4.7K each from MOTOR CONTROL (0.1 V) and the R80 1 ohm sense
 *                                   gives I = 0.3 A; J1-1 at 7.0 V less 0.3 V on R80 and 3.3 V on
 *                                   11 ohm leaves 3.4 V of back EMF at 288 RPM, i.e. 120.6 rad/s at
 *                                   the motor with ratio 4. Single-digit meter readings: +-30 %.
 *   ratio        4                  ASSUMPTION (spindle pulley over motor pulley; not published).
 *   tach_cycles  18 per motor turn  ASSUMPTION. Only tach_cycles x ratio matters to the servo: 72
 *                                   tach cycles per spindle turn is DERIVED from Sams' U5 pin 10 at
 *                                   4.0 V with V+ 7.7 V: f = (4.0 / 7.7) / (C47 0.01 uF x R81 150K)
 *                                   = 346 Hz at 288 RPM (4.8 turns/s) = 72.1 per turn.
 *   tach_vpk     6.0 V at 300 RPM   TM50 manual 4-14: the tach signal "is 12 volts A.C."; taken as
 *                                   12 V peak to peak (ASSUMPTION: could be RMS). In proportion to
 *                                   speed.
 *   r_tach       186 ohm            Sams p.6. Not used: the run carries the open-circuit voltage
 *                                   (the 1050 loads it with 20K: under 1 % of the swing).
 *   j_motor      2e-6 kg m^2        ASSUMPTION (small DC motor rotor).
 *   j_spindle    1e-4 kg m^2        ASSUMPTION (spindle pulley as the flywheel, hub, shaft: an
 *                                   aluminium pulley of 76 mm x 6 mm alone is 5e-5).
 *   fric_motor   1.0e-3 N m         ASSUMPTION (brushes and bearings, at the motor shaft).
 *   fric_spindle 6.0e-3 N m         ASSUMPTION (spindle bearings). With disk_drag below, the
 *                                   running current is Sams' 0.3 A (the split is assumed).
 *   disk_drag    24e-3 N m          ASSUMPTION: what a clamped diskette (jacket liner, pressure pad,
 *                                   loaded head) puts on the hub while the mechanism's CLAMPED pin
 *                                   is high. Sized so the running current is Sams' 0.3 A.
 *   belt_grip    0.15 N m           ASSUMPTION (at the spindle; twice what a healthy spin-up needs).
 *   belt_slip    0                  fault parameter, 0 .. 1.
 *   CV0          0.01 N m s/rad     ASSUMPTION: a slipping belt's drag grows with the slip speed.
 */
#include "tm50_spindle.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "links/chip_pins.h"
#include "links/spindle_belt.h"
#include "links/tm50_motor.h"
#include "graph/state.h"

#define STEP_PS   5000000ull      /* 5 us */
#define TWO_PI    6.283185307179586
#define W0        0.2             /* rad/s: Coulomb friction rounded off within this of standstill */
#define KINETIC   0.8             /* ASSUMPTION: a slipping belt carries 0.8 of its grip */
#define CV0       0.01            /* ASSUMPTION, see above */

enum { TACH_OK, TACH_OPEN, TACH_SHORT };

typedef struct {
    block_t blk;
    port_t  ports[2];              /* P1, HUB */
    /* parameters (saved too) */
    double  r_arm, l_arm, ke, ratio, tach_vpk, j_motor, j_spindle, fric_motor, fric_spindle;
    double  belt_grip, belt_slip, disk_drag;
    int     tach_cycles, tach;
    bool    belt, winding;
    /* state */
    double  i;                     /* armature current, A */
    double  wm, ws;                /* motor and spindle speed, rad/s */
    double  thm;                   /* motor angle, rad, 0 .. 2 pi */
    double  ths;                   /* spindle angle, turns, 0 .. 1 (for tests; not on the port) */
    bool    stuck;                 /* the belt grips */
} spin_t;

static spin_t *self(const block_t *b) { return b->self; }

static double run_last(const pin_run_t *r) { return r && r->n ? r->v[r->n - 1] : NAN; }
static double far_v(const port_t *p, int k) {
    const pin_run_t *r = port_in_run(p, k);
    return r && !r->sum ? run_last(r) : NAN;
}

static void put(port_t *p, int k, double v, bool sum, ps_t at) {
    float x = (float)v;
    pin_drive_samples(p, k, &x, 1, 1e12 / (double)STEP_PS, at);
    p->run[k].sum = sum;
}

static ps_t spin_step(block_t *b) {
    spin_t *s = self(b);
    port_t *p1 = &s->ports[0], *hub = &s->ports[1];
    const double dt = (double)STEP_PS * 1e-12, r = s->ratio;

    /* the armature, on what the board puts across it */
    double v1 = far_v(p1, TM50_MOTOR_P), v2 = far_v(p1, TM50_MOTOR_RET);
    bool driven = s->winding && !isnan(v1) && !isnan(v2);
    if (!driven) s->i = 0;
    else {
        double inf = (v1 - v2 - s->ke * s->wm) / s->r_arm;
        s->i = inf + (s->i - inf) * exp(-dt * s->r_arm / s->l_arm);
    }
    double te = s->ke * s->i;

    /* friction and the diskette's drag */
    bool clamped = DRV_STRENGTH(hub->in[BELT_CLAMPED]) > S_Z && DRV_LEVEL(hub->in[BELT_CLAMPED]);
    double drag = clamped ? s->disk_drag : 0.0;
    double tfm = s->fric_motor * tanh(s->wm / W0);
    double tfs = (s->fric_spindle + drag) * tanh(s->ws / W0);

    /* the belt */
    double grip = s->belt ? s->belt_grip * (1 - s->belt_slip) : 0;
    if (s->stuck) {
        double jc = s->j_motor * r * r + s->j_spindle;
        double as = ((te - tfm) * r - tfs) / jc;
        double tb = s->j_spindle * as + tfs;                   /* what the belt must carry */
        if (fabs(tb) <= grip) {
            s->ws += as * dt;
            s->wm = s->ws * r;
        } else {
            s->stuck = false;
        }
    }
    if (!s->stuck) {
        double slip = s->wm / r - s->ws;
        double tb = 0;
        if (s->belt && grip > 0) tb = (slip > 0 ? 1 : slip < 0 ? -1 : 0) * KINETIC * grip + CV0 * (1 - s->belt_slip) * slip;
        s->wm += (te - tfm - tb / r) / s->j_motor * dt;
        s->ws += (tb - tfs) / s->j_spindle * dt;
        double after = s->wm / r - s->ws;
        if (s->belt && grip > 0 && (after == 0 || (after > 0) != (slip > 0))) {
            /* the pulleys meet: they turn together if the belt can hold them so */
            double jc = s->j_motor * r * r + s->j_spindle;
            double w = (s->j_motor * r * s->wm + s->j_spindle * s->ws) / jc;
            double as = ((te - tfm) * r - tfs) / jc;
            if (fabs(s->j_spindle * as + tfs) <= grip) {
                s->ws = w;
                s->wm = w * r;
                s->stuck = true;
            }
        }
    }
    s->thm = fmod(s->thm + s->wm * dt, TWO_PI);
    if (s->thm < 0) s->thm += TWO_PI;
    s->ths = fmod(s->ths + s->ws * dt / TWO_PI, 1.0);
    if (s->ths < 0) s->ths += 1.0;

    ps_t at = b->now + STEP_PS;
    /* the lead: the armature current, and the tachometer */
    if (driven) {
        put(p1, TM50_MOTOR_P, -s->i, true, at);
        put(p1, TM50_MOTOR_RET, s->i, true, at);
    } else {
        pin_drive_no_samples(p1, TM50_MOTOR_P);
        pin_drive_no_samples(p1, TM50_MOTOR_RET);
    }
    double v4 = far_v(p1, TM50_TACH_P);
    if (isnan(v4)) v4 = 0;
    if (s->tach == TACH_OPEN) pin_drive_no_samples(p1, TM50_TACH_N);
    else {
        double w300 = TWO_PI * 5.0 * r;
        double amp = s->tach == TACH_SHORT ? 0 : s->tach_vpk * s->wm / w300;
        put(p1, TM50_TACH_N, v4 + amp * sin(s->tach_cycles * s->thm), false, at);
    }
    /* the hub */
    put(hub, BELT_SPEED, s->ws * 60.0 / TWO_PI, false, at);
    hub->out[BELT_SPEED] = DRV_Z;
    return at;
}

double tm50_spindle_rpm(const block_t *b) { return self(b)->ws * 60.0 / TWO_PI; }
double tm50_spindle_motor_rpm(const block_t *b) { return self(b)->wm * 60.0 / TWO_PI; }
double tm50_spindle_current(const block_t *b) { return self(b)->i; }
double tm50_spindle_angle(const block_t *b) { return self(b)->ths; }

typedef struct { const char *key; size_t off; double lo, hi; } num_param_t;
static const num_param_t nums[] = {
    { "r_arm", offsetof(spin_t, r_arm), 0.1, 1000 },
    { "l_arm", offsetof(spin_t, l_arm), 1e-6, 1 },
    { "ke", offsetof(spin_t, ke), 1e-4, 1 },
    { "ratio", offsetof(spin_t, ratio), 0.1, 20 },
    { "tach_vpk", offsetof(spin_t, tach_vpk), 0, 50 },
    { "j_motor", offsetof(spin_t, j_motor), 1e-8, 1e-2 },
    { "j_spindle", offsetof(spin_t, j_spindle), 1e-7, 1e-1 },
    { "fric_motor", offsetof(spin_t, fric_motor), 0, 1 },
    { "fric_spindle", offsetof(spin_t, fric_spindle), 0, 1 },
    { "belt_grip", offsetof(spin_t, belt_grip), 0, 10 },
    { "belt_slip", offsetof(spin_t, belt_slip), 0, 1 },
    { "disk_drag", offsetof(spin_t, disk_drag), 0, 1 },
};

static const char *spin_set(block_t *b, const char *key, const char *value) {
    spin_t *s = self(b);
    for (size_t k = 0; k < sizeof nums / sizeof *nums; k++) {
        if (strcmp(key, nums[k].key)) continue;
        char *end;
        double v = strtod(value, &end);
        if (end == value || *end || !(v >= nums[k].lo && v <= nums[k].hi)) return "out of range";
        *(double *)((char *)s + nums[k].off) = v;
        return NULL;
    }
    if (!strcmp(key, "tach_cycles")) {
        int n = atoi(value);
        if (n < 1 || n > 1000) return "1 to 1000 cycles a turn";
        s->tach_cycles = n;
        return NULL;
    }
    if (!strcmp(key, "tach")) {
        if (!strcmp(value, "ok")) s->tach = TACH_OK;
        else if (!strcmp(value, "open")) s->tach = TACH_OPEN;
        else if (!strcmp(value, "short")) s->tach = TACH_SHORT;
        else return "ok, open or short";
        return NULL;
    }
    if (!strcmp(key, "belt") || !strcmp(key, "winding")) {
        bool on = !strcmp(value, "on") || !strcmp(value, "ok");
        if (!on && strcmp(value, "off") && strcmp(value, "open")) return "on/ok or off/open";
        if (key[0] == 'b') s->belt = on; else s->winding = on;
        if (!s->belt) s->stuck = false;
        return NULL;
    }
    return "no such parameter";
}

static void spin_params(block_t *b, void (*putp)(void *ctx, const char *key, const char *value), void *ctx) {
    spin_t *s = self(b);
    char v[40];
    for (size_t k = 0; k < sizeof nums / sizeof *nums; k++) {
        snprintf(v, sizeof v, "%.9g", *(double *)((char *)s + nums[k].off));
        putp(ctx, nums[k].key, v);
    }
    snprintf(v, sizeof v, "%d", s->tach_cycles);
    putp(ctx, "tach_cycles", v);
    putp(ctx, "tach", s->tach == TACH_OPEN ? "open" : s->tach == TACH_SHORT ? "short" : "ok");
    putp(ctx, "belt", s->belt ? "on" : "off");
    putp(ctx, "winding", s->winding ? "ok" : "open");
}

block_t *tm50_spindle_create(void) {
    spin_t *s = calloc(1, sizeof *s);
    if (!s) return NULL;
    s->blk.cls = &TM50_SPINDLE_BLOCK;
    s->blk.self = s;
    snprintf(s->blk.name, sizeof s->blk.name, "Spindle");
    if (!port_init_wires(&s->ports[0], &s->blk, "P1", TM50_MOTOR_FAMILY, TM50_MOTOR_PINS) ||
        !port_init_runs(&s->ports[0]) ||
        !port_init_wires(&s->ports[1], &s->blk, "HUB", SPINDLE_BELT_FAMILY, BELT_PINS) ||
        !port_init_runs(&s->ports[1])) {
        port_free(&s->ports[0]);
        port_free(&s->ports[1]);
        free(s);
        return NULL;
    }
    s->blk.ports = s->ports;
    s->blk.nports = 2;
    s->r_arm = 11.0;
    s->l_arm = 1e-3;
    s->ke = 0.0282;
    s->ratio = 4.0;
    s->tach_cycles = 18;
    s->tach_vpk = 6.0;
    s->j_motor = 2e-6;
    s->j_spindle = 1e-4;
    s->fric_motor = 1.0e-3;
    s->fric_spindle = 6.0e-3;
    s->belt_grip = 0.15;
    s->belt_slip = 0;
    s->disk_drag = 24e-3;
    s->tach = TACH_OK;
    s->belt = true;
    s->winding = true;
    s->stuck = true;
    return &s->blk;
}

static void spin_destroy(block_t *b) {
    spin_t *s = self(b);
    port_free(&s->ports[0]);
    port_free(&s->ports[1]);
    free(s);
}

/* Save states: the parameters and the motion (current, speeds, angles, belt grip). */
static void spin_save(block_t *b, state_out_t *o) {
    state_put_struct(o, "TM50 spindle", b->self, offsetof(spin_t, r_arm), sizeof(spin_t), NULL, 0);
}

static const char *spin_load(block_t *b, state_in_t *in) {
    state_get_struct(in, "TM50 spindle", b->self, offsetof(spin_t, r_arm), sizeof(spin_t), NULL, 0);
    return NULL;
}

const block_class_t TM50_SPINDLE_BLOCK = {
    .type = "tm50-spindle", .title = "TM50 spindle motor, belt and flywheel",
    .create = tm50_spindle_create, .destroy = spin_destroy, .step = spin_step, .set = spin_set,
    .params = spin_params, .state_version = 1, .save = spin_save, .load = spin_load,
};
