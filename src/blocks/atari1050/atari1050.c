/* atari1050.c - the Atari 1050 as a block: see atari1050.h and drive1050.h. */
#include "atari1050.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "drive1050.h"
#include "diskimage/atr.h"
#include "diskimage/atr_flux.h"
#include "links/ac_power_9v.h"

#define A1050_CLOCK_PS ((ps_t)(1e12 / D1050_CPU_HZ))     /* one drive clock, 1 us */
/* One step is an Atari machine cycle long, as the 810's is: while the computer steps the blocks
 * on its SIO port once per cycle, the drive keeps time by running the clocks that fall due. */
#define A1050_STEP_PS ((ps_t)(1e12 / 1789773.0))
/* The adapter on J13 is stepped once this much of the drive's time has passed (its runs span
 * 16 samples of 25 us each side of its time). */
#define A1050_MAINS_PS ((ps_t)400000000)

typedef struct {
    block_t      blk;
    port_t       ports[A1050_NPORTS];
    drive1050_t  drive;
    ps_t         due;                   /* time run toward the next drive clock */
    ps_t         mains_due;
    bool         switch_on;             /* S1 */
    char         rom_path[512];
    char         name[128];
    int          profile;               /* the format the diskette was laid down in, -1 none */
    bool         image_xfd;
} a1050_t;

static a1050_t *self(const block_t *b) { return b->self; }

/* ---- the jacks ---- */

static bool strong(drive_t v, int level) { return DRV_STRENGTH(v) >= S_STRONG && DRV_LEVEL(v) == level; }

/* What the cable in jack k drives on a pin (nothing without the cable's ground). */
static drive_t jack_in(const a1050_t *d, int k, int pin) {
    const port_t *p = &d->ports[k];
    if (!p->link || !(strong(p->in[SIO_GND_A], 0) || strong(p->in[SIO_GND_B], 0))) return DRV_Z;
    return p->in[pin];
}

/* A line as U1's receivers see it: both jacks' cables on the one wire, high when nothing drives
 * it (the board's pull-ups, R72-R75). */
static int line(const a1050_t *d, int pin) {
    drive_t v = drive_join(jack_in(d, A1050_SIO_IN, pin), jack_in(d, A1050_SIO_CHAIN, pin));
    return DRV_STRENGTH(v) == S_Z ? 1 : DRV_LEVEL(v);
}

static int computer_on(const a1050_t *d) {
    drive_t v = drive_join(jack_in(d, A1050_SIO_IN, SIO_READY), jack_in(d, A1050_SIO_CHAIN, SIO_READY));
    return DRV_STRENGTH(v) >= S_STRONG && DRV_LEVEL(v);
}

/* The two jacks are wired pin for pin, so each carries what the other's cable drives; the drive
 * adds its ground and, through U1, its DATA IN driver (open collector, on for a space). */
static void give_outputs(a1050_t *d) {
    for (int k = 0; k < 2; k++) {
        port_t *p = &d->ports[k];
        for (int pin = 1; pin <= SIO_PINS; pin++) p->out[pin] = jack_in(d, k ^ 1, pin);
        p->out[SIO_GND_A] = p->out[SIO_GND_B] = DRIVE(S_SUPPLY, 0);
        if (d->drive.powered && !d->drive.sio_tx) p->out[SIO_DATA_IN] = drive_join(p->out[SIO_DATA_IN], DRV_LO);
    }
}

/* The supply: a live adapter on J13 and S1 on. */
static bool mains(const a1050_t *d) {
    const port_t *j = &d->ports[A1050_J13];
    if (!j->link || !d->switch_on) return false;
    drive_t a = j->in[AC9V_PIN], b = j->in[AC9V_SLEEVE];
    return DRV_STRENGTH(a) >= S_SUPPLY && DRV_STRENGTH(b) >= S_SUPPLY && DRV_LEVEL(a) != DRV_LEVEL(b);
}

static void power_check(a1050_t *d) { drive1050_power(&d->drive, mains(d)); }

/* ---- the block ---- */

static void a1050_settle(block_t *b) { give_outputs(self(b)); }

static ps_t a1050_step(block_t *b) {
    a1050_t *d = self(b);
    if (b->now >= d->mains_due) {
        d->mains_due = b->now + A1050_MAINS_PS;
        port_step_far(&d->ports[A1050_J13]);
    }
    power_check(d);
    int cmd = line(d, SIO_COMMAND), dout = line(d, SIO_DATA_OUT), rdy = computer_on(d);
    for (d->due += A1050_STEP_PS; d->due >= A1050_CLOCK_PS; d->due -= A1050_CLOCK_PS)
        drive1050_clock(&d->drive, cmd, dout, rdy);
    give_outputs(d);
    /* the jack toward the computer is the one its +5 V comes in on; the drive steps what is
     * plugged into its other jack, as the computer does its own */
    for (int k = 0; k < 2; k++) {
        drive_t v = d->ports[k].in[SIO_READY];
        if (d->ports[k].link && DRV_STRENGTH(v) >= S_STRONG && DRV_LEVEL(v)) {
            if (d->ports[k ^ 1].link) port_step_far(&d->ports[k ^ 1]);
            break;
        }
    }
    return b->now + A1050_STEP_PS;
}

static void a1050_plugged(block_t *b, port_t *p) {
    a1050_t *d = self(b);
    if (p == &d->ports[A1050_J13]) {
        if (p->link) port_step_far(p);
        d->mains_due = b->now + A1050_MAINS_PS;
        power_check(d);
    }
    give_outputs(d);
}

static void a1050_power(block_t *b, bool on) {
    a1050_t *d = self(b);
    d->switch_on = on;
    power_check(d);
}

static uint8_t *read_file(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *buf = n > 0 && n < 1024 * 1024 ? malloc((size_t)n) : NULL;
    if (buf && fread(buf, 1, (size_t)n, f) != (size_t)n) { free(buf); buf = NULL; }
    fclose(f);
    *len = buf ? (size_t)n : 0;
    return buf;
}

static const char *number(const char *v, double lo, double hi, double *out) {
    char *end;
    double x = strtod(v, &end);
    if (end == v || *end || x < lo || x > hi) return "out of range";
    *out = x;
    return NULL;
}

static const char *a1050_set(block_t *b, const char *key, const char *value) {
    a1050_t *d = self(b);
    drive1050_t *dr = &d->drive;
    double x;
    if (!strcmp(key, "rom")) {
        if (!value[0]) { drive1050_fit_rom(dr, NULL, 0); d->rom_path[0] = 0; return NULL; }
        size_t len;
        uint8_t *buf = read_file(value, &len);
        if (!buf) return "cannot read that ROM file";
        bool ok = drive1050_fit_rom(dr, buf, (int)len);
        free(buf);
        if (!ok) return "U10 takes a 4096 byte 2732 or 2332";
        snprintf(d->rom_path, sizeof d->rom_path, "%s", value);
        return NULL;
    }
    if (!strcmp(key, "drive")) {
        int n = atoi(value);
        if (n < 1 || n > 4 || value[1]) return "S2 sets drive 1, 2, 3 or 4";
        dr->drive_code = (uint8_t)(n - 1);
        return NULL;
    }
    if (!strcmp(key, "power")) {
        if (strcmp(value, "on") && strcmp(value, "off")) return "S1 is on or off";
        a1050_power(b, !strcmp(value, "on"));
        return NULL;
    }
    if (!strcmp(key, "fdc")) {
        if (strcmp(value, "2793") && strcmp(value, "2797")) return "U13 is a 2793 or a 2797";
        dr->fdc.variant = atoi(value);
        return NULL;
    }
    if (!strcmp(key, "read_chain")) {
        if (strcmp(value, "behavioural") && strcmp(value, "analog")) return "the read chain is behavioural or analog";
        if (!drive1050_set_chain(dr, !strcmp(value, "analog"))) return "the analog read chain could not be built";
        return NULL;
    }
    if (!strcmp(key, "lever")) {
        if (strcmp(value, "down") && strcmp(value, "up")) return "the lever is down or up";
        dr->lever_down = !strcmp(value, "down");
        return NULL;
    }
    if (!strcmp(key, "wp_tab")) {
        if (strcmp(value, "on") && strcmp(value, "off")) return "the tab is on or off";
        dr->wp_tab = !strcmp(value, "on");
        return NULL;
    }
    const char *why;
    if (!strcmp(key, "vco_hz")) { if ((why = number(value, 2e6, 6e6, &x))) return why; dr->fdc.an.vco_hz = x; return NULL; }
    if (!strcmp(key, "rpw_ns")) { if ((why = number(value, 50, 2000, &x))) return why; dr->fdc.an.rpw_ns = x; return NULL; }
    if (!strcmp(key, "loop_gain")) { if ((why = number(value, 0, 10, &x))) return why; dr->fdc.an.loop_gain = x; return NULL; }
    if (!strcmp(key, "rpm")) { if ((why = number(value, 0, 400, &x))) return why; dr->rpm_set = x; return NULL; }
    if (!strcmp(key, "spin_ms")) { if ((why = number(value, 1, 10000, &x))) return why; dr->spin_ms = x; return NULL; }
    if (!strcmp(key, "step_ms")) { if ((why = number(value, 0.5, 100, &x))) return why; dr->step_ms = x; drive1050_dynamics(dr); return NULL; }
    if (!strcmp(key, "settle_ms")) { if ((why = number(value, 1, 200, &x))) return why; dr->settle_ms = x; drive1050_dynamics(dr); return NULL; }
    if (!strcmp(key, "friction")) { if ((why = number(value, 0, 1e6, &x))) return why; dr->friction = x; return NULL; }
    if (!strcmp(key, "t00_edge")) { if ((why = number(value, -1, 90, &x))) return why; dr->t00_edge = x; return NULL; }
    if (!strcmp(key, "stop")) { if ((why = number(value, 2, D1050_SLOTS - 1, &x))) return why; dr->stop = (int)x; return NULL; }
    if (!strcmp(key, "head_gain")) { if ((why = number(value, 0, 10, &x))) return why; dr->head_gain = (float)x; return NULL; }
    if (!strcmp(key, "head_noise")) { if ((why = number(value, 0, 100, &x))) return why; dr->head_noise = (float)x; return NULL; }
    return "the 1050 has no such setting";
}

static void a1050_params(block_t *b, void (*put)(void *ctx, const char *key, const char *value), void *ctx) {
    a1050_t *d = self(b);
    const drive1050_t *dr = &d->drive;
    char v[64];
    put(ctx, "rom", d->rom_path);
    snprintf(v, sizeof v, "%d", dr->drive_code + 1); put(ctx, "drive", v);
    put(ctx, "power", d->switch_on ? "on" : "off");
    snprintf(v, sizeof v, "%d", dr->fdc.variant); put(ctx, "fdc", v);
    snprintf(v, sizeof v, "%g", dr->fdc.an.vco_hz); put(ctx, "vco_hz", v);
    snprintf(v, sizeof v, "%g", dr->fdc.an.rpw_ns); put(ctx, "rpw_ns", v);
    snprintf(v, sizeof v, "%g", dr->fdc.an.loop_gain); put(ctx, "loop_gain", v);
    snprintf(v, sizeof v, "%g", dr->rpm_set); put(ctx, "rpm", v);
    snprintf(v, sizeof v, "%g", dr->spin_ms); put(ctx, "spin_ms", v);
    snprintf(v, sizeof v, "%g", dr->step_ms); put(ctx, "step_ms", v);
    snprintf(v, sizeof v, "%g", dr->settle_ms); put(ctx, "settle_ms", v);
    snprintf(v, sizeof v, "%g", dr->friction); put(ctx, "friction", v);
    snprintf(v, sizeof v, "%g", dr->t00_edge); put(ctx, "t00_edge", v);
    snprintf(v, sizeof v, "%d", dr->stop); put(ctx, "stop", v);
    snprintf(v, sizeof v, "%g", dr->head_gain); put(ctx, "head_gain", v);
    snprintf(v, sizeof v, "%g", dr->head_noise); put(ctx, "head_noise", v);
    put(ctx, "read_chain", dr->chain ? "analog" : "behavioural");
    put(ctx, "lever", dr->lever_down ? "down" : "up");
    put(ctx, "wp_tab", dr->wp_tab ? "on" : "off");
}

static block_t *a1050_create(void) {
    a1050_t *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    static const char *const names[A1050_NPORTS] = { "SIO IN", "SIO CHAIN", "J13" };
    bool ok = true;
    for (int k = 0; k < 2; k++) ok = ok && port_init_wires(&d->ports[k], &d->blk, names[k], SIO_FAMILY, SIO_PINS);
    ok = ok && port_init_wires(&d->ports[A1050_J13], &d->blk, names[A1050_J13], AC9V_FAMILY, AC9V_PINS);
    if (!ok) {
        for (int k = 0; k < A1050_NPORTS; k++) port_free(&d->ports[k]);
        free(d);
        return NULL;
    }
    d->blk.cls = &ATARI1050_BLOCK;
    d->blk.self = d;
    snprintf(d->blk.name, sizeof d->blk.name, "1050");
    d->blk.ports = d->ports;
    d->blk.nports = A1050_NPORTS;
    drive1050_init(&d->drive);
    drive1050_fit_rom(&d->drive, NULL, 0);
    d->switch_on = true;
    d->profile = -1;
    give_outputs(d);
    return &d->blk;
}

static void a1050_destroy(block_t *b) {
    a1050_t *d = self(b);
    drive1050_free(&d->drive);
    for (int k = 0; k < A1050_NPORTS; k++) port_free(&d->ports[k]);
    free(d);
}

const block_class_t ATARI1050_BLOCK = {
    .type = "atari1050", .title = "Atari 1050",
    .create = a1050_create, .destroy = a1050_destroy, .power = a1050_power,
    .step = a1050_step, .settle = a1050_settle, .plugged = a1050_plugged,
    .set = a1050_set, .params = a1050_params,
};

/* ---- the user's hands ---- */

bool atari1050_insert(block_t *b, const uint8_t *bytes, size_t len, const char *name, bool write_protect,
                      char *msg, int msglen) {
    a1050_t *d = self(b);
    atr_image_t img;
    if (!atr_parse(&img, bytes, len, msg, msglen)) return false;
    int prof = dimg_profile_for(DIMG_DRIVE_1050, &img);
    if (prof < 0) {
        snprintf(msg, (size_t)msglen, "no disk a 1050 takes has that geometry");
        atr_free(&img);
        return false;
    }
    const dimg_profile_t *p = dimg_profile(prof);
    flux_track_t surf[D1050_SLOTS];
    memset(surf, 0, sizeof surf);
    for (int t = 0; t < p->tracks && 2 * t < D1050_SLOTS; t++)
        if (!dimg_track_flux(p, &img, 0, t, &surf[2 * t])) {
            for (int i = 0; i < D1050_SLOTS; i++) flux_track_free(&surf[i]);
            snprintf(msg, (size_t)msglen, "out of memory");
            atr_free(&img);
            return false;
        }
    drive1050_insert(&d->drive, surf, p->rev_samples, write_protect || img.write_protect);
    d->profile = prof;
    d->image_xfd = img.xfd;
    atr_free(&img);
    snprintf(d->name, sizeof d->name, "%s", name && name[0] ? name : "diskette");
    msg[0] = 0;
    return true;
}

void atari1050_eject(block_t *b) {
    a1050_t *d = self(b);
    drive1050_eject(&d->drive);
    d->profile = -1;
    d->name[0] = 0;
}

static const flux_track_t *surface_of(void *ctx, int side, int track) {
    const drive1050_t *dr = ctx;
    if (side != 0 || 2 * track >= D1050_SLOTS) return NULL;
    return dr->surf[2 * track].mag ? &dr->surf[2 * track] : NULL;
}

uint8_t *atari1050_image(block_t *b, size_t *len) {
    a1050_t *d = self(b);
    if (!d->drive.disk_in) return NULL;
    int prof = dimg_detect(DIMG_DRIVE_1050, surface_of, &d->drive);
    if (prof < 0) prof = d->profile;
    if (prof < 0) return NULL;
    atr_image_t img;
    memset(&img, 0, sizeof img);
    if (dimg_extract(dimg_profile(prof), surface_of, &d->drive, &img, NULL) < 0) return NULL;
    img.write_protect = d->drive.wp_tab;
    img.xfd = false;
    size_t n = atr_save(&img, NULL, 0);
    uint8_t *out = n ? malloc(n) : NULL;
    if (out) atr_save(&img, out, n);
    atr_free(&img);
    *len = out ? n : 0;
    return out;
}

bool atari1050_set_rom(block_t *b, const uint8_t *rom, size_t len, char *msg, int msglen) {
    a1050_t *d = self(b);
    if (rom && len != 4096) {
        snprintf(msg, (size_t)msglen, "U10 takes a 4096 byte 2732 or 2332, not %zu bytes", len);
        return false;
    }
    drive1050_fit_rom(&d->drive, rom, rom ? 4096 : 0);
    msg[0] = 0;
    return true;
}

const char *atari1050_disk_name(const block_t *b) { return self(b)->drive.disk_in ? self(b)->name : NULL; }
bool     atari1050_powered(const block_t *b) { return self(b)->drive.powered; }
bool     atari1050_motor(const block_t *b) { return drive1050_motor(&self(b)->drive); }
double   atari1050_rpm(const block_t *b) { return self(b)->drive.rpm; }
int      atari1050_halftrack(const block_t *b) { return drive1050_halftrack(&self(b)->drive); }
int      atari1050_drive_number(const block_t *b) { return self(b)->drive.drive_code + 1; }
uint32_t atari1050_read_pulses(const block_t *b) { return self(b)->drive.pulses_given; }
uint8_t  atari1050_fdc_status(const block_t *b) { return self(b)->drive.fdc.status; }

void atari1050_report(const block_t *b, char *out, size_t size) {
    const drive1050_t *dr = &self(b)->drive;
    snprintf(out, size, "%s, head at half track %.2f, motor %s, %.1f RPM, %s, FDC status %02X track %u sector %u, %u read pulses, %llu clocks",
             dr->powered ? "powered" : "no power", dr->x, drive1050_motor(dr) ? "on" : "off", dr->rpm,
             dr->fin.mfm ? "MFM" : "FM", dr->fdc.status, dr->fdc.tr, dr->fdc.sr, dr->pulses_given, (unsigned long long)dr->cycles);
}
