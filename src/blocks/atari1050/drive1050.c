/* drive1050.c - the Atari 1050's board and mechanism as one closed box: see drive1050.h.
 *
 * Sources: the official schematic as read into a1050_dev/netlist_official (decode, RIOT ports,
 * reset), the Altirra Hardware Reference Manual 10.15-10.16 (port meanings, the track 0 sensor
 * "hooked up inverted", stepping), blocks/tm50 (the carriage model and its defaults, the sensors),
 * blocks/atari1050/rw1050 (the read and write chains' timing). */
#include "drive1050.h"
#include "chain1050.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846

/* ---- the carriage: the TM50-1 stepper as blocks/tm50 models it ---- */

static double first_arrival(double w2, double sigma) {
    double x = -1.0, v = 0.0, dt = 2e-6;
    for (double t = 0; t < 0.5; t += dt) {
        v += (-w2 * sin(x * PI / 2) * 2.0 / PI - 2.0 * sigma * v) * dt;
        x += v * dt;
        if (x >= 0) return t;
    }
    return 1.0;
}

void drive1050_dynamics(drive1050_t *d) {
    double sigma = 3.0 / (d->settle_ms * 1e-3), tr = d->step_ms * 1e-3;
    double lo = 1.0, hi = 1e6;
    for (int i = 0; i < 60; i++) {
        double wd = sqrt(lo * hi);
        if (first_arrival(wd * wd + sigma * sigma, sigma) > tr) lo = wd; else hi = wd;
    }
    double wd = sqrt(lo * hi);
    d->sigma = sigma;
    d->w2 = wd * wd + sigma * sigma;
}

/* Phases energized: bit k = NS0(k+1), sinking through U2/U3 while its PB line is low and the
 * drivers' strobe (N RESET through U11) lets them. */
static uint8_t phases(const drive1050_t *d) {
    if (!d->powered || d->reset_us) return 0;
    uint8_t pb = riot6532_pb_out(&d->riot);
    uint8_t ph = 0;
    for (int k = 0; k < 4; k++)
        if (!(pb & (0x20 >> k))) ph |= (uint8_t)(1u << k);
    return ph;
}

static void carriage(drive1050_t *d, double dt) {
    uint8_t ph = phases(d);
    double f = 0;
    for (int k = 0; k < 4; k++)
        if (ph & (1u << k)) f -= sin((d->x - k) * PI / 2) * 2.0 / PI;
    f *= d->w2;
    double vn = d->v + (f - 2.0 * d->sigma * d->v) * dt;
    if (d->friction > 0) {
        double df = d->friction * dt;
        if (fabs(vn) > df) vn -= copysign(df, vn); else vn = 0;
    }
    d->v = vn;
    d->x += vn * dt;
    if (d->x < 0) { d->x = 0; if (d->v < 0) d->v = 0; }
    if (d->x > d->stop) { d->x = d->stop; if (d->v > 0) d->v = 0; }
}

int drive1050_halftrack(const drive1050_t *d) { return (int)lround(d->x); }
bool drive1050_on_track(const drive1050_t *d) { return fabs(d->x - lround(d->x)) <= 0.25; }

/* The slot the head reads or writes, -1 between positions or with nothing clamped. */
static int head_slot(const drive1050_t *d) {
    if (!d->disk_in || !d->lever_down) return -1;
    int ht = drive1050_halftrack(d);
    if (!drive1050_on_track(d) || ht < 0 || ht >= D1050_SLOTS) return -1;
    return ht;
}

/* ---- set up ---- */

void drive1050_init(drive1050_t *d) {
    memset(d, 0, sizeof *d);
    d->pins = m6502_init(&d->cpu, &(m6502_desc_t){0});
    riot6532_reset(&d->riot);
    wd279x_init(&d->fdc, 2793);
    d->rpm_set = 288.0;
    d->spin_ms = 250.0;          /* [?] first-order lag; Tandon: start within 1 s (tm50_spindle.h) */
    d->step_ms = 5.0;            /* blocks/tm50's defaults */
    d->settle_ms = 15.0;
    d->t00_edge = 1.5;
    d->stop = 90;
    d->x = 40.0;                 /* wherever the carriage was left */
    d->head_gain = d->head_noise = 1.0f;
    d->busy_ns = 918.4e3;        /* rw1050_nominal_widths: K R55 C39 = 0.32 x 28.7K x 0.1 uF */
    d->rev_samples = 833280;
    d->fx_slot = -1;
    d->wslot_prev = -1;
    d->wg_end_ns = -1e18;
    flux_head_init(&d->fx, 1050);
    drive1050_dynamics(d);
}

void drive1050_free(drive1050_t *d) {
    if (d->chain) { chain1050_destroy(d->chain, NULL); d->chain = NULL; }
    for (int i = 0; i < D1050_SLOTS; i++) { flux_track_free(&d->surf[i]); flux_track_free(&d->next_surf[i]); }
}

bool drive1050_fit_rom(drive1050_t *d, const uint8_t *rom, int len) {
    if (!rom || len <= 0) { d->rom_fitted = false; memset(d->rom, 0xFF, sizeof d->rom); return true; }
    if (len != 4096) return false;
    memcpy(d->rom, rom, 4096);
    d->rom_fitted = true;
    return true;
}

void drive1050_power(drive1050_t *d, bool on) {
    if (on == d->powered) return;
    d->powered = on;
    if (on) {
        d->pins = m6502_init(&d->cpu, &(m6502_desc_t){0});
        riot6532_reset(&d->riot);
        wd279x_analog_t an = d->fdc.an;
        int variant = d->fdc.variant;
        wd279x_init(&d->fdc, variant);
        d->fdc.an = an;
        memset(d->ram, 0, sizeof d->ram);
        d->reset_us = D1050_RESET_US;
        d->cycles = 0;
        d->wd_seen = 0;
        d->fx.t = 0;
        flux_head_reset(&d->fx);
        d->fx.pq_n = 0;
        d->nwtog = 0;
        d->wg_was = false;
        d->wg_end_ns = -1e18;
        d->wslot_prev = -1;
    }
    d->sio_tx = 1;
}

/* ---- the diskette ---- */

static void drop_disk(drive1050_t *d) {
    for (int i = 0; i < D1050_SLOTS; i++) flux_track_free(&d->surf[i]);
    d->disk_in = false;
    d->fx_slot = -1;
}

static void take_next(drive1050_t *d) {
    drop_disk(d);
    if (!d->next_disk) { if (d->chain) chain1050_reload(d->chain, d); return; }
    for (int i = 0; i < D1050_SLOTS; i++) { d->surf[i] = d->next_surf[i]; d->next_surf[i].mag = NULL; d->next_surf[i].samples = 0; }
    d->rev_samples = d->next_rev;
    d->disk_in = true;
    d->wp_tab = d->next_wp;
    d->written = false;
    d->next_disk = false;
    if (d->chain) chain1050_reload(d->chain, d);
}

static void change(drive1050_t *d) {
    if (!d->powered) {                              /* no time passes: done at once */
        take_next(d);
        d->lever_down = d->disk_in;
        d->hand = 0;
        return;
    }
    d->lever_down = false;
    d->hand = d->disk_in ? 1 : 2;
    d->hand_us = D1050_HAND_US;
}

void drive1050_insert(drive1050_t *d, flux_track_t *surfaces, int rev_samples, bool wp_tab) {
    for (int i = 0; i < D1050_SLOTS; i++) { flux_track_free(&d->next_surf[i]); d->next_surf[i] = surfaces[i]; }
    d->next_rev = rev_samples;
    d->next_wp = wp_tab;
    d->next_disk = true;
    change(d);
}

void drive1050_eject(drive1050_t *d) {
    for (int i = 0; i < D1050_SLOTS; i++) flux_track_free(&d->next_surf[i]);
    d->next_disk = false;
    change(d);
}

bool drive1050_changing(const drive1050_t *d) { return d->hand != 0; }

/* One clock of the hand. */
static void hand(drive1050_t *d) {
    if (!d->hand || --d->hand_us) return;
    d->hand_us = D1050_HAND_US;
    if (d->hand == 1) { drop_disk(d); if (d->chain) chain1050_reload(d->chain, d); d->hand = 2; }
    else if (d->hand == 2) {
        if (d->next_disk) { take_next(d); d->hand = 3; }
        else d->hand = 0;
    } else { d->lever_down = true; d->hand = 0; }
}

/* The write protect sensor is dark: a tab on the notch, or a diskette sliding over it. */
static bool wp_dark(const drive1050_t *d) {
    if (d->chain) return d->hand == 1 || d->hand == 3 || !chain1050_wp_lit(d->chain);
    return d->hand == 1 || d->hand == 3 || (d->disk_in && d->wp_tab);
}

/* ---- the bus ---- */

static uint8_t pa_pins(const drive1050_t *d) {
    static const uint8_t ids[4] = { 0x03, 0x01, 0x00, 0x02 };   /* S2: D1..D4 on PA0/PA1 */
    uint8_t ext = (uint8_t)(0xFC | ids[d->drive_code & 3]);
    if (riot6532_irq(&d->riot)) ext &= (uint8_t)~0x40;          /* /IRQ and PA6 share the IP net */
    if (!d->fdc.drq) ext &= (uint8_t)~0x80;                     /* PA7 = DRQ */
    return (uint8_t)(riot6532_pa_out(&d->riot) & ext);
}

static uint8_t pb_pins(const drive1050_t *d, int cmd, int data_out, int ready) {
    uint8_t ext = 0xFF;
    if (ready) ext &= (uint8_t)~0x02;                           /* PB1 N VCC RDY */
    if (data_out) ext &= (uint8_t)~0x40;                        /* PB6 = SIO pin 5 inverted */
    if (cmd) ext &= (uint8_t)~0x80;                             /* PB7 = 1 while COMMAND is low */
    return (uint8_t)(riot6532_pb_out(&d->riot) & ext);
}

static void bus(drive1050_t *d, uint8_t pa, uint8_t pb) {
    uint16_t a = M6502_GET_ADDR(d->pins) & 0x1FFF;
    bool rd = (d->pins & M6502_RW) != 0;
    uint8_t v = rd ? d->bus : M6502_GET_DATA(d->pins);
    if (a & 0x1000) {                                           /* U10 */
        if (rd && d->rom_fitted) v = d->rom[a & 0x0FFF];
    } else if (a & 0x0400) {                                    /* U13 */
        if (rd) { v = wd279x_peek(&d->fdc, &d->fin, a & 3); wd279x_read(&d->fdc, a & 3); }
        else wd279x_write(&d->fdc, a & 3, v);
    } else if (a & 0x0080) {                                    /* U7 */
        bool rs = (a & 0x0200) != 0;
        if (rd) v = riot6532_read(&d->riot, rs, (uint8_t)a, pa, pb);
        else riot6532_write(&d->riot, rs, (uint8_t)a, v);
    } else if (!(a & 0x0200)) {                                 /* U8 */
        if (rd) v = d->ram[a & 0x7F];
        else d->ram[a & 0x7F] = v;
    }
    d->bus = v;
    if (rd) M6502_SET_DATA(d->pins, v);
}

/* ---- the disk under the head ---- */

static void spindle(drive1050_t *d) {
    bool on = d->powered && !d->reset_us && drive1050_motor(d);
    double target = on ? d->rpm_set : 0.0;
    double k = 1.024 / d->spin_ms;                  /* called every 1024 clocks */
    d->rpm += (target - d->rpm) * (k < 1 ? k : 1);
    if (d->rpm < 0.01 && !on) d->rpm = 0;
}

static double turning(const drive1050_t *d) {
    return d->disk_in && d->lever_down ? d->rpm : 0.0;
}

/* Magnetizes the slot over the clock just run, reversing at each head current reversal. */
static void write_back(drive1050_t *d, double adv, double t0_ns) {
    int slot = d->wslot_prev;
    if (slot < 0 || adv <= 0) return;
    flux_track_t *t = &d->surf[slot];
    if (!t->mag && !flux_track_alloc(t, d->rev_samples)) return;
    int n = t->samples;
    double p0 = d->wpos_prev;
    int i0 = (int)floor(p0) + 1, i1 = (int)floor(p0 + adv);
    int k = 0;
    bool pol = d->wpol;
    /* wpol is the direction after all reversals; start from the one before them */
    if (d->nwtog & 1) pol = !pol;
    for (int i = i0; i <= i1; i++) {
        double ts = t0_ns + (i - p0) / adv * 1000.0;
        while (k < d->nwtog && d->wtog[k] <= ts) { pol = !pol; k++; }
        flux_set(t, ((i % n) + n) % n, pol);
    }
    d->written = true;
}

void drive1050_clock(drive1050_t *d, int cmd, int data_out, int ready) {
    if (!d->powered) return;
    double t_ns = (double)d->cycles * 1000.0;
    d->cycles++;
    if (d->reset_us) d->reset_us--;
    bool rst = d->reset_us != 0;

    hand(d);
    if (!d->chain && ++d->mech_div >= D1050_MECH_US) { d->mech_div = 0; carriage(d, D1050_MECH_US * 1e-6); }
    if ((d->cycles & 1023) == 0) spindle(d);

    /* the clock just run: what the write chain put on the surface */
    double rpm = turning(d);
    double adv = rpm / 288.0 * 4.0 * ((double)d->rev_samples / 833280.0);
    if (d->chain) {                 /* the head side part by part */
        double raw[32];
        int n = chain1050_clock(d->chain, t_ns, phases(d), d->fdc.wg, d->wtog, d->nwtog, rst, d->rpm,
                                d->lever_down, raw, 32);
        d->nwtog = 0;
        d->x = chain1050_head(d->chain);
        for (int i = 0; i < n; i++)
            if (!rst) { wd279x_raw_read(&d->fdc, raw[i] < t_ns - 500.0 ? t_ns - 500.0 : raw[i]); d->pulses_given++; }
        d->disk_pos += adv;
        if (d->disk_pos >= d->rev_samples) d->disk_pos -= d->rev_samples;
        goto fdc;
    }
    if (d->wg_was) write_back(d, adv, t_ns - 1000.0);
    d->nwtog = 0;

    /* this clock: the head reads ahead to its end, so every pulse comes no earlier than the
     * FDC's last CLK edge */
    int slot = head_slot(d);
    bool busy = d->fdc.wg || t_ns < d->wg_end_ns + d->busy_ns;
    if (slot != d->fx_slot) { flux_head_reset(&d->fx); d->fx_slot = slot; }
    d->fx.gain = d->head_gain;
    d->fx.noise = d->head_noise;
    d->fx.pos = d->disk_pos;
    if (fabs(d->fx.t - t_ns * 1e-3) > 0.5) {  /* its clock is the drive's (it stood while the chain ran) */
        flux_head_reset(&d->fx);
        d->fx.pq_n = 0;
        d->fx.t = t_ns * 1e-3;
    }
    const flux_track_t *surf = slot >= 0 && d->surf[slot].mag && !busy ? &d->surf[slot] : NULL;
    flux_head_read(&d->fx, surf, 1.0, adv, slot >= 0 ? slot / 78.0 : 0, rpm / 288.0);
    while (d->fx.pq_n) {
        double tp = d->fx.pq[d->fx.pq_head];
        if (tp > d->fx.t) break;
        flux_head_pulse(&d->fx);
        if (!rst) { wd279x_raw_read(&d->fdc, tp * 1000.0); d->pulses_given++; }
    }
    d->wpos_prev = d->disk_pos;
    d->wslot_prev = slot;
    d->disk_pos += adv;
    if (d->disk_pos >= d->rev_samples) d->disk_pos -= d->rev_samples;

fdc:
    /* the FDC's inputs */
    uint8_t pa = pa_pins(d), pb = pb_pins(d, cmd, data_out, ready);
    uint8_t pao = riot6532_pa_out(&d->riot);
    wd279x_in_t *in = &d->fin;
    in->mr = rst;
    in->ip = !(pa & 0x40);
    in->tr00 = d->chain ? chain1050_t00_lit(d->chain) : d->x >= d->t00_edge;   /* lit: not on track 0 or 0.5 */
    in->wprt = wp_dark(d);
    in->ready = d->lever_down;
    in->hlt = true;                                 /* R46 */
    in->mfm = !(pao & 0x20);
    in->enp = (pao & 0x10) != 0;
    in->eight = false;                              /* 5/8 to ground */
    in->enmf = false;                               /* R46 */
    in->test = false;

    bool wg_before = d->fdc.wg;
    wd279x_clk(&d->fdc, in, true, t_ns);
    if (rst) {
        d->pins |= M6502_RES;
    } else {
        d->pins = m6502_tick(&d->cpu, d->pins);
        bus(d, pa, pb);
    }
    wd279x_clk(&d->fdc, in, false, t_ns + 500.0);
    riot6532_tick(&d->riot, pa_pins(d));
    if (rst) riot6532_reset(&d->riot);

    /* the write chain: each WD pulse toggles U18B */
    while (d->wd_seen != d->fdc.wd_pulses) {
        d->wd_seen++;
        d->wpol = !d->wpol;
        if (d->nwtog < 8) d->wtog[d->nwtog++] = d->fdc.wd_pulse_ns;
    }
    d->wg_was = wg_before || d->fdc.wg;
    if (wg_before && !d->fdc.wg) d->wg_end_ns = t_ns + 500.0;

    d->sio_tx = rst ? 1 : (uint8_t)(riot6532_pb_out(&d->riot) & 1);
}

bool drive1050_motor(const drive1050_t *d) {
    return d->powered && !d->reset_us && !(riot6532_pa_out(&d->riot) & 0x08);
}

bool drive1050_set_chain(drive1050_t *d, bool analog) {
    if (analog == (d->chain != NULL)) return true;
    if (analog) {
        d->chain = chain1050_create(d);
        return d->chain != NULL;
    }
    chain1050_destroy(d->chain, d);
    d->chain = NULL;
    d->fx_slot = -1;
    return true;
}

bool drive1050_in_reset(const drive1050_t *d) { return d->reset_us != 0; }
