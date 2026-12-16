/* floppy525_test.c - the 5.25 inch drive mechanism driven at its connectors.
 *
 * A stand-in controller block holds a "floppy-34" header and a "floppy-power-4" supply plug, as
 * a controller board would: open collector drivers on the drive's inputs, pull-ups on the
 * drive's outputs. Every check reads only what arrives on the controller's pins, apart from the
 * inspection calls that look at the disk's surface and the spindle. Figures checked against:
 * TEAC FD-55BV specification [T] and Shugart SA455 reference manual [S] (floppy525.c). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "blocks/floppy525/floppy525.h"
#include "graph/state.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

#define TICK 125000ull
#define US   1000000ull
#define MS   1000000000ull

/* ---- the stand-in controller ---- */
#define MAX_RD 200000
typedef struct {
    block_t b;
    port_t  p[2];               /* the 34 pin header and the supply plug */
    bool    v5, v12, gnd;
    bool    ds[4], motor, dir_in, step, wg, side1;
    /* write data generator: a 0.5 us low pulse after each interval of pat (us) */
    const int *pat;
    int     npat, pat_i, wd_wait, wd_low, n_wd;
    /* what arrived */
    bool    idx_low, rd_low;
    ps_t    idx_t[64], idx_w[64];
    int     n_idx;
    ps_t    rd_t[MAX_RD];
    int     n_rd;
    bool    driven_out;         /* the drive pulled one of its output lines low */
} host_t;

/* An output of the drive as the controller reads it, through its own pull-up. */
static bool host_low(const host_t *h, int pin) { return !DRV_LEVEL(drive_join(h->p[0].in[pin], DRV_PULLUP)); }

static ps_t host_step(block_t *b) {
    host_t *h = b->self;
    ps_t now = b->now;
    /* inputs: what the drive put on its outputs */
    bool idx = host_low(h, F34_INDEX), rd = host_low(h, F34_RDATA);
    if (idx && !h->idx_low && h->n_idx < 64) h->idx_t[h->n_idx++] = now;
    if (!idx && h->idx_low && h->n_idx) h->idx_w[h->n_idx - 1] = now - h->idx_t[h->n_idx - 1];
    if (rd && !h->rd_low && h->n_rd < MAX_RD) h->rd_t[h->n_rd++] = now;
    h->idx_low = idx;
    h->rd_low = rd;
    static const int outs[] = { F34_INDEX, F34_TRK00, F34_WPT, F34_RDATA, F34_READY };
    for (int i = 0; i < 5; i++)
        if (DRV_STRENGTH(h->p[0].in[outs[i]]) > S_Z) h->driven_out = true;
    /* outputs: open collector drivers, and the pull-ups on the drive's outputs */
    drive_t *o = h->p[0].out;
    for (int pin = 1; pin <= FLOPPY34_PINS; pin++) o[pin] = DRV_Z;
    for (int i = 0; i < 5; i++) o[outs[i]] = DRV_PULLUP;
    for (int n = 0; n < 4; n++) if (h->ds[n]) o[f34_ds_pin(n)] = DRV_LO;
    if (h->motor) o[F34_MOTOR_ON] = DRV_LO;
    if (h->dir_in) o[F34_DIR] = DRV_LO;
    if (h->step) o[F34_STEP] = DRV_LO;
    if (h->wg) o[F34_WGATE] = DRV_LO;
    if (h->side1) o[F34_SIDE1] = DRV_LO;
    if (h->gnd) for (int pin = 1; pin <= FLOPPY34_PINS; pin += 2) o[pin] = DRIVE(S_SUPPLY, 0);
    if (h->pat) {
        if (h->wd_low) { o[F34_WDATA] = DRV_LO; h->wd_low--; }
        if (--h->wd_wait <= 0) {
            h->wd_low = 4;
            h->n_wd++;
            h->wd_wait = h->pat[h->pat_i++ % h->npat] * 8;
        }
    }
    drive_t *p = h->p[1].out;
    p[FPWR_GND_12] = p[FPWR_GND_5] = h->gnd ? DRIVE(S_SUPPLY, 0) : DRV_Z;
    p[FPWR_5V] = h->v5 ? DRIVE(S_SUPPLY, 1) : DRV_Z;
    p[FPWR_12V] = h->v12 ? DRIVE(S_SUPPLY, 1) : DRV_Z;
    return now + TICK;
}
static const block_class_t HOST = { .type = "test-fdc", .title = "Controller", .step = host_step };

static graph_t g;
static host_t *host;
static block_t *fdd;

static void bench(const char *const *params, int nparams, bool power_cable) {
    static host_t h;
    if (host) { graph_unlink(&g, &h.p[0]); graph_unlink(&g, &h.p[1]); port_free(&h.p[0]); port_free(&h.p[1]); }
    graph_init(&g);
    memset(&h, 0, sizeof h);
    h.b.cls = &HOST; h.b.self = &h; h.b.ports = h.p; h.b.nports = 2;
    port_init_wires(&h.p[0], &h.b, "JP4", FLOPPY34_FAMILY, FLOPPY34_PINS);
    port_init_wires(&h.p[1], &h.b, "POWER", FLOPPY_POWER_FAMILY, FPWR_PINS);
    host = &h;
    host->v5 = host->v12 = host->gnd = true;
    if (fdd) FLOPPY525_BLOCK.destroy(fdd);
    fdd = floppy525_create();
    for (int i = 0; i < nparams; i += 2) {
        const char *why = block_set(fdd, params[i], params[i + 1]);
        CHECK(!why, "parameter %s=%s refused: %s", params[i], params[i + 1], why ? why : "");
    }
    graph_add(&g, &h.b);
    graph_add(&g, fdd);
    graph_link(&g, &h.p[0], block_port(fdd, "J1"));
    if (power_cable) graph_link(&g, &h.p[1], block_port(fdd, "J2"));
}
#define SIG (host->p[0])
#define PWR (host->p[1])

static void run_us(double us) { graph_run(&g, g.now + (ps_t)(us * 1e6)); }
static void run_ms(double ms) { graph_run(&g, g.now + (ps_t)(ms * 1e9)); }
static bool seen_low(int pin) { return host_low(host, pin); }

/* One STEP pulse as a WD1772 gives it in MFM: DIR set, 4 us low, then the step rate. */
static void step(bool in, double rate_ms) {
    host->dir_in = in;
    run_us(24);
    host->step = true;
    run_us(4);
    host->step = false;
    run_ms(rate_ms);
}

/* Motor on, drive 0 selected, wait for READY (pin 34 strapped). */
static double spin_to_ready(void) {
    host->motor = true;
    host->ds[0] = true;
    ps_t t0 = g.now;
    for (int i = 0; i < 2000 && !seen_low(F34_READY); i++) run_ms(1);
    return (double)(g.now - t0) / MS;
}

/* ------------------------------------------------------------------------ */

static void test_unpowered(void) {
    bench(NULL, 0, false);
    floppy525_insert_blank(fdd, true);
    host->gnd = false;
    host->ds[0] = host->motor = true;
    run_ms(5);
    bool any = false;
    for (int pin = 1; pin <= FLOPPY34_PINS; pin++) any |= DRV_STRENGTH(SIG.in[pin]) != S_Z;
    CHECK(!any, "with no power cable the drive drives no pin of J1");
    CHECK(floppy525_speed(fdd) == 0.0, "with no power the spindle stays still");
    char why[120];
    CHECK(graph_audit(&g, why, sizeof why) == 0, "the bench audits clean (%s)", why);
    CHECK(link_refusal(&PWR, block_port(fdd, "J1")) != NULL, "a power plug does not go into the signal connector");
    CHECK(link_refusal(&SIG, block_port(fdd, "J2")) != NULL, "a ribbon does not go onto the power connector");
}

static void test_unselected_drives_nothing(void) {
    static const char *const p[] = { "pin34", "ready" };
    bench(p, 2, true);
    floppy525_insert_blank(fdd, true);          /* protected: WRITE PROTECT would be low if selected */
    host->motor = true;                         /* MOTOR ON is not multiplexed: it turns anyway */
    host->driven_out = false;
    run_ms(1200);
    CHECK(floppy525_speed(fdd) > 0.999, "MOTOR ON alone spins the unselected drive");
    CHECK(floppy525_ready(fdd), "the unselected drive becomes ready inside");
    CHECK(!host->driven_out && host->n_idx == 0,
          "unselected, the drive drives none of INDEX, TRACK 00, WRITE PROTECT, READ DATA, READY");
    host->ds[0] = true;
    run_ms(450);
    CHECK(seen_low(F34_TRK00) && seen_low(F34_WPT) && seen_low(F34_READY), "selected, TRACK 00, WRITE PROTECT and READY answer");
    CHECK(host->n_idx >= 2, "selected, the index pulses arrive (%d)", host->n_idx);
    CHECK(floppy525_led(fdd), "the indicator lights with DRIVE SELECT");
    host->ds[0] = false;
    run_us(10);
    host->driven_out = false;
    run_ms(300);
    CHECK(!host->driven_out, "deselected again, every output is released");
    CHECK(SIG.in[F34_DS0] == DRV_PULLUP && SIG.in[F34_STEP] == DRV_PULLUP,
          "the strapped DRIVE SELECT and the network's inputs are terminated to +5 V");
    CHECK(SIG.in[F34_DS1] == DRV_Z, "the other DRIVE SELECT lines are not terminated");
}

static void test_spinup_and_index(void) {
    static const char *const p[] = { "pin34", "ready" };
    bench(p, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(1);
    host->motor = true;
    run_ms(150);
    CHECK(fabs(floppy525_speed(fdd) - 0.5) < 0.01, "150 ms after MOTOR ON the spindle is at half speed (%.3f)", floppy525_speed(fdd));
    CHECK(!seen_low(F34_READY), "not ready at half speed");
    run_ms(150);
    CHECK(floppy525_speed(fdd) > 0.999, "300 ms after MOTOR ON the spindle is at 300 RPM ([S] typical start time)");
    ps_t t0 = g.now - 300 * MS;
    double ready_ms = -1;
    for (int i = 0; i < 800; i++) { if (seen_low(F34_READY)) { ready_ms = (double)(g.now - t0) / MS; break; } run_ms(1); }
    printf("  READY %.0f ms after MOTOR ON\n", ready_ms);
    CHECK(ready_ms > 300 && ready_ms <= 800, "READY within 800 ms of MOTOR ON ([T] p. 120): %.0f ms", ready_ms);
    host->n_idx = 0;
    run_ms(1010);
    CHECK(host->n_idx == 5 || host->n_idx == 6, "5 index pulses a second (%d)", host->n_idx);
    bool period_ok = true, width_ok = true;
    for (int i = 1; i < host->n_idx; i++) {
        double per = (double)(host->idx_t[i] - host->idx_t[i - 1]) / MS;
        if (fabs(per - 200.0) > 0.001) { period_ok = false; printf("  index period %.4f ms\n", per); }
    }
    for (int i = 0; i + 1 < host->n_idx; i++) {
        double w = (double)host->idx_w[i] / MS;
        if (fabs(w - 3.75) > 0.001) { width_ok = false; printf("  index width %.4f ms\n", w); }
    }
    CHECK(period_ok, "index period 200 ms at 300 RPM");
    CHECK(width_ok, "index pulse 3.75 ms wide, inside [T]'s 2-5.5 ms");

    /* MOTOR ON false: ready goes at once, the disk coasts down */
    host->motor = false;
    run_us(1);
    run_us(300);
    CHECK(!seen_low(F34_READY), "READY drops within 0.3 ms of MOTOR ON going false ([T] p. 121)");
    host->n_idx = 0;
    run_ms(100);
    CHECK(host->n_idx == 0, "no index pulses while not ready");

    /* a slow unit: rpm 288 */
    static const char *const q[] = { "pin34", "ready", "rpm", "288" };
    bench(q, 4, true);
    floppy525_insert_blank(fdd, false);
    spin_to_ready();
    host->n_idx = 0;
    run_ms(650);
    double per = host->n_idx >= 2 ? (double)(host->idx_t[1] - host->idx_t[0]) / MS : 0;
    CHECK(fabs(per - 200.0 * 300.0 / 288.0) < 0.001, "at 288 RPM the index period is 208.33 ms (%.3f)", per);
}

static void test_ready_needs_disk_door_hole(void) {
    static const char *const p[] = { "pin34", "ready" };
    bench(p, 2, true);
    double t = spin_to_ready();
    CHECK(t >= 2000 && host->n_idx == 0, "no disk: never ready, no index");
    floppy525_insert_blank(fdd, false);
    block_set(fdd, "door", "open");
    run_ms(1000);
    CHECK(!seen_low(F34_READY) && host->n_idx == 0, "door open: the disk is not clamped, never ready");
    block_set(fdd, "door", "closed");
    floppy525_set_index_hole(fdd, false);
    run_ms(1000);
    CHECK(!seen_low(F34_READY) && host->n_idx == 0, "a turned-over disk with no index hole in view: never ready");
    floppy525_set_index_hole(fdd, true);
    run_ms(500);
    CHECK(seen_low(F34_READY), "with the hole in view it becomes ready");
}

static void test_stepper(void) {
    bench(NULL, 0, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(1);
    CHECK(seen_low(F34_TRK00), "at power on the head is at track 0: TRACK 00 low");
    step(false, 6);
    CHECK(floppy525_cylinder(fdd) == 0 && seen_low(F34_TRK00), "a step out at track 0 is ignored ([T] p. 116 (4)(c))");
    /* the trailing edge moves the head */
    host->dir_in = true;
    run_ms(25);                         /* a direction change: 21 ms before the step */
    host->step = true;
    run_ms(1);
    CHECK(seen_low(F34_TRK00) && floppy525_cylinder(fdd) == 0, "while STEP is held low the head does not move");
    host->step = false;
    run_ms(5.7);
    CHECK(floppy525_cylinder(fdd) == 0, "5.7 ms after the trailing edge the carriage is still on its way");
    run_ms(0.2);
    CHECK(floppy525_cylinder(fdd) == 1 && !seen_low(F34_TRK00), "5.8 ms after the trailing edge it is on track 1, TRACK 00 high");
    run_ms(6);
    for (int i = 0; i < 9; i++) step(true, 6);
    CHECK(floppy525_cylinder(fdd) == 10, "DIRECTION low steps in: track 10 (%d)", floppy525_cylinder(fdd));
    run_ms(25);
    for (int i = 0; i < 10; i++) step(false, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 0 && seen_low(F34_TRK00), "DIRECTION high steps out: back on track 0");
    CHECK(floppy525_step_violations(fdd) == 0, "all of it at the data sheet's rates: no timing violations");
    /* a step from the other side of a 74LS38 that is not selected */
    host->ds[0] = false;
    step(true, 6);
    CHECK(floppy525_cylinder(fdd) == 0, "steps to an unselected drive are ignored");
    host->ds[0] = true;
    run_ms(25);
    /* too fast: counted, the carriage follows late */
    for (int i = 0; i < 4; i++) step(true, 3);
    CHECK(floppy525_step_violations(fdd) == 3, "3 ms steps break the 6 ms limit ([T] figure 104): %u counted",
          floppy525_step_violations(fdd));
    run_ms(30);
    CHECK(floppy525_cylinder(fdd) == 4, "the carriage arrives late, on track 4");
    /* the inner stop */
    for (int i = 0; i < 50; i++) step(true, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 41, "the inner stop holds it at cylinder 41 (%d)", floppy525_cylinder(fdd));
    /* no +12 V: the stepper has no drive */
    run_ms(25);
    host->v12 = false;
    step(false, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 41, "with no +12 V the head does not move");
}

/* MFM-like intervals, us */
static const int PAT[] = { 4, 6, 8, 4, 4, 6, 4, 8, 6, 4, 6, 6, 8, 4, 6 };
#define NPAT ((int)(sizeof PAT / sizeof PAT[0]))

/* The read pulses between from and to match PAT, in some rotation, within 0.5 us. */
static int match_pattern(ps_t from, ps_t to, int *intervals) {
    double d[MAX_RD];
    int n = 0;
    for (int i = 1; i < host->n_rd; i++)
        if (host->rd_t[i - 1] >= from && host->rd_t[i] <= to) d[n++] = (double)(host->rd_t[i] - host->rd_t[i - 1]) / US;
    *intervals = n;
    int best = n;
    for (int k = 0; k < NPAT; k++) {
        int bad = 0;
        for (int i = 3; i < n - 3; i++) if (fabs(d[i] - PAT[(k + i) % NPAT]) > 0.5) bad++;
        if (bad < best) best = bad;
    }
    return best;
}

static int surface_reversals(int side, int track) {
    const flux_track_t *t = floppy525_surface(fdd, side, track);
    if (!t) return 0;
    int n = 0;
    for (int i = 1; i < t->samples; i++) n += flux_get(t, i) != flux_get(t, i - 1);
    return n;
}

static void write_burst(double ms) {
    host->pat = PAT; host->npat = NPAT; host->pat_i = 0; host->wd_wait = 8; host->n_wd = 0;
    host->wg = true;
    run_ms(ms);
    host->wg = false;
    host->pat = NULL;
    run_ms(1);
}

static void wait_index(void) {
    int n = host->n_idx;
    while (host->n_idx == n) run_us(100);
}

static void test_write_read_sides(void) {
    static const char *const p[] = { "pin34", "ready" };
    bench(p, 2, true);
    floppy525_insert_blank(fdd, false);
    spin_to_ready();
    step(true, 6); step(true, 25);
    CHECK(floppy525_cylinder(fdd) == 2, "on track 2");
    wait_index();
    run_ms(1);
    write_burst(20);
    int wrote = host->n_wd;
    CHECK(floppy525_written(fdd), "the write went onto the disk");
    int rev = surface_reversals(0, 2);
    CHECK(abs(rev - wrote) <= 2, "side 0 track 2 holds a reversal for each WRITE DATA pulse (%d for %d)", rev, wrote);
    CHECK(floppy525_surface(fdd, 1, 2) == NULL && floppy525_surface(fdd, 0, 3) == NULL && floppy525_surface(fdd, 0, 1) == NULL,
          "nothing reached side 1 or the tracks beside it");
    /* read it back on the next revolution */
    wait_index();
    host->n_rd = 0;
    ps_t t0 = g.now;
    run_ms(30);
    int n, bad = match_pattern(t0, g.now, &n);
    printf("  wrote %d pulses, %d reversals on the surface, read back %d intervals, %d off pattern\n", wrote, rev, n, bad);
    CHECK(n > wrote - 5 && n < wrote + 5, "read back: %d pulses for %d written", n, wrote);
    CHECK(bad == 0, "read back: the intervals are the written ones (%d of %d wrong)", bad, n);
    CHECK((double)(host->rd_t[0] - t0) / MS > 0.9 && (double)(host->rd_t[0] - t0) / MS < 1.2,
          "the burst comes back where it was written, 1 ms after the index");
    /* side 1 (SIDE ONE SELECT low): silence */
    host->side1 = true;
    run_ms(1);
    CHECK(floppy525_head(fdd) == 1, "SIDE ONE SELECT low selects head 1");
    host->n_rd = 0;
    run_ms(210);
    CHECK(host->n_rd == 0, "head 1 over the same cylinder reads nothing (%d pulses)", host->n_rd);
    /* write on side 1 now, and side 0 keeps its own */
    write_burst(5);
    CHECK(surface_reversals(1, 2) > 0 && abs(surface_reversals(0, 2) - rev) == 0, "a write with head 1 lands on side 1 only");
    host->side1 = false;
    run_ms(1);
    CHECK(floppy525_head(fdd) == 0, "SIDE ONE SELECT high: head 0 again");
}

static void test_write_protect(void) {
    bench(NULL, 0, true);
    floppy525_insert_blank(fdd, true);
    host->motor = true;
    host->ds[0] = true;
    run_ms(900);
    CHECK(seen_low(F34_WPT), "a disk with its notch covered: WRITE PROTECT low");
    write_burst(10);
    CHECK(!floppy525_written(fdd) && floppy525_surface(fdd, 0, 0) == NULL, "write protected: nothing is written");
    floppy525_set_write_protect_tab(fdd, false);
    run_ms(1);
    CHECK(!seen_low(F34_WPT), "tab off: WRITE PROTECT high");
    /* while writing, STEP is ignored */
    host->pat = PAT; host->npat = NPAT; host->pat_i = 0; host->wd_wait = 8;
    host->wg = true;
    step(true, 6);
    host->wg = false; host->pat = NULL;
    run_ms(10);
    CHECK(floppy525_written(fdd) && floppy525_surface(fdd, 0, 0) != NULL, "tab off: the write lands");
    CHECK(floppy525_cylinder(fdd) == 0, "a step during a write is ignored ([T] p. 116 (4)(c))");
}

static void test_drive_select_strap(void) {
    static const char *const p[] = { "ds", "2" };
    bench(p, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(2);
    CHECK(!seen_low(F34_TRK00) && !floppy525_led(fdd), "strapped DS2: DRIVE SELECT 0 does not select it");
    CHECK(SIG.in[F34_DS2] == DRV_PULLUP && SIG.in[F34_DS0] == DRV_Z, "the terminator follows the strap to pin 14");
    host->ds[0] = false;
    host->ds[2] = true;
    run_ms(2);
    CHECK(seen_low(F34_TRK00) && floppy525_led(fdd), "DRIVE SELECT 2 (pin 14) selects it");
    host->ds[2] = false;
    host->ds[3] = true;
    run_ms(2);
    CHECK(!seen_low(F34_TRK00), "DRIVE SELECT 3 (pin 6) does not");
}

static void test_motor_strap(void) {
    bench(NULL, 0, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(500);
    CHECK(floppy525_speed(fdd) == 0.0, "ML strap off: DRIVE SELECT alone does not start the spindle");
    static const char *const p[] = { "ml", "on" };
    bench(p, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(500);
    CHECK(floppy525_speed(fdd) > 0.999, "ML strap on: the spindle runs while the drive is selected ([T] 1-12-2)");
    host->ds[0] = false;
    run_ms(100);
    CHECK(floppy525_speed(fdd) < 0.85, "deselected, it coasts down (%.2f)", floppy525_speed(fdd));
}

static void test_no_12v(void) {
    bench(NULL, 0, true);
    floppy525_insert_blank(fdd, true);
    host->v12 = false;
    host->ds[0] = host->motor = true;
    run_ms(600);
    CHECK(seen_low(F34_WPT) && seen_low(F34_TRK00), "no +12 V: the logic still answers");
    CHECK(floppy525_speed(fdd) == 0.0 && host->n_idx == 0, "no +12 V: the spindle does not turn, no index");
}

static void test_loaded_surface(void) {
    bench(NULL, 0, true);
    floppy525_insert_blank(fdd, false);
    /* 50,000 cells of 4 us (one revolution): a 1 in every third cell from cell 100 */
    static uint8_t bits[50000 / 8];
    memset(bits, 0, sizeof bits);
    int ones = 0;
    for (int i = 100; i < 50000; i += 3) { bits[i >> 3] |= (uint8_t)(0x80 >> (i & 7)); ones++; }
    CHECK(floppy525_load_track(fdd, 1, 0, bits, 50000), "a track of cells loads");
    host->side1 = true;
    host->ds[0] = host->motor = true;
    run_ms(900);
    wait_index();
    ps_t t0 = host->idx_t[host->n_idx - 1];
    host->n_rd = 0;
    run_ms(200);
    CHECK(abs(host->n_rd - ones) <= 2, "one read pulse a reversal: %d for %d", host->n_rd, ones);
    double first = (double)(host->rd_t[0] - t0) / US;
    /* cell 100 starts 400 us past the hole; the read chain answers 24 us later (flux.h) */
    printf("  loaded track: %d pulses for %d ones, first %.3f us after the index\n", host->n_rd, ones, first);
    CHECK(fabs(first - 424.0) < 1.0, "sample 0 sits at the index: the first pulse %.2f us after it", first);
}

static void test_save_load(void) {
    bench(NULL, 0, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = host->motor = true;
    run_ms(900);
    step(true, 6); step(true, 6); step(true, 25);
    write_burst(5);
    state_out_t o;
    memset(&o, 0, sizeof o);
    FLOPPY525_BLOCK.save(fdd, &o);
    CHECK(!o.failed, "the drive saves");
    block_t *copy = floppy525_create();
    state_in_t in;
    memset(&in, 0, sizeof in);
    in.buf = o.buf; in.len = o.len;
    const char *why = FLOPPY525_BLOCK.load(copy, &in);
    CHECK(!why && state_ok(&in), "and loads (%s)", why ? why : in.why);
    const flux_track_t *a = floppy525_surface(fdd, 0, 3), *b = floppy525_surface(copy, 0, 3);
    CHECK(a && b && !memcmp(a->mag, b->mag, ((size_t)a->samples + 7) / 8), "the written surface comes back");
    CHECK(floppy525_cylinder(copy) == 3 && floppy525_speed(copy) > 0.999, "with the head and the spindle where they were");
    FLOPPY525_BLOCK.destroy(copy);
    state_out_free(&o);
}

/* Faults a repair meets: the track 00 sensor stuck or misplaced, sticky or seized rails, a dirty head. */
static void test_track0_faults(void) {
    static const char *const on[] = { "t00_fault", "stuck-on" };
    bench(on, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(25);
    for (int i = 0; i < 5; i++) step(true, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 5 && seen_low(F34_TRK00), "sensor stuck on: TRACK 00 low on track 5");
    run_ms(25);
    step(false, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 5, "sensor stuck on: the step-out inhibit holds the head on track 5 (%d)",
          floppy525_cylinder(fdd));

    static const char *const off[] = { "t00_fault", "stuck-off" };
    bench(off, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(1);
    CHECK(!seen_low(F34_TRK00) && floppy525_cylinder(fdd) == 0, "sensor stuck off: TRACK 00 high on track 0");
    run_ms(25);
    for (int i = 0; i < 3; i++) step(false, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 0 && !seen_low(F34_TRK00), "sensor stuck off: a restore runs on into the stop, never finds track 0");

    static const char *const early[] = { "t00_cyl", "1" };
    bench(early, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(25);
    for (int i = 0; i < 6; i++) step(true, 6);
    run_ms(25);
    int restore = 0;
    for (; restore < 50 && !seen_low(F34_TRK00); restore++) step(false, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 1 && seen_low(F34_TRK00), "sensor at cylinder 1: a restore stops on track 1 (%d, %d steps)",
          floppy525_cylinder(fdd), restore);
    step(false, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 1, "sensor at cylinder 1: the step-out inhibit keeps the head off track 0");

    static const char *const never[] = { "t00_cyl", "-1" };
    bench(never, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(1);
    CHECK(!seen_low(F34_TRK00), "sensor never reached: no TRACK 00 on track 0");
    run_ms(25);
    for (int i = 0; i < 3; i++) step(false, 6);
    run_ms(10);
    CHECK(floppy525_cylinder(fdd) == 0 && !seen_low(F34_TRK00), "sensor never reached: the carriage sits on the stop, still no TRACK 00");

    static const char *const bad[] = { "t00_fault", "wobbly" };
    CHECK(block_set(fdd, bad[0], bad[1]) != NULL, "t00_fault refuses an unknown value");
    CHECK(block_set(fdd, "t00_cyl", "4") != NULL, "t00_cyl refuses 4");
}

static void test_rail_faults(void) {
    static const char *const drag[] = { "rails_drag", "3" };
    bench(drag, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(25);
    host->dir_in = true;
    run_ms(25);
    host->step = true; run_us(4); host->step = false;
    run_ms(6);
    CHECK(floppy525_cylinder(fdd) == 0, "sticky rails (x3): 6 ms after the step the carriage is still on its way");
    run_ms(11);
    CHECK(floppy525_cylinder(fdd) == 0, "sticky rails (x3): still on its way at 17 ms");
    run_ms(1);
    CHECK(floppy525_cylinder(fdd) == 1, "sticky rails (x3): arrives at 17.4 ms");

    static const char *const seized[] = { "rails_seized", "on" };
    bench(seized, 2, true);
    floppy525_insert_blank(fdd, false);
    host->ds[0] = true;
    run_ms(25);
    for (int i = 0; i < 5; i++) step(true, 6);
    run_ms(200);
    CHECK(floppy525_cylinder(fdd) == 0, "seized rails: the head never leaves track 0 (%d)", floppy525_cylinder(fdd));
}

/* Write a burst, read it back with the given head gain; how many intervals come back off pattern. */
static int read_back_with_gain(const char *gain, int *n_out, int *wrote_out) {
    const char *p[] = { "pin34", "ready", "head_gain", gain };
    bench(p, 4, true);
    floppy525_insert_blank(fdd, false);
    spin_to_ready();
    wait_index();
    run_ms(1);
    write_burst(20);
    *wrote_out = host->n_wd;
    wait_index();
    host->n_rd = 0;
    ps_t t0 = g.now;
    run_ms(30);
    return match_pattern(t0, g.now, n_out);
}

static void test_dirty_head(void) {
    int n1, w1, n2, w2;
    int bad1 = read_back_with_gain("1", &n1, &w1);
    int bad2 = read_back_with_gain("0.2", &n2, &w2);
    printf("  head_gain 1: %d intervals, %d off; head_gain 0.2: %d intervals, %d off (wrote %d)\n", n1, bad1, n2, bad2, w2);
    CHECK(bad1 == 0 && n1 > w1 - 5, "a clean head reads the burst back");
    CHECK(n2 < n1 - 5 || bad2 > 5, "a dirty head (gain 0.2) drops or misplaces pulses");
    CHECK(block_set(fdd, "head_gain", "0") != NULL, "head_gain refuses 0");
}

int main(void) {
    test_unpowered();
    test_unselected_drives_nothing();
    test_spinup_and_index();
    test_ready_needs_disk_door_hole();
    test_stepper();
    test_write_read_sides();
    test_write_protect();
    test_drive_select_strap();
    test_motor_strap();
    test_no_12v();
    test_loaded_surface();
    test_save_load();
    test_track0_faults();
    test_rail_faults();
    test_dirty_head();
    if (fdd) FLOPPY525_BLOCK.destroy(fdd);
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
