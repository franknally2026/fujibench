/* tm50_test.c - the TM50-1 mechanism driven at its connectors.
 *
 * A stand-in for the 1050 main board holds the five harness connectors and the spindle belt, and
 * puts on them what the official sheets show (a1050_dev/netlist_official): U2/U3 sinking J15's
 * phases with the centre taps on +12 V; R57 150 to +5 V on J10-1, +5 V on J10-3 and R60 10K to
 * ground on J10-4 (Q5's base); R82 150 on J11-1 (JP5), R51 20K on J11-3 (JP7), ground on J11-2/4;
 * ground on J14 COM with R52/R78 4.7K pull-ups on N.O./N.C.; +6 V (CR5) on the head's centre tap
 * and U21's collectors pulling the head ends while writing, U17 pulling the erase coil. Every check
 * reads what arrives on the board's pins, except the inspection calls for the carriage position.
 * Phase order NS01..NS04 on J15-1..4 (sheet 3), stepping inward in that order (HRM table 69). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "blocks/tm50/tm50.h"
#include "links/chip_pins.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

#define TICK 250000ull
#define MS   1000000000ull

enum { B_J6, B_J10, B_J11, B_J14, B_J15, B_HUB, B_N };

#define MAXREC 900000
typedef struct {
    block_t b;
    port_t  p[B_N];
    bool    v12, v5, t00_led, wp_led;
    int     phases;             /* bit k: NS0(k+1) energized */
    double  rpm;
    /* writing: the head end held low flips after each interval of pat (ticks) */
    const int *pat;
    int     npat, pat_i, wait, wpol, toggles;
    bool    writing;
    /* what arrived */
    bool    rec;
    float   e[MAXREC];
    int     ne;
} board_t;

static const pin_run_t *run_of(const port_t *p, int pin) { return port_in_run(p, pin); }

static ps_t board_step(block_t *blk) {
    board_t *h = blk->self;
    const drive_t SUP1 = DRIVE(S_SUPPLY, 1), SUP0 = DRIVE(S_SUPPLY, 0);
    for (int i = 0; i < B_N; i++)
        for (int pin = 1; pin <= h->p[i].npins; pin++) h->p[i].out[pin] = DRV_Z;
    /* head: EMF in, write current out */
    if (h->rec && h->ne < MAXREC) {
        const pin_run_t *a = run_of(&h->p[B_J6], J6_HEAD_1), *c = run_of(&h->p[B_J6], J6_HEAD_3);
        h->e[h->ne++] = a && c ? a->v[a->n - 1] - c->v[c->n - 1] : 0.0f;
    }
    drive_t *o = h->p[B_J6].out;
    o[J6_GND] = SUP0;
    o[J6_CT] = DRIVE(S_RES, 1);                     /* +6 V through CR5 */
    if (h->writing) {
        if (h->pat && --h->wait <= 0) {
            h->wpol ^= 1;
            h->toggles++;
            h->wait = h->pat[h->pat_i++ % h->npat];
        }
        o[h->wpol ? J6_HEAD_1 : J6_HEAD_3] = DRV_LO;
        o[J6_ERASE] = DRV_LO;
        o[J6_CT] = SUP1;                            /* +12VS through Q1 */
    }
    /* stepper */
    o = h->p[B_J15].out;
    o[J15_CT13] = o[J15_CT24] = h->v12 ? SUP1 : DRV_Z;
    for (int k = 0; k < 4; k++) if (h->phases >> k & 1) o[J15_PH1 + k] = DRV_LO;
    /* track 00 */
    o = h->p[B_J10].out;
    o[J10_LED_A] = h->t00_led && h->v5 ? DRIVE(S_RES, 1) : DRV_Z;
    o[J10_LED_K] = SUP0;
    o[J10_PT_C] = h->v5 ? SUP1 : DRV_Z;
    o[J10_PT_E] = DRV_PULLDN;
    /* write protect */
    o = h->p[B_J11].out;
    o[J11_LED_A] = h->wp_led && h->v5 ? DRIVE(S_RES, 1) : DRV_Z;
    o[J11_PT_E] = o[J11_LED_K] = SUP0;
    o[J11_PT_C] = DRV_PULLUP;
    /* door switch */
    o = h->p[B_J14].out;
    o[J14_COM] = SUP0;
    o[J14_NO] = o[J14_NC] = DRV_PULLUP;
    /* the belt */
    float rpm = (float)h->rpm;
    pin_drive_samples(&h->p[B_HUB], BELT_SPEED, &rpm, 1, 4e6, blk->now);
    return blk->now + TICK;
}
static const block_class_t BOARD = { .type = "test-1050-board", .title = "1050 board", .step = board_step };

static graph_t g;
static board_t *bd;
static block_t *m;
static const char *const PORTN[B_N] = { "J6", "J10", "J11", "J14", "J15", "HUB" };

static void bench(void) {
    static board_t h;
    if (m) {
        for (int i = 0; i < B_N; i++) { graph_unlink(&g, &h.p[i]); port_free(&h.p[i]); }
        TM50_BLOCK.destroy(m);
    }
    graph_init(&g);
    memset(&h, 0, sizeof h);
    h.b.cls = &BOARD; h.b.self = &h; h.b.ports = h.p; h.b.nports = B_N;
    static const char *const fam[B_N] = { TM50_HEAD_FAMILY, TM50_T00_FAMILY, TM50_WPROT_FAMILY, TM50_ENABLE_FAMILY,
                                          TM50_STEPPER_FAMILY, SPINDLE_BELT_FAMILY };
    static const int np[B_N] = { J6_PINS, J10_PINS, J11_PINS, J14_PINS, J15_PINS, BELT_PINS };
    for (int i = 0; i < B_N; i++) { port_init_wires(&h.p[i], &h.b, PORTN[i], fam[i], np[i]); port_init_runs(&h.p[i]); }
    bd = &h;
    bd->v12 = bd->v5 = bd->t00_led = bd->wp_led = true;
    m = tm50_create();
    graph_add(&g, &h.b);
    graph_add(&g, m);
    for (int i = 0; i < B_N; i++) CHECK(graph_link(&g, &h.p[i], block_port(m, PORTN[i])), "link %s", PORTN[i]);
}

static void run_ms(double ms) { graph_run(&g, g.now + (ps_t)(ms * 1e9)); }
static void set(const char *k, const char *v) { const char *why = block_set(m, k, v); CHECK(!why, "%s=%s: %s", k, v, why ? why : ""); }

/* What the board reads */
static bool level(int port, int pin, drive_t pull) { return DRV_LEVEL(drive_join(bd->p[port].in[pin], pull)); }
/* Q5: on while the photo transistor's emitter drives its base above R60's pull-down; Q5 on pulls
 * NTRACK00 (U13 TR00, pin 34) low against R59 */
static bool q5_on(void) { return level(B_J10, J10_PT_E, DRV_PULLDN); }
static bool wp_sense(void) { return level(B_J11, J11_PT_C, DRV_PULLUP); }     /* U11 pin 11/12: high = protected */

/* Energize one phase (NS01 = 0 .. NS04 = 3) and wait */
static void phase(int k, double ms) { bd->phases = 1 << (k & 3); run_ms(ms); }
static double pos(void) { return tm50_head_position(m); }

/* EMF peaks: local extrema above half the largest swing, as sample indices; returns the count */
static int peaks(int *at, int *sign, int max) {
    float big = 0;
    for (int i = 0; i < bd->ne; i++) if (fabsf(bd->e[i]) > big) big = fabsf(bd->e[i]);
    int n = 0;
    for (int i = 1; i + 1 < bd->ne && n < max; i++) {
        float x = bd->e[i];
        if (fabsf(x) > big / 2 && fabsf(x) >= fabsf(bd->e[i - 1]) && fabsf(x) > fabsf(bd->e[i + 1]) &&
            (x > 0) == (bd->e[i - 1] > 0)) { at[n] = i; sign[n] = x > 0 ? 1 : -1; n++; }
    }
    return n;
}
static float swing(void) {
    float lo = 0, hi = 0;
    for (int i = 0; i < bd->ne; i++) { if (bd->e[i] < lo) lo = bd->e[i]; if (bd->e[i] > hi) hi = bd->e[i]; }
    return hi - lo;
}
static void record(double ms) { bd->ne = 0; bd->rec = true; run_ms(ms); bd->rec = false; }

int main(void) {
    bench();
    char why[200];
    CHECK(graph_audit(&g, why, sizeof why) == 0, "audit: %s", why);
    CHECK(link_refusal(&bd->p[B_J10], block_port(m, "J11")) != NULL, "J10 lead into J11 refused");
    CHECK(link_refusal(&bd->p[B_J6], block_port(m, "J15")) != NULL, "head lead into J15 refused");

    /* ---- stepper: one phase on = one half track; NS01 -> NS04 steps inward ---- */
    set("head", "40");
    phase(0, 30);
    CHECK(fabs(pos() - 40) < 0.01, "NS01 holds half track 40 (= 0 mod 4): %.3f", pos());
    for (int s = 1; s <= 8; s++) {
        phase(s, 30);
        CHECK(fabs(pos() - (40 + s)) < 0.02 && tm50_halftrack(m) == 40 + s, "step in %d: %.3f", s, pos());
    }
    for (int s = 7; s >= 0; s--) {
        phase(s, 30);
        CHECK(fabs(pos() - (40 + s)) < 0.02, "step out to %d: %.3f", 40 + s, pos());
    }
    /* step response: reaches the next half track after step_ms (5), inside 5 % after settle_ms (15) */
    {
        bd->phases = 1 << 1;
        double t0 = (double)g.now, first = -1;
        for (int i = 0; i < 400 && first < 0; i++) { run_ms(0.05); if (pos() >= 41.0) first = ((double)g.now - t0) / 1e9; }
        CHECK(first > 4.5 && first < 5.6, "first reaches 41 after %.2f ms (step_ms 5)", first);
        printf("info: half step first reaches 41 after %.2f ms\n", first);
        run_ms(15.5 - first);
        CHECK(fabs(pos() - 41) < 0.05, "within 5 %% of a half track at 15.5 ms: %.3f", pos());
        phase(0, 30);
    }
    /* two adjacent phases hold between them; opposite phases do not pull */
    bd->phases = 0x3; run_ms(30);
    CHECK(fabs(pos() - 40.5) < 0.02, "NS01+NS02: between 40 and 41: %.3f", pos());
    phase(0, 30);
    /* NS03 alone from 40: the opposite phase; 40 is an unstable balance and the carriage falls two
     * half tracks one way or the other (the skipped-phase symptom) */
    bd->phases = 0x4; run_ms(60);
    CHECK(fabs(fabs(pos() - 40) - 2) < 0.02, "NS03 alone from 40 (opposite): falls to 38 or 42: %.3f", pos());
    set("head", "40"); phase(0, 30);
    /* no +12 V on the centre taps: nothing moves */
    bd->v12 = false; phase(1, 30);
    CHECK(fabs(pos() - 40) < 0.01, "no +12 V: stays: %.3f", pos());
    bd->v12 = true; phase(0, 30);
    /* the J15 lead unplugged: nothing moves */
    graph_unlink(&g, &bd->p[B_J15]);
    phase(1, 30);
    CHECK(fabs(pos() - 40) < 0.01, "J15 unplugged: stays: %.3f", pos());
    graph_link(&g, &bd->p[B_J15], block_port(m, "J15"));
    /* stepping faster than the carriage follows: 1 ms a phase loses the steps (the rotor ends up
     * behind the field and is pulled back) */
    {
        for (int s = 1; s <= 8; s++) phase(s, 1.0);
        run_ms(30);
        CHECK(fabs(pos() - 48) > 0.5, "1 ms steps do not arrive at 48: %.3f", pos());
        set("head", "40"); phase(0, 30);
    }
    /* sticky rails (fault F13): a large friction stalls the step */
    set("friction", "1e6");
    phase(1, 30);
    CHECK(fabs(pos() - 40) < 0.01, "friction 1e6 half tracks/s^2: no step: %.3f", pos());
    set("friction", "0");
    phase(1, 30);
    CHECK(fabs(pos() - 41) < 0.02, "clean rails: steps: %.3f", pos());

    /* ---- stops ---- */
    set("head", "4"); phase(0, 30);
    for (int s = 3; s >= -4; s--) phase(s, 30);
    CHECK(pos() == 0.0, "outer stop at half track 0 after stepping past it: %.3f", pos());
    phase(0, 30);
    CHECK(fabs(pos()) < 0.01, "NS01 holds 0: %.3f", pos());
    phase(1, 30);
    CHECK(fabs(pos() - 1) < 0.02, "steps off the stop: %.3f", pos());
    set("head", "88"); phase(0, 30);
    for (int s = 1; s <= 6; s++) phase(s, 30);
    CHECK(pos() == 90.0, "inner stop at 90: %.3f", pos());

    /* ---- track 00 sensor: dark on half tracks 0 and 1, the default "blocks" flag ---- */
    set("head", "0"); phase(0, 30);
    CHECK(!tm50_t00_lit(m), "ht 0: dark");
    CHECK(q5_on() == false, "ht 0: Q5 off, NTRACK00 high");
    phase(1, 30);
    CHECK(q5_on() == false, "ht 1 (track 0.5): NTRACK00 high");
    phase(2, 30);
    CHECK(q5_on() == true, "ht 2 (track 1): lit, Q5 on, NTRACK00 low");
    for (int s = 3; s <= 6; s++) phase(s, 30);
    CHECK(q5_on() == true, "ht 6: NTRACK00 low");
    set("t00_flag", "passes");
    run_ms(1);
    CHECK(q5_on() == false, "passes: ht 6 dark");
    for (int s = 5; s >= 0; s--) phase(s, 30);
    CHECK(q5_on() == true, "passes: ht 0 lit");
    phase(1, 30);
    CHECK(q5_on() == true, "passes: ht 1 lit");
    set("t00_flag", "blocks");
    bd->t00_led = false; run_ms(1);
    CHECK(!tm50_t00_lit(m), "no LED current: dark");
    set("head", "20"); phase(0, 30);
    CHECK(q5_on() == false, "no LED current: NTRACK00 high everywhere (reads as track 0 to the firmware)");
    bd->t00_led = true; run_ms(1);
    CHECK(q5_on() == true, "LED back: ht 20 lit");
    set("t00_edge", "6");      /* a misplaced sensor (fault F4) */
    run_ms(1);
    set("head", "4"); phase(0, 30);
    CHECK(q5_on() == false, "t00_edge 6: still dark at ht 4");
    set("t00_edge", "1.5");
    /* a dead sensor and a bent flag */
    set("t00_fault", "dark");
    set("head", "20"); phase(0, 30);
    CHECK(!tm50_t00_lit(m) && q5_on() == false, "t00_fault dark: ht 20 dark, NTRACK00 high (looks like track 0)");
    set("t00_fault", "lit");
    set("head", "0"); phase(0, 30);
    CHECK(tm50_t00_lit(m) && q5_on() == true, "t00_fault lit: ht 0 lit, NTRACK00 low (track 0 never found)");
    bd->t00_led = false; run_ms(1);
    CHECK(q5_on() == false, "t00_fault lit still needs LED current");
    bd->t00_led = true;
    CHECK(block_set(m, "t00_fault", "bent") != NULL, "t00_fault refuses an unknown value");
    set("t00_fault", "none");
    set("head", "20"); phase(0, 30);
    CHECK(q5_on() == true, "t00_fault none: ht 20 lit again");

    /* ---- write protect sensor ---- */
    run_ms(1);
    CHECK(!wp_sense(), "no disk: light passes, sense low (not protected, FSM 4-15)");
    tm50_insert_blank(m, false); run_ms(1);
    CHECK(!wp_sense(), "notch open: sense low");
    tm50_set_write_protect_tab(m, true); run_ms(1);
    CHECK(wp_sense(), "tab on: dark, sense high (protected)");
    tm50_set_write_protect_tab(m, false); run_ms(1);
    CHECK(!wp_sense(), "tab off again: low");
    bd->wp_led = false; run_ms(1);
    CHECK(wp_sense(), "LED lead dead: always protected");
    bd->wp_led = true;
    graph_unlink(&g, &bd->p[B_J11]); run_ms(1);
    CHECK(wp_sense(), "J11 unplugged: R51 holds the sense high");
    graph_link(&g, &bd->p[B_J11], block_port(m, "J11")); run_ms(1);
    CHECK(!wp_sense(), "J11 back: low");

    /* ---- diskette enable switch (J14) ---- */
    set("lever", "up"); run_ms(1);
    CHECK(!level(B_J14, J14_NO, DRV_PULLUP) && level(B_J14, J14_NC, DRV_PULLUP), "lever up: N.O. grounded, N.C. open (U6-12 0 V, U6-10 5 V: disabled)");
    set("lever", "down"); run_ms(1);
    CHECK(level(B_J14, J14_NO, DRV_PULLUP) && !level(B_J14, J14_NC, DRV_PULLUP), "lever down: N.C. grounded (U6-10 0 V: enabled)");
    CHECK(tm50_clamped(m) && level(B_HUB, BELT_CLAMPED, DRV_Z), "lever down with a disk: clamped, told to the belt");
    graph_unlink(&g, &bd->p[B_J14]); run_ms(1);
    CHECK(level(B_J14, J14_NO, DRV_PULLUP) && level(B_J14, J14_NC, DRV_PULLUP), "J14 unplugged: both pulled up");
    graph_link(&g, &bd->p[B_J14], block_port(m, "J14"));

    /* ---- the disk turns with the hub ---- */
    bd->rpm = 288.0; run_ms(1);
    CHECK(fabs(tm50_disk_rpm(m) - 288.0) < 1e-6, "clamped: disk at the hub's 288 RPM");
    set("lever", "up"); run_ms(1);
    CHECK(tm50_disk_rpm(m) == 0.0 && !level(B_HUB, BELT_CLAMPED, DRV_Z), "lever up: disk free, not clamped");
    set("lever", "down");

    /* ---- write and read back: head on half track 4 (track 2) ---- */
    set("head", "4"); phase(0, 30);
    static const int pat[] = { 16, 24, 32, 16, 16, 24, 32, 32, 24, 16, 24, 16 };      /* 4, 6, 8 us */
    bd->pat = pat; bd->npat = 12; bd->pat_i = 0; bd->wait = 40; bd->wpol = 0; bd->toggles = 0;
    ps_t t_write = g.now;
    bd->writing = true;
    run_ms(1.0);
    while (bd->toggles & 1) run_ms(0.001);              /* end on the blank surface's polarity */
    bd->wait = 1 << 30;
    run_ms(0.02);
    CHECK(tm50_writing(m) && tm50_erasing(m), "write and erase current seen");
    bd->writing = false;
    int nt = bd->toggles;
    run_ms(0.01);
    CHECK(!tm50_writing(m), "write current off");
    CHECK(tm50_written(m) && tm50_surface(m, 4) && !tm50_surface(m, 3) && !tm50_surface(m, 5), "only half track 4 recorded");
    /* one revolution later the same stretch passes the head again */
    run_ms(208.333 - (double)(g.now - t_write) / 1e9 - 0.1);
    record(1.4);
    int at[400], sg[400];
    int np = peaks(at, sg, 400);
    CHECK(np == nt, "%d pulses read back, %d reversals written", np, nt);
    int bad = 0, alt = 0;
    for (int i = 1; i < np && i < nt; i++) {
        int want = pat[(i - 1) % 12];
        if (abs((at[i] - at[i - 1]) - want) > 2) bad++;   /* +-0.5 us */
        if (sg[i] == sg[i - 1]) alt++;
    }
    CHECK(bad == 0, "%d intervals off the written pattern by more than 0.5 us", bad);
    CHECK(alt == 0, "%d pulses not alternating in sign", alt);
    {
        float sw = swing() * 1000;
        printf("info: read back %d of %d reversals, EMF %.2f mV p-p at track 2\n", np, nt, sw);
        CHECK(sw > 4 && sw < 10, "EMF swing %.2f mV p-p at track 2", sw);
    }
    /* the neighbours read nothing, nor does the head between positions */
    phase(1, 30); record(208.5);
    CHECK(swing() == 0.0f, "half track 5: silence (%.3g V)", swing());
    phase(0, 30); phase(3, 30);                         /* from 5 back out: 4 is NS01, 3 is NS04 */
    CHECK(tm50_halftrack(m) == 3, "at half track 3: %.3f", pos());
    record(208.5);
    CHECK(swing() == 0.0f, "half track 3: silence");
    phase(0, 30);
    bd->phases = 0x3; run_ms(30);                       /* between 4 and 5 */
    record(208.5);
    CHECK(swing() == 0.0f, "half track 4.5: off track, silence");
    phase(0, 30);
    record(208.5);
    CHECK(peaks(at, sg, 400) == nt, "back on 4: the pattern again");

    /* lever up: the head is unloaded; nothing is written and nothing read */
    set("lever", "up");
    phase(1, 30); phase(2, 30);
    bd->pat = NULL; bd->writing = true; bd->wpol = 1; run_ms(5); bd->writing = false;
    CHECK(!tm50_surface(m, 6), "unclamped: nothing written at half track 6");
    record(5);
    CHECK(swing() == 0.0f, "unclamped: nothing read");
    set("lever", "down");
    phase(1, 30); phase(0, 30);
    /* the belt unplugged: the disk stops, the head goes quiet */
    graph_unlink(&g, &bd->p[B_HUB]); run_ms(1);
    CHECK(tm50_disk_rpm(m) == 0.0, "belt off: disk stopped");
    record(210);
    CHECK(swing() == 0.0f, "belt off: no EMF");
    graph_link(&g, &bd->p[B_HUB], block_port(m, "HUB"));
    /* the head lead unplugged: no write */
    graph_unlink(&g, &bd->p[B_J6]);
    bd->writing = true; run_ms(1); bd->writing = false;
    CHECK(!tm50_writing(m), "J6 unplugged: no write current");
    graph_link(&g, &bd->p[B_J6], block_port(m, "J6"));

    /* ---- head voltage against the FSM drive spec (6A-2): 1F <= 10 mV at track 00, 2F >= 3 mV at
     * track 39. 4 us cells around a revolution: 1F = a reversal every other cell, 2F = every cell. ---- */
    {
        int ncell = 52083;
        uint8_t *f1 = calloc((size_t)ncell / 8 + 1, 1), *f2 = calloc((size_t)ncell / 8 + 1, 1);
        for (int i = 0; i < ncell; i++) { if (!(i & 1)) f1[i >> 3] |= (uint8_t)(0x80 >> (i & 7)); f2[i >> 3] |= (uint8_t)(0x80 >> (i & 7)); }
        CHECK(tm50_load_track(m, 0, f1, ncell) && tm50_load_track(m, 78, f2, ncell), "load tracks");
        set("head", "0"); phase(0, 30); record(2);
        float s0 = swing() * 1000;
        CHECK(s0 <= 10.0f && s0 > 5.0f, "1F at track 00: %.2f mV p-p (spec <= 10)", s0);
        set("head", "78"); phase(78 & 3, 30); record(2);
        float s39 = swing() * 1000;
        printf("info: 1F at track 00 %.2f mV p-p, 2F at track 39 %.2f mV p-p\n", s0, s39);
        CHECK(s39 >= 3.0f, "2F at track 39: %.2f mV p-p (spec >= 3)", s39);
        /* EMF scales with speed: 3 % slow */
        bd->rpm = 288.0 * 0.97; run_ms(1); record(2);
        CHECK(fabsf(swing() * 1000 - s39 * 0.97f) < 0.05f, "at -3 %% speed: %.3f mV", swing() * 1000);
        bd->rpm = 288.0;
        free(f1); free(f2);
    }

    /* parameters round trip */
    CHECK(block_set(m, "lever", "sideways") != NULL, "bad lever refused");
    CHECK(block_set(m, "stop", "90.5") != NULL, "fractional stop refused");
    CHECK(block_set(m, "nonsense", "1") != NULL, "unknown parameter refused");
    CHECK(graph_audit(&g, why, sizeof why) == 0, "audit at the end: %s", why);

    for (int i = 0; i < B_N; i++) { graph_unlink(&g, &bd->p[i]); port_free(&bd->p[i]); }
    TM50_BLOCK.destroy(m);
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
