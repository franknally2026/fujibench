/* wd279x_test.c - the WD279X model and its block, against the WD279X-02 data sheet (PDF pages
 * of the WD 1984 handbook, "p.N") and, for the 1050's status codes, the Altirra Hardware
 * Reference Manual (HRM table 54).
 *
 * The disk is flux: each track is a list of flux transitions by angle, made here from the data
 * sheet's FM and MFM rules (p.134, p.137: clock and data bits, A1 with the clock between bits 4
 * and 5 missing, C2 between 3 and 4, FM marks with clock C7/D7, CRC-CCITT preset to ones over
 * everything from the address mark, p.124). The disk turns at 288 rpm (the 1050) times a speed
 * factor; RAW READ gets a pulse at each transition's time (plus jitter when asked). The head
 * moves one track per STEP pulse in the DIRC direction; TR00 is low on track 0. What the
 * controller writes (WD pulses at their exact times, while WG is high) replaces the flux under
 * the head, so a sector written can be read back through the PLL.
 *
 * Most tests drive the model (src/chips/wd279x.h) at 1 MHz CLK; the last ones drive the block's
 * 40 pins, with RAW READ pulses as pin edges at their times. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chips/wd279x.h"
#include "blocks/wd279x/wd279x.h"
#include "links/chip_pins.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
#define CHECKEQ(a, b) do { long long _a = (long long)(a), _b = (long long)(b); checks++; \
    if (_a != _b) { printf("FAIL %s:%d %s = %lld, expected %lld\n", __FILE__, __LINE__, #a, _a, _b); fails++; } } while (0)

/* ---- the test's own coding and CRC (from the data sheet) ---- */

static uint16_t crc16(uint16_t crc, uint8_t v) {
    for (int i = 7; i >= 0; i--) {
        int bit = ((crc >> 15) ^ (v >> i)) & 1;
        crc = (uint16_t)(crc << 1);
        if (bit) crc ^= 0x1021;
    }
    return crc;
}

#define REV_NS (60e9 / 288)          /* 288 rpm */
#define MAXC 140000
static uint8_t cb[MAXC];
static int ncb, lastbit;

/* MFM: clock 1 only between two 0 data bits; `miss` = the data bit (7..0) whose clock is left out */
static void mfm(uint8_t v, int miss) {
    for (int i = 7; i >= 0; i--) {
        int d = (v >> i) & 1, c = !(lastbit || d);
        if (i == miss) c = 0;
        cb[ncb++] = (uint8_t)c;
        cb[ncb++] = (uint8_t)d;
        lastbit = d;
    }
}
static void fm(uint8_t clk, uint8_t v) {
    for (int i = 7; i >= 0; i--) { cb[ncb++] = (uint8_t)((clk >> i) & 1); cb[ncb++] = (uint8_t)((v >> i) & 1); }
    lastbit = v & 1;
}

typedef struct { double *t; int n, cap; } flux_t;
static flux_t trk[48];

static void flux_add(flux_t *f, double t) {
    if (f->n == f->cap) { f->cap = f->cap ? f->cap * 2 : 4096; f->t = realloc(f->t, (size_t)f->cap * sizeof *f->t); }
    f->t[f->n++] = t;
}
static int dcmp(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

typedef struct {
    int track, side, sector, lcode, len;   /* ID and the data actually recorded */
    uint8_t dam;                           /* 0: FB */
    int bad_id, bad_data, no_dam;
} sec_t;

static uint8_t pattern(int track, int sector, int i) { return (uint8_t)(track * 31 + sector * 7 + i * 13 + (i >> 3)); }
/* data a Write Track can carry: F5-FF are control bytes there (p.134), so none of them */
static uint8_t fmt_pattern(int track, int sector, int i) { return (uint8_t)(pattern(track, sector, i) % 0xF5); }

static void put(bool m, uint8_t clk, uint8_t v) { if (m) mfm(v, -1); else fm(clk, v); }

/* An IBM-style track (p.137): gaps, ID fields, data fields; 4E/FF fill to the end. */
static void build(int pt, bool m, const sec_t *s, int n) {
    ncb = 0; lastbit = 0;
    uint8_t gap = m ? 0x4E : 0xFF;
    for (int i = 0; i < (m ? 40 : 16); i++) put(m, 0xFF, gap);
    for (int k = 0; k < n; k++) {
        const sec_t *q = &s[k];
        for (int i = 0; i < (m ? 12 : 6); i++) put(m, 0xFF, 0x00);
        uint16_t c = 0xFFFF;
        if (m) for (int i = 0; i < 3; i++) { mfm(0xA1, 2); c = crc16(c, 0xA1); }
        uint8_t id[5] = { 0xFE, (uint8_t)q->track, (uint8_t)q->side, (uint8_t)q->sector, (uint8_t)q->lcode };
        for (int i = 0; i < 5; i++) { if (!m && i == 0) fm(0xC7, 0xFE); else put(m, 0xFF, id[i]); c = crc16(c, id[i]); }
        if (q->bad_id) c ^= 0x0100;
        put(m, 0xFF, (uint8_t)(c >> 8)); put(m, 0xFF, (uint8_t)c);
        for (int i = 0; i < (m ? 22 : 11); i++) put(m, 0xFF, gap);
        if (!q->no_dam) {
            for (int i = 0; i < (m ? 12 : 6); i++) put(m, 0xFF, 0x00);
            c = 0xFFFF;
            if (m) for (int i = 0; i < 3; i++) { mfm(0xA1, 2); c = crc16(c, 0xA1); }
            uint8_t dam = q->dam ? q->dam : 0xFB;
            if (m) mfm(dam, -1); else fm(0xC7, dam);
            c = crc16(c, dam);
            for (int i = 0; i < q->len; i++) { uint8_t b = pattern(q->track, q->sector, i); put(m, 0xFF, b); c = crc16(c, b); }
            if (q->bad_data) c ^= 1;
            put(m, 0xFF, (uint8_t)(c >> 8)); put(m, 0xFF, (uint8_t)c);
        }
        for (int i = 0; i < (m ? 24 : 17); i++) put(m, 0xFF, gap);
    }
    double cell = m ? 2000 : 4000;
    int total = (int)(REV_NS / cell);
    while (ncb + 16 <= total) put(m, 0xFF, gap);
    trk[pt].n = 0;
    for (int i = 0; i < ncb; i++) if (cb[i]) flux_add(&trk[pt], (i + 0.5) * cell);
}

/* A standard track: sectors 1..n of 128 bytes (length code 0), track number = pt. */
static void standard(int pt, bool m, int n) {
    sec_t s[32];
    for (int i = 0; i < n; i++) s[i] = (sec_t){ .track = pt, .side = 0, .sector = i + 1, .lcode = 0, .len = 128 };
    build(pt, m, s, n);
}

/* ---- the drive and the host around the model ---- */

static wd279x_t F;
static wd279x_in_t IN;
static double now;                 /* time of the next CLK rising edge */
static long long cyc;
static int head, no_tr00, disk_in = 1;
static double speed = 1.0, jitter_ns, index_ns = 2e6;
static int pc_i; static long pc_rev;   /* the next flux transition under the head */
static double pc_t = -1;                /* its time with jitter, once worked out (-1: not yet) */
static double last_pulse;
static uint32_t rng = 12345;
static double half = 500;          /* CLK half period: 1 MHz */

static double gauss(void) {
    double s = 0;
    for (int i = 0; i < 12; i++) { rng = rng * 1664525u + 1013904223u; s += (rng >> 8) / 16777216.0; }
    return s - 6;
}

static void cursor(double t) {
    double a = t * speed;
    pc_rev = (long)floor(a / REV_NS);
    double in_rev = a - pc_rev * REV_NS;
    flux_t *f = &trk[head];
    pc_i = 0;
    while (pc_i < f->n && f->t[pc_i] <= in_rev) pc_i++;
    pc_t = -1;
}

static double next_pulse(void) {
    flux_t *f = &trk[head];
    if (!disk_in || f->n == 0) return INFINITY;
    if (pc_t >= 0) return pc_t;
    if (pc_i >= f->n) { pc_i = 0; pc_rev++; }
    pc_t = (pc_rev * REV_NS + f->t[pc_i]) / speed + (jitter_ns > 0 ? gauss() * jitter_ns : 0);
    if (pc_t < last_pulse) pc_t = last_pulse;
    return pc_t;
}
static void pulse_taken(double t) { last_pulse = t; pc_i++; pc_t = -1; }

static bool index_at(double t) {
    double a = fmod(t * speed, REV_NS);
    return disk_in && a < index_ns;
}

/* host: 0 nothing, 1 read DR on DRQ, 2 load DR on DRQ */
static int host, host_n, host_len, host_limit = 1 << 30;
static uint8_t hbuf[8192];

/* write capture */
static double wp[200000];
static int nwp, wg_prev;
static uint32_t wd_seen;
static double wg_on_t;
static int step_prev, steps_seen;
static int wd_run, wd_width;            /* WD pin: edges high in a row, and the last pulse's count */
static long long step_at[300];

static void commit_write(double t_off) {
    flux_t *f = &trk[head];
    double a0 = fmod(wg_on_t * speed, REV_NS), a1 = fmod(t_off * speed, REV_NS);
    bool wrap = a1 < a0 || (t_off - wg_on_t) * speed >= REV_NS;
    int k = 0;
    for (int i = 0; i < f->n; i++) {
        double a = f->t[i];
        bool in = wrap ? (a >= a0 || a < a1) : (a >= a0 && a < a1);
        if ((t_off - wg_on_t) * speed >= REV_NS) in = true;
        if (!in) f->t[k++] = a;
    }
    f->n = k;
    for (int i = 0; i < nwp; i++) flux_add(f, fmod(wp[i] * speed, REV_NS));
    qsort(f->t, (size_t)f->n, sizeof f->t[0], dcmp);
    cursor(t_off);
}

static void edge(bool rising, double T) {
    for (double tp = next_pulse(); tp <= T; tp = next_pulse()) {
        if (tp < F.t_ns) tp = F.t_ns;
        wd279x_raw_read(&F, tp);
        pulse_taken(tp);
    }
    IN.ip = index_at(T);
    IN.tr00 = head == 0 && !no_tr00;
    wd279x_clk(&F, &IN, rising, T);
    if (F.step && !step_prev) {
        if (steps_seen < 300) step_at[steps_seen] = cyc + 1;
        steps_seen++;
        head += F.dirc ? 1 : -1;
        if (head < 0) head = 0;
        if (head > 45) head = 45;
        cursor(T);
    }
    step_prev = F.step;
    if (F.pin_wd) wd_run++; else if (wd_run) { wd_width = wd_run; wd_run = 0; }
    if (F.wg && !wg_prev) { wg_on_t = T; nwp = 0; }
    if (F.wd_pulses != wd_seen) { wd_seen = F.wd_pulses; if (F.wg && nwp < 200000) wp[nwp++] = F.wd_pulse_ns; }
    if (!F.wg && wg_prev) commit_write(T);
    wg_prev = F.wg;
}

static void host_service(void) {
    if (!host || !F.drq || host_n >= host_limit) return;
    if (host == 1) { uint8_t v = wd279x_peek(&F, &IN, 3); wd279x_read(&F, 3); if (host_n < 8192) hbuf[host_n] = v; host_n++; }
    else { wd279x_write(&F, 3, host_n < host_len ? hbuf[host_n] : 0); host_n++; }
}

static void cycle(void) {
    edge(true, now);
    edge(false, now + half);
    now += 2 * half;
    cyc++;
    host_service();
}
static void run(long long n) { while (n-- > 0) cycle(); }
static long long run_to_intrq(long long limit) {
    long long s = cyc;
    while (!F.intrq && cyc - s < limit) cycle();
    return cyc - s;
}

static uint8_t status(void) { uint8_t s = wd279x_peek(&F, &IN, 0); wd279x_read(&F, 0); return s; }

static int index_edges;
static long long run_count_index(long long limit) {   /* to INTRQ, counting index leading edges */
    long long s = cyc;
    bool p = index_at(now);
    index_edges = 0;
    while (!F.intrq && cyc - s < limit) { cycle(); bool i = index_at(now - 2 * half); if (i && !p) index_edges++; p = i; }
    return cyc - s;
}

static void reset_all(int variant, bool m) {
    wd279x_init(&F, variant);
    memset(&IN, 0, sizeof IN);
    IN.ready = true; IN.hlt = true; IN.mfm = m;
    now = 1000; cyc = 0; head = 0; no_tr00 = 0; disk_in = 1; speed = 1.0; jitter_ns = 0;
    host = 0; host_n = 0; host_len = 0; host_limit = 1 << 30;
    nwp = 0; wg_prev = 0; wd_seen = 0; step_prev = 0; steps_seen = 0; last_pulse = 0; rng = 12345;
    cursor(now);
    run(10);
}

static void command(uint8_t c) {
    status();
    wd279x_read(&F, 3);              /* a DRQ left over from the last command is served */
    steps_seen = 0;
    wd279x_write(&F, 0, c);
}

static void seek_to(int track) {   /* puts the head and TR there without a command */
    head = track; F.tr = (uint8_t)track; cursor(now);
}

static int read_sector(int sec, uint8_t cmd) {   /* returns the status at INTRQ */
    F.sr = (uint8_t)sec;
    host = 1; host_n = 0;
    command(cmd);
    run_to_intrq(3000000);
    run(200);
    host = 0;
    return status();
}

static bool data_ok(int track, int sec, int len) {
    if (host_n != len) return false;
    for (int i = 0; i < len; i++) if (hbuf[i] != pattern(track, sec, i)) return false;
    return true;
}

/* ---- the test's decoder of written pulses ---- */

static uint8_t dcell[400000];
static int ndcell;
static void to_cells(const double *t, int n, double cell) {
    ndcell = 0;
    if (!n) return;
    memset(dcell, 0, sizeof dcell);
    for (int i = 0; i < n; i++) {
        long k = lround((t[i] - t[0]) / cell);
        if (k >= 0 && k < (long)sizeof dcell) { dcell[k] = 1; if (k + 1 > ndcell) ndcell = (int)k + 1; }
    }
}
static uint8_t cbyte(int at, int odd) {   /* odd = 1: data bits, 0: clock bits */
    uint8_t v = 0;
    for (int i = 0; i < 8; i++) v = (uint8_t)(v << 1 | dcell[at + 2 * i + odd]);
    return v;
}

/* ======================================================================================== */

static void test_registers_and_mr(void) {
    reset_all(2793, false);
    wd279x_write(&F, 1, 0x5A); CHECKEQ(wd279x_peek(&F, &IN, 1), 0x5A);
    wd279x_write(&F, 2, 0xA5); CHECKEQ(wd279x_peek(&F, &IN, 2), 0xA5);
    wd279x_write(&F, 3, 0x3C); CHECKEQ(wd279x_peek(&F, &IN, 3), 0x3C);

    /* /MR low: sector register 01, not ready reads 0 although READY is low (p.122) */
    head = 5; cursor(now);
    IN.mr = true; IN.ready = false;
    run(60);
    CHECKEQ(F.sr, 0x01);
    CHECKEQ(F.cr, 0x03);
    CHECKEQ(wd279x_peek(&F, &IN, 0) & 0x80, 0);
    IN.ready = true;
    run(10);
    /* release: Restore $03 at 30 ms (30000 cycles) a step, regardless of READY */
    IN.mr = false;
    steps_seen = 0;
    long long t = run_to_intrq(400000);
    CHECKEQ(steps_seen, 5);
    CHECKEQ(head, 0);
    CHECKEQ(F.tr, 0);
    CHECKEQ(step_at[1] - step_at[0], 30000);
    CHECKEQ(t, 24 + 24 + 5 * 30000);   /* sync, DIRC lead, five steps at r1r0 = 11 */
    CHECKEQ(status() & 0x05, 0x04);     /* Type I: TR00 live, not busy */

    /* a quicker rate written after MR takes over for the remaining steps (p.143) */
    head = 10; cursor(now);
    IN.mr = true; run(60); IN.mr = false;
    steps_seen = 0;
    while (steps_seen < 2) cycle();
    wd279x_write(&F, 0, 0x00);          /* rate 00: 6 ms */
    run_to_intrq(400000);
    CHECKEQ(steps_seen, 10);
    CHECKEQ(step_at[1] - step_at[0], 30000);
    CHECKEQ(step_at[3] - step_at[2], 6000);
}

static void test_type1(void) {
    /* Restore with no TR00: 255 steps, TR = 0, Seek Error (p.129) */
    reset_all(2793, false);
    head = 3; no_tr00 = 1; cursor(now);
    command(0x00);
    long long t = run_to_intrq(2000000);
    CHECKEQ(steps_seen, 255);
    CHECKEQ(t, 24 + 24 + 255 * 6000);
    CHECKEQ(F.tr, 0);
    CHECKEQ(status() & 0x11, 0x10);
    no_tr00 = 0;

    /* Restore at track 0: no step at all */
    reset_all(2793, false);
    command(0x03);
    t = run_to_intrq(100000);
    CHECKEQ(steps_seen, 0);
    CHECKEQ(t, 24);
    CHECKEQ(status() & ~0x02, 0x04);   /* TR00, HLD off (h = 0); index as the disk is */

    /* Seek 0 -> 10 (r1r0 = 01, 12 ms): ten pulses in, 8 cycles wide in FM, 4 in MFM */
    for (int m = 0; m < 2; m++) {
        reset_all(2793, m);
        wd279x_write(&F, 3, 10);
        command(0x11);
        int width = 0, hi = 0;
        long long s = cyc;
        while (!F.intrq && cyc - s < 300000) { cycle(); if (F.step) hi++; else if (hi) { width = hi; hi = 0; } }
        CHECKEQ(steps_seen, 10);
        CHECKEQ(head, 10);
        CHECKEQ(F.tr, 10);
        CHECKEQ(F.dirc, 1);
        CHECKEQ(width, m ? 4 : 8);
        CHECKEQ(step_at[9] - step_at[8], 12000);
        CHECKEQ(step_at[0], s + (m ? 12 : 24) + 24);   /* sync, then DIRC 24 cycles before the first step */
    }
    /* Seek 10 -> 3: out */
    wd279x_write(&F, 3, 3);
    command(0x12);
    run_to_intrq(300000);
    CHECKEQ(steps_seen, 7); CHECKEQ(head, 3); CHECKEQ(F.tr, 3); CHECKEQ(F.dirc, 0);
    CHECKEQ(step_at[1] - step_at[0], 20000);

    /* Step-in T = 0: one pulse, TR unchanged; Step-out T = 1: TR - 1; Step keeps the direction */
    command(0x40); run_to_intrq(100000);
    CHECKEQ(steps_seen, 1); CHECKEQ(head, 4); CHECKEQ(F.tr, 3);
    command(0x70); run_to_intrq(100000);
    CHECKEQ(steps_seen, 1); CHECKEQ(head, 3); CHECKEQ(F.tr, 2);
    command(0x30); run_to_intrq(100000);
    CHECKEQ(steps_seen, 1); CHECKEQ(head, 2); CHECKEQ(F.tr, 1); CHECKEQ(F.dirc, 0);
    command(0x50); run_to_intrq(100000);
    command(0x30); run_to_intrq(100000);
    CHECKEQ(head, 4); CHECKEQ(F.tr, 3); CHECKEQ(F.dirc, 1);

    /* Step-out at track 0: no pulse, TR loaded with 0 (p.130 chart) */
    seek_to(0); F.tr = 7;
    command(0x60); t = run_to_intrq(100000);
    CHECKEQ(steps_seen, 0); CHECKEQ(F.tr, 0); CHECKEQ(t, IN.mfm ? 12 : 24);

    /* the four step rates (Table 3, 1 MHz column, in cycles) */
    static const int rate[4] = { 6000, 12000, 20000, 30000 };
    for (int r = 0; r < 4; r++) {
        seek_to(0);
        wd279x_write(&F, 3, 3);
        command((uint8_t)(0x10 | r));
        run_to_intrq(200000);
        CHECKEQ(step_at[2] - step_at[1], rate[r]);
    }

    /* /ENMF low on a 2793 at 2 MHz: the same counts of the internal clock are twice the CLK cycles */
    reset_all(2793, true);
    IN.enmf = true;
    half = 250;
    wd279x_write(&F, 3, 3);
    command(0x10);
    run_to_intrq(200000);
    CHECKEQ(step_at[2] - step_at[1], 12000);
    half = 500;
    IN.enmf = false;
    /* ... but /ENMF is pin 25 = SSO on a 2797: no divide */
    reset_all(2797, true);
    IN.enmf = true;
    wd279x_write(&F, 3, 3);
    command(0x10);
    run_to_intrq(200000);
    CHECKEQ(step_at[2] - step_at[1], 6000);
}

static void test_verify_and_head(void) {
    for (int m = 0; m < 2; m++) {
        for (int k = 0; k < 12; k++) standard(k, m, m ? 26 : 18);
        reset_all(2793, m);
        /* seek to 5 with verify: 15 ms settle (30000 cycles at 1 MHz) after the last step */
        wd279x_write(&F, 3, 5);
        command(0x14);
        long long t = run_to_intrq(3000000);
        CHECKEQ(steps_seen, 5);
        CHECK(t > (m ? 12 : 24) + 24 + 4 * 6000 + 6000 + 30000);
        CHECKEQ(status() & 0x19, 0);
        CHECK(F.hld);                    /* the verify loads the head */
        /* TR wrong: the IDs never match, Seek Error after 5 index holes */
        F.tr = 2;
        wd279x_write(&F, 3, 3);
        command(0x14);
        run_count_index(3000000);
        CHECKEQ(index_edges, 5);
        CHECKEQ(status() & 0x19, 0x10);
        CHECKEQ(head, 6);
        /* the matching track's IDs all with a CRC error: CRC and Seek Error */
        sec_t s[18];
        for (int i = 0; i < 18; i++) s[i] = (sec_t){ .track = 7, .sector = i + 1, .len = 128, .bad_id = 1 };
        build(7, m, s, 18);
        seek_to(6);
        command(0x5C);                    /* step in, update TR, h = 1, verify */
        run_to_intrq(3000000);
        CHECKEQ(status() & 0x19, 0x18);
        CHECKEQ(F.tr, 7);
    }
    /* HLD and the head loaded bit (HLD and HLT), Type I live bits */
    reset_all(2793, false);
    command(0x08); run_to_intrq(1000);   /* restore, h = 1 */
    CHECK(F.hld);
    CHECKEQ(status() & 0x20, 0x20);
    IN.hlt = false;
    CHECKEQ(status() & 0x20, 0x00);
    IN.hlt = true;
    IN.wprt = true; CHECKEQ(status() & 0x40, 0x40); IN.wprt = false;
    IN.ready = false; CHECKEQ(status() & 0x80, 0x80); IN.ready = true;
    while (!index_at(now)) cycle();
    CHECKEQ(status() & 0x02, 0x02);
    /* idle: HLD drops after 15 index pulses (p.129) */
    long long s = cyc;
    while (F.hld && cyc - s < 20000000) cycle();
    CHECK(!F.hld);
    CHECK(cyc - s > (long long)(13.9 * REV_NS / 1000) && cyc - s < (long long)(15.1 * REV_NS / 1000));
    /* h = 0, V = 0 drops HLD at once */
    command(0x08); run_to_intrq(1000);
    command(0x00); run_to_intrq(1000);
    CHECK(!F.hld);
}

static void test_read_sector(void) {
    for (int m = 0; m < 2; m++) {
        const char *name = m ? "MFM" : "FM";
        sec_t s[8];
        for (int i = 0; i < 8; i++) s[i] = (sec_t){ .track = 0, .sector = i + 1, .len = 128 };
        s[1].dam = 0xF8;                       /* 2: deleted */
        s[2].dam = 0xF9;                       /* 3: user, reads as deleted */
        s[3].dam = 0xFA;                       /* 4: user, reads as data */
        s[4].bad_data = 1;                     /* 5: data CRC error */
        s[5].bad_id = 1;                       /* 6: ID CRC error */
        s[6].no_dam = 1;                       /* 7: no data field */
        build(0, m, s, 8);
        sec_t l[4] = {
            { .track = 1, .sector = 1, .lcode = 1, .len = 256 },
            { .track = 1, .sector = 2, .lcode = 1, .len = 256, .bad_data = 1 },
            { .track = 1, .sector = 3, .lcode = 1, .len = 256, .dam = 0xF8 },
            { .track = 1, .sector = 4, .lcode = 1, .len = 256, .dam = 0xF8, .bad_data = 1 },
        };
        build(1, m, l, 4);
        reset_all(2793, m);

        int st = read_sector(1, 0x80);
        CHECKEQ(st, 0x00); CHECK(data_ok(0, 1, 128));
        if (!data_ok(0, 1, 128)) printf("  (%s read sector 1: %d bytes)\n", name, host_n);
        st = read_sector(8, 0x88);
        CHECKEQ(st, 0x00); CHECK(data_ok(0, 8, 128));
        /* record type (bit 5): F8/F9 deleted, FA/FB data; the 1050 sends the status inverted (HRM t.54) */
        st = read_sector(2, 0x80); CHECKEQ(st, 0x20); CHECKEQ((uint8_t)~st, 0xDF); CHECK(data_ok(0, 2, 128));
        st = read_sector(3, 0x80); CHECKEQ(st, 0x20);
        st = read_sector(4, 0x80); CHECKEQ(st, 0x00);
        st = read_sector(5, 0x80); CHECKEQ(st, 0x08); CHECKEQ((uint8_t)~st, 0xF7);
        /* the ID with a CRC error is never taken: RNF with CRC (p.142 S3: "an error ... in ID fields") */
        F.sr = 6; host = 1; host_n = 0; command(0x80);
        run_count_index(3000000);
        CHECKEQ(index_edges, 5);
        CHECKEQ(status(), 0x18);
        CHECKEQ(host_n, 0);
        st = read_sector(7, 0x80); CHECKEQ(st, 0x10);     /* no data mark in time: RNF */
        st = read_sector(30, 0x80); CHECKEQ(st, 0x10);

        /* long sectors (256 bytes) read by a host that takes 128 and waits for INTRQ (HRM 10.16) */
        seek_to(1);
        static const uint8_t want[4] = { 0xF9, 0xF1, 0xD9, 0xD1 };
        for (int k = 0; k < 4; k++) {
            host_limit = 128;
            st = read_sector(k + 1, 0x80);
            host_limit = 1 << 30;
            CHECKEQ((uint8_t)~st, want[k]);
        }
        /* multi-sector: 1..4 then the sector register passes the last one: RNF */
        seek_to(1);
        F.sr = 1; host = 1; host_n = 0; command(0x90);
        run_to_intrq(10000000); run(100);
        st = status();
        CHECKEQ(st, 0x08);                    /* sector 2's CRC error ends it (p.133) */
        CHECKEQ(host_n, 512);
        CHECKEQ(F.sr, 2);
        build(2, m, (sec_t[]){ { .track = 2, .sector = 1, .len = 128 }, { .track = 2, .sector = 2, .len = 128 },
                               { .track = 2, .sector = 3, .len = 128 } }, 3);
        seek_to(2);
        F.sr = 1; host = 1; host_n = 0; command(0x90);
        run_count_index(10000000); run(100);
        CHECKEQ(status(), 0x10);
        CHECKEQ(host_n, 384);
        CHECKEQ(F.sr, 4);
        for (int k = 0; k < 3; k++) {
            bool ok = true;
            for (int i = 0; i < 128; i++) if (hbuf[k * 128 + i] != pattern(2, k + 1, i)) ok = false;
            CHECK(ok);
        }

        /* lost data: nobody reads */
        seek_to(0);
        F.sr = 1; host = 0; command(0x80);
        run_to_intrq(3000000);
        CHECKEQ(status(), 0x06);

        /* E: 30000 cycles before the search (15 ms at 2 MHz, p.128) */
        F.sr = 1; host = 1; host_n = 0; command(0x84);
        long long s0 = cyc;
        while (!F.drq && cyc - s0 < 3000000) cycle();
        CHECK(cyc - s0 > 30000);
        run_to_intrq(3000000); run(100);
        CHECKEQ(status(), 0); CHECK(data_ok(0, 1, 128));

        /* not ready: the command ends at once with INTRQ */
        IN.ready = false;
        F.sr = 1; command(0x80);
        long long t = run_to_intrq(100000);
        CHECKEQ(t, m ? 12 : 24);
        CHECKEQ(status(), 0x80);
        IN.ready = true;

        /* HLT low: the chip waits (p.131) */
        IN.hlt = false;
        F.sr = 1; host = 1; host_n = 0; command(0x80);
        run(400000);
        CHECK(!F.intrq); CHECKEQ(host_n, 0);
        IN.hlt = true;
        run_to_intrq(3000000);
        run(100);
        CHECKEQ(status(), 0);
        CHECK(F.tg43 == 0);
    }
}

static void test_side_and_length(void) {
    sec_t s[3] = { { .track = 0, .side = 0, .sector = 1, .len = 128 },
                   { .track = 0, .side = 1, .sector = 2, .len = 128 },
                   { .track = 0, .side = 0, .sector = 3, .lcode = 3, .len = 128 } };
    build(0, true, s, 3);
    /* 2793: C = bit 1, S = bit 3 */
    reset_all(2793, true);
    CHECKEQ(read_sector(1, 0x82), 0x00);              /* compare side 0: matches */
    CHECKEQ(read_sector(1, 0x8A), 0x10);              /* compare side 1: RNF */
    CHECKEQ(read_sector(2, 0x8A), 0x00);
    CHECKEQ(read_sector(2, 0x88), 0x00);              /* no compare */
    /* the 1050's commands (HRM 10.8): $80/$82 before rev L, $88 from rev L */
    CHECKEQ(read_sector(1, 0x88), 0x00); CHECK(data_ok(0, 1, 128));
    /* 2797: bit 1 is U (SSO), bit 3 is L (length table) */
    reset_all(2797, true);
    CHECKEQ(read_sector(1, 0x88), 0x00); CHECK(data_ok(0, 1, 128)); CHECK(!F.sso);
    CHECKEQ(read_sector(1, 0x82), 0x10); CHECK(F.sso);    /* SSO = 1 against side 0 */
    CHECKEQ(read_sector(2, 0x8A), 0x00); CHECK(F.sso);
    /* L = 0: code 00 is 256 bytes; a 128 byte sector reads long with a CRC error */
    int st = read_sector(1, 0x80);
    CHECKEQ(host_n, 256);
    CHECKEQ(st & 0x08, 0x08);
    /* L = 0: code 11 is 128 */
    CHECKEQ(read_sector(3, 0x80), 0x00); CHECKEQ(host_n, 128);
    CHECKEQ(read_sector(2, 0x8A), 0x00); CHECK(F.sso);
    CHECKEQ(wd279x_sector_length(&F, 0x80, 0), 256);
    CHECKEQ(wd279x_sector_length(&F, 0x88, 0), 128);
    CHECKEQ(wd279x_sector_length(&F, 0x80, 2), 1024);
    /* Type I leaves SSO alone (p.130 exceptions) */
    command(0x03); run_to_intrq(1000);
    CHECK(F.sso);
}

static void test_density_switch(void) {
    standard(0, false, 18);
    reset_all(2793, true);                  /* /DDEN low: MFM */
    CHECKEQ(read_sector(3, 0x88), 0x10);
    IN.mfm = false;                         /* the firmware switches /DDEN (1050: RIOT PA5) */
    CHECKEQ(read_sector(3, 0x88), 0x00); CHECK(data_ok(0, 3, 128));
    standard(0, true, 26);
    CHECKEQ(read_sector(3, 0x88), 0x10);
    IN.mfm = true;
    CHECKEQ(read_sector(20, 0x88), 0x00); CHECK(data_ok(0, 20, 128));
}

static void write_sector(int sec, uint8_t cmd, int len) {
    F.sr = (uint8_t)sec;
    for (int i = 0; i < len; i++) hbuf[i] = (uint8_t)(0xC3 ^ (i * 5) ^ sec);
    host = 2; host_n = 0; host_len = len;
    command(cmd);
    run_to_intrq(3000000);
    run(100);
    host = 0;
}

static void test_write_sector(void) {
    for (int m = 0; m < 2; m++) {
        standard(0, m, m ? 26 : 18);
        reset_all(2793, m);
        long long s = cyc;
        int wg_rise = -1;
        F.sr = 3;
        for (int i = 0; i < 128; i++) hbuf[i] = (uint8_t)(0xC3 ^ (i * 5) ^ 3);
        host = 2; host_n = 0; host_len = 128;
        command(0xA8);
        while (!F.intrq && cyc - s < 3000000) { cycle(); if (F.wg && wg_rise < 0) wg_rise = (int)(cyc - s); }
        run(100);
        host = 0;
        CHECKEQ(status(), 0x00);
        CHECK(wg_rise > 0);
        /* what went out: 6 or 12 bytes of 00, the data mark, the data, the CRC, FF (p.133) */
        double cell = m ? 2000 : 4000;
        to_cells(wp, nwp, cell);
        int z = m ? 12 : 6, at = 0;
        bool zeros = true;
        for (int i = 0; i < z; i++) if (cbyte(16 * i, 1) != 0x00 || cbyte(16 * i, 0) != (m ? 0xFF : 0xFF)) zeros = false;
        CHECK(zeros);
        at = 16 * z;
        uint16_t c = 0xFFFF;
        if (m) {
            for (int i = 0; i < 3; i++) {
                uint16_t raw = 0;
                for (int k = 0; k < 16; k++) raw = (uint16_t)(raw << 1 | dcell[at + k]);
                CHECKEQ(raw, 0x4489);          /* A1 with the clock between bits 4 and 5 missing */
                c = crc16(c, 0xA1);
                at += 16;
            }
        } else {
            CHECKEQ(cbyte(at, 0), 0xC7);       /* FM data mark: clock C7 */
        }
        CHECKEQ(cbyte(at, 1), 0xFB);
        c = crc16(c, 0xFB);
        at += 16;
        bool data = true;
        for (int i = 0; i < 128; i++) { uint8_t b = cbyte(at, 1); if (b != hbuf[i]) data = false; c = crc16(c, b); at += 16; }
        CHECK(data);
        CHECKEQ(cbyte(at, 1), c >> 8); at += 16;
        CHECKEQ(cbyte(at, 1), c & 0xFF); at += 16;
        CHECKEQ(cbyte(at, 1), 0xFF);
        CHECKEQ(nwp > 0 ? 1 : 0, 1);
        /* the WD pulses are on the cell grid: MFM 2 us, FM 4 us at 1 MHz CLK */
        bool grid = true;
        for (int i = 1; i < nwp; i++) { double d = fmod(wp[i] - wp[0], cell); if (d > 1 && d < cell - 1) grid = false; }
        CHECK(grid);
        /* read back through the PLL; neighbours intact */
        CHECKEQ(read_sector(3, 0x88), 0x00);
        bool back = host_n == 128;
        for (int i = 0; i < 128 && back; i++) if (hbuf[i] != (uint8_t)(0xC3 ^ (i * 5) ^ 3)) back = false;
        CHECK(back);
        CHECKEQ(read_sector(2, 0x88), 0x00); CHECK(data_ok(0, 2, 128));
        CHECKEQ(read_sector(4, 0x88), 0x00); CHECK(data_ok(0, 4, 128));
        /* deleted data mark (a0 = 1), read back with bit 5 */
        write_sector(5, 0xA9, 128);
        CHECKEQ(status(), 0x00);
        CHECKEQ(read_sector(5, 0x88), 0x20);
        /* first DRQ not served: Lost Data, WG never on */
        F.sr = 6; host = 0; nwp = 0;
        int wg_seen = 0;
        command(0xA8);
        s = cyc;
        while (!F.intrq && cyc - s < 3000000) { cycle(); if (F.wg) wg_seen = 1; }
        CHECKEQ(status(), 0x06);
        CHECKEQ(wg_seen, 0);
        CHECKEQ(read_sector(6, 0x88), 0x00); CHECK(data_ok(0, 6, 128));
        /* served for 10 bytes only: zeros follow, Lost Data, the CRC covers what was written */
        F.sr = 7;
        for (int i = 0; i < 128; i++) hbuf[i] = (uint8_t)(i + 1);
        host = 2; host_n = 0; host_len = 128; host_limit = 10;
        command(0xA8); run_to_intrq(3000000); run(100);
        host_limit = 1 << 30; host = 0;
        CHECKEQ(status(), 0x06);              /* Lost Data; DRQ still up for the unserved byte */
        CHECKEQ(read_sector(7, 0x88), 0x00);
        bool zf = true;
        for (int i = 0; i < 128; i++) if (hbuf[i] != (i < 10 ? i + 1 : 0)) zf = false;
        CHECK(zf);
        /* write protect: at once (p.126), no WG */
        IN.wprt = true;
        F.sr = 8; host = 2; host_n = 0;
        command(0xA8);
        long long t = run_to_intrq(100000);
        CHECKEQ(status(), 0x40);
        CHECK(t < 200);
        IN.wprt = false;
        /* multi-sector write 9-10, then RNF past the last sector */
        int last = m ? 26 : 18;
        F.sr = (uint8_t)(last - 1);
        for (int i = 0; i < 256; i++) hbuf[i] = (uint8_t)(0x5A + i);
        host = 2; host_n = 0; host_len = 256;
        command(0xB8); run_to_intrq(10000000); run(100); host = 0;
        CHECKEQ(status(), 0x10);
        CHECKEQ(read_sector(last - 1, 0x88), 0); CHECKEQ(hbuf[0], 0x5A);
        CHECKEQ(read_sector(last, 0x88), 0); CHECKEQ(hbuf[0], (uint8_t)(0x5A + 128));
    }
}

/* ---- Type III ---- */

static void test_read_address(void) {
    for (int m = 0; m < 2; m++) {
        sec_t s[2] = { { .track = 9, .side = 1, .sector = 4, .lcode = 2, .len = 128 },
                       { .track = 9, .side = 0, .sector = 5, .len = 128, .bad_id = 1 } };
        build(9, m, s, 2);
        reset_all(2793, m);
        seek_to(9); F.tr = 0;
        host = 1; host_n = 0;
        command(0xC0);
        run_to_intrq(3000000); run(50);
        CHECKEQ(status(), 0x00);
        CHECKEQ(host_n, 6);
        uint16_t c = 0xFFFF;
        if (m) for (int i = 0; i < 3; i++) c = crc16(c, 0xA1);
        uint8_t id[5] = { 0xFE, 9, 1, 4, 2 };
        for (int i = 0; i < 5; i++) c = crc16(c, id[i]);
        CHECKEQ(hbuf[0], 9); CHECKEQ(hbuf[1], 1); CHECKEQ(hbuf[2], 4); CHECKEQ(hbuf[3], 2);
        CHECKEQ(hbuf[4], c >> 8); CHECKEQ(hbuf[5], c & 0xFF);
        CHECKEQ(F.sr, 9);                  /* the track address goes to the sector register */
        CHECKEQ(F.tr, 0);
        /* the next ID has a CRC error */
        host_n = 0; command(0xC0); run_to_intrq(3000000); run(50);
        CHECKEQ(status(), 0x08);
        CHECKEQ(hbuf[2], 5);
        /* no ID at all: RNF after 6 index holes (p.136 chart) */
        trk[20].n = 0;
        seek_to(20);
        command(0xC0);
        run_count_index(4000000);
        CHECKEQ(index_edges, 6);
        /* RNF; S3 is not reset by Read Address (p.135 chart: bits 2, 4, 5), so the last ID's CRC
         * error still shows */
        CHECKEQ(status(), 0x18);
    }
}

static void test_read_track(void) {
    for (int m = 0; m < 2; m++) {
        standard(0, m, 4);
        reset_all(2793, m);
        /* start while the index hole is under the sensor: reading waits for the next leading edge */
        while (!index_at(now)) cycle();
        host = 1; host_n = 0;
        command(0xE0);
        long long t = run_count_index(4000000);
        run(50);
        CHECKEQ(status() & 0x3D, 0);
        CHECK(t > (long long)(REV_NS / 1000));
        CHECKEQ(index_edges, 2);
        /* a byte for every 16 cells, and one more at each mark that resynchronises off the byte
         * grid (in MFM a C2 pattern also turns up in plain data: the detector is always on, p.134) */
        int expect = (int)(REV_NS / (m ? 32000 : 64000));
        printf("  read track %s: %d bytes for %d byte times\n", m ? "MFM" : "FM", host_n, expect);
        CHECK(host_n > expect - 4 && host_n < expect + 30);
        /* the data of sector 2 is in there, after its (resynchronised) data mark */
        int found = 0;
        for (int i = 0; i + 130 < host_n && !found; i++) {
            if (hbuf[i] != 0xFB) continue;
            bool ok = true;
            for (int k = 0; k < 128; k++) if (hbuf[i + 1 + k] != pattern(0, 2, k)) ok = false;
            if (ok) found = 1;
        }
        CHECK(found);
        if (m) {   /* MFM: the A1 marks come out as A1 */
            int a1 = 0;
            for (int i = 0; i < host_n; i++) if (hbuf[i] == 0xA1) a1++;
            CHECK(a1 >= 24);
        }
        /* nobody reads: Lost Data */
        host = 0;
        command(0xE0);
        run_to_intrq(4000000);
        CHECKEQ(status() & 0x04, 0x04);
    }
}

/* the 1050-like format: SD 18 x 128 FM, ED 26 x 128 MFM, as a Write Track byte stream (p.137) */
static int format_stream(uint8_t *o, bool m, int track, int nsec) {
    int n = 0;
    if (m) {
        for (int i = 0; i < 40; i++) o[n++] = 0x4E;
        for (int k = 0; k < nsec; k++) {
            for (int i = 0; i < 12; i++) o[n++] = 0x00;
            for (int i = 0; i < 3; i++) o[n++] = 0xF5;
            o[n++] = 0xFE; o[n++] = (uint8_t)track; o[n++] = 0; o[n++] = (uint8_t)(k + 1); o[n++] = 0; o[n++] = 0xF7;
            for (int i = 0; i < 22; i++) o[n++] = 0x4E;
            for (int i = 0; i < 12; i++) o[n++] = 0x00;
            for (int i = 0; i < 3; i++) o[n++] = 0xF5;
            o[n++] = 0xFB;
            for (int i = 0; i < 128; i++) o[n++] = fmt_pattern(track, k + 1, i);
            o[n++] = 0xF7;
            for (int i = 0; i < 24; i++) o[n++] = 0x4E;
        }
        for (int i = 0; i < 1200; i++) o[n++] = 0x4E;
    } else {
        for (int i = 0; i < 10; i++) o[n++] = 0xFF;
        for (int i = 0; i < 6; i++) o[n++] = 0x00;
        o[n++] = 0xFC;                                      /* index mark, clock D7 */
        for (int i = 0; i < 6; i++) o[n++] = 0xFF;
        for (int k = 0; k < nsec; k++) {
            for (int i = 0; i < 6; i++) o[n++] = 0x00;
            o[n++] = 0xFE; o[n++] = (uint8_t)track; o[n++] = 0; o[n++] = (uint8_t)(k + 1); o[n++] = 0; o[n++] = 0xF7;
            for (int i = 0; i < 11; i++) o[n++] = 0xFF;
            for (int i = 0; i < 6; i++) o[n++] = 0x00;
            o[n++] = 0xFB;
            for (int i = 0; i < 128; i++) o[n++] = fmt_pattern(track, k + 1, i);
            o[n++] = 0xF7;
            for (int i = 0; i < 15; i++) o[n++] = 0xFF;
        }
        for (int i = 0; i < 600; i++) o[n++] = 0xFF;
    }
    return n;
}

static void test_write_track(void) {
    static uint8_t stream[8192];
    for (int m = 0; m < 2; m++) {
        int nsec = m ? 26 : 18;
        trk[3].n = 0;
        reset_all(2793, m);
        seek_to(3);
        int n = format_stream(stream, m, 3, nsec);
        memcpy(hbuf, stream, (size_t)n);
        host = 2; host_n = 0; host_len = n;
        command(0xF0);
        long long t = run_count_index(4000000);
        run(100); host = 0;
        CHECKEQ(status() & 0x7D, 0);
        CHECK(t > (long long)(REV_NS / 1000));
        /* the written cells: decode the first bytes */
        double cell = m ? 2000 : 4000;
        to_cells(wp, nwp, cell);
        if (m) {
            /* 40 x 4E, 12 x 00, then F5 F5 F5 as A1 with the missing clock (raw 4489) */
            int at = 52 * 16;
            for (int i = 0; i < 3; i++) {
                uint16_t raw = 0;
                for (int k = 0; k < 16; k++) raw = (uint16_t)(raw << 1 | dcell[at + 16 * i + k]);
                CHECKEQ(raw, 0x4489);
            }
            CHECKEQ(cbyte(at + 48, 1), 0xFE);
        } else {
            CHECKEQ(cbyte(16 * 16, 1), 0xFC); CHECKEQ(cbyte(16 * 16, 0), 0xD7);   /* index mark */
            CHECKEQ(cbyte(16 * 29, 1), 0xFE); CHECKEQ(cbyte(16 * 29, 0), 0xC7);   /* ID mark */
            CHECKEQ(cbyte(16 * 30, 0), 0xFF);
        }
        /* every sector reads back through the PLL, and Read Address sees the IDs */
        int good = 0;
        for (int k = 1; k <= nsec; k++) {
            int st = read_sector(k, 0x88);
            bool d = host_n == 128;
            for (int i = 0; i < 128 && d; i++) if (hbuf[i] != fmt_pattern(3, k, i)) d = false;
            if (st == 0 && d) good++;
            else printf("  formatted %s sector %d: status %02X, %d bytes\n", m ? "MFM" : "FM", k, st, host_n);
        }
        CHECKEQ(good, nsec);
        host = 1; host_n = 0; command(0xC0); run_to_intrq(3000000); run(50);
        CHECKEQ(status(), 0); CHECKEQ(hbuf[0], 3);

        /* the first byte not loaded within 3 byte times: Lost Data, nothing written */
        host = 0; nwp = 0;
        command(0xF0);
        t = run_to_intrq(100000);
        CHECKEQ(status() & 0x07, 0x06);
        CHECKEQ(t, (m ? 12 : 24) + 1 + 3 * (m ? 32 : 64));   /* sync, HLT sampled, 3 bytes */
        CHECKEQ(nwp, 0);
        /* with E: the 15 ms delay (30000 cycles) comes before HLT and the 3 byte times */
        command(0xF4);
        t = run_to_intrq(100000);
        CHECKEQ(status() & 0x07, 0x06);
        CHECKEQ(t, (m ? 12 : 24) + 30000 + 1 + 3 * (m ? 32 : 64));
        /* write protected */
        IN.wprt = true;
        command(0xF0);
        run_to_intrq(100000);
        CHECKEQ(status() & 0x40, 0x40);
        IN.wprt = false;
    }
    /* back-to-back F7 (HRM 10.8): FB F7 F7 F7 writes FB BF 84 F7 9F F8, clocks C7 FF FF FF FF FF */
    reset_all(2793, false);
    seek_to(4);
    static const uint8_t seq[] = { 0x00, 0xFB, 0xF7, 0xF7, 0xF7, 0xFF };
    for (int i = 0; i < 3300; i++) hbuf[i] = i < 6 ? seq[i] : 0xFF;
    host = 2; host_n = 0; host_len = 3300;
    command(0xF0); run_to_intrq(4000000); run(50); host = 0;
    to_cells(wp, nwp, 4000);
    static const uint8_t d[6] = { 0xFB, 0xBF, 0x84, 0xF7, 0x9F, 0xF8 }, c[6] = { 0xC7, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    for (int i = 0; i < 6; i++) { CHECKEQ(cbyte(16 * (i + 1), 1), d[i]); CHECKEQ(cbyte(16 * (i + 1), 0), c[i]); }
}

/* ---- Type IV ---- */

static void test_force_interrupt(void) {
    standard(0, true, 26);
    reset_all(2793, true);
    /* D0 on a busy read: ends it, no INTRQ, the rest of the status kept */
    F.sr = 40; command(0x88);
    run(200000);
    CHECK(F.status & 1);
    wd279x_write(&F, 0, 0xD0);
    CHECK(!F.intrq);
    run(1000);
    CHECK(!F.intrq);
    uint8_t st = wd279x_peek(&F, &IN, 0);
    CHECKEQ(st & 1, 0);
    CHECK(!F.type1);                         /* still the read's status */
    /* D0 idle: Type I status, cleared */
    F.status = 0x18;
    wd279x_write(&F, 0, 0xD0);
    CHECK(F.type1);
    CHECKEQ(wd279x_peek(&F, &IN, 0) & 0x18, 0);
    /* D8: INTRQ at once, kept through status reads and a new command, until D0 (p.136) */
    wd279x_write(&F, 0, 0xD8);
    CHECK(F.intrq);
    status(); CHECK(F.intrq);
    wd279x_write(&F, 0, 0x03); run_to_intrq(1000); CHECK(F.intrq);
    status(); CHECK(F.intrq);
    wd279x_write(&F, 0, 0xD0);
    CHECK(F.intrq);
    status(); CHECK(!F.intrq);
    /* D4: every index pulse */
    while (index_at(now)) cycle();
    wd279x_write(&F, 0, 0xD4);
    CHECK(!F.intrq);
    while (!index_at(now - 2 * half)) cycle();
    run(2);
    CHECK(F.intrq);
    status(); CHECK(!F.intrq);
    while (index_at(now - 2 * half)) cycle();
    while (!index_at(now - 2 * half)) cycle();
    run(2);
    if (!F.intrq) printf("  D4: cond %d op %d ip %d ipprev %d hold %d\n", F.irq_cond, F.op, IN.ip, F.ip_prev, F.intrq_hold);
    CHECK(F.intrq);
    status();
    /* D1: not ready to ready; D2: ready to not ready */
    wd279x_write(&F, 0, 0xD1); status();
    IN.ready = false; run(5); CHECK(!F.intrq);
    IN.ready = true; run(5); CHECK(F.intrq);
    status();
    wd279x_write(&F, 0, 0xD2); status();
    IN.ready = false; run(5); CHECK(F.intrq);
    status();
    IN.ready = true; run(5); CHECK(!F.intrq);
    wd279x_write(&F, 0, 0xD0); status();
    /* force interrupt during a write: WG drops */
    F.sr = 2; host = 2; host_n = 0; host_len = 128;
    command(0xA8);
    long long s = cyc;
    while (!F.wg && cyc - s < 3000000) cycle();
    CHECK(F.wg);
    run(100);
    wd279x_write(&F, 0, 0xD0);
    run(2);
    CHECK(!F.wg);
    host = 0;
}

/* ---- timing of the status after a command ---- */

static void test_sync_delay(void) {
    for (int m = 0; m < 2; m++) {
        reset_all(2793, m);
        IN.ready = true;
        wd279x_write(&F, 3, 5);
        command(0x13);                        /* seek 0 -> 5 at 30 ms */
        int sync = m ? 12 : 24;
        run(sync - 1);
        CHECKEQ(wd279x_peek(&F, &IN, 0) & 1, 0);  /* busy not yet valid (p.136: 6/12 us at 2 MHz) */
        run(1);
        CHECKEQ(wd279x_peek(&F, &IN, 0) & 1, 1);
    }
}

/* ---- the PLL ---- */

static int read_all(int pt, int n, uint8_t cmd) {   /* sectors read with good status and data */
    int good = 0;
    seek_to(pt);
    for (int k = 1; k <= n; k++) if (read_sector(k, cmd) == 0 && data_ok(pt, k, 128)) good++;
    return good;
}

static void test_pll(void) {
    for (int m = 0; m < 2; m++) {
        int n = m ? 26 : 18;
        standard(0, m, n);
        /* adjusted: nominal, 10 % off speed either way, jitter */
        reset_all(2793, m);
        CHECKEQ(read_all(0, n, 0x88), n);
        speed = 0.90; cursor(now); CHECKEQ(read_all(0, 4, 0x88), 4);
        speed = 1.10; cursor(now); CHECKEQ(read_all(0, 4, 0x88), 4);
        speed = 1.0; jitter_ns = m ? 150 : 300; cursor(now);
        CHECKEQ(read_all(0, 6, 0x88), 6);
        jitter_ns = 0;
        /* the VCO centre (C36) 10 % off: within the capture range at nominal speed */
        F.an.vco_hz = 3.6e6; CHECKEQ(read_all(0, 4, 0x88), 4);
        F.an.vco_hz = 4.4e6; CHECKEQ(read_all(0, 4, 0x88), 4);
        /* a quarter off: the VCO cannot swing to the data rate (+-25 %, p.140): nothing reads */
        F.an.vco_hz = 3.0e6; CHECKEQ(read_all(0, 2, 0x88), 0);
        CHECKEQ(read_sector(1, 0x88), 0x10);
        F.an.vco_hz = 5.4e6; CHECKEQ(read_all(0, 2, 0x88), 0);
        F.an.vco_hz = 4.0e6;
        /* no integral path (the PUMP filter capacitor open): 5 % off speed is not followed;
         * the adjusted loop follows it */
        speed = 1.05; cursor(now);
        F.an.loop_gain = 0; CHECKEQ(read_all(0, 3, 0x88), 0);
        F.an.loop_gain = 1; CHECKEQ(read_all(0, 3, 0x88), 3);
        speed = 1.0; cursor(now);
    }
    /* MFM: a VCO 10 % slow reads a disk at speed but not one 5 % fast (the margin is gone); the
     * adjusted chip reads it */
    standard(0, true, 26);
    reset_all(2793, true);
    F.an.vco_hz = 3.6e6;
    speed = 1.05; cursor(now);
    CHECKEQ(read_all(0, 3, 0x88), 0);
    F.an.vco_hz = 4.0e6;
    CHECKEQ(read_all(0, 3, 0x88), 3);
    speed = 1.0; cursor(now);
    /* RPW off its adjustment (1/8 of the read clock: 500 ns MFM, 1000 ns FM) locks the pulses off
     * the window centre: with jitter, sectors fail that the adjusted chip reads */
    for (int m = 0; m < 2; m++) {
        standard(0, m, m ? 26 : 18);
        int good[3];
        static const double rpw[3] = { 500, 150, 1100 };
        for (int k = 0; k < 3; k++) {
            reset_all(2793, m);
            F.an.rpw_ns = rpw[k];
            jitter_ns = m ? 250 : 400; rng = 777; cursor(now);
            good[k] = read_all(0, 12, 0x88);
        }
        printf("  %s, %.0f ns rms jitter: RPW 500 ns reads %d of 12, 150 ns %d, 1100 ns %d\n",
               m ? "MFM" : "FM", jitter_ns, good[0], good[1], good[2]);
        CHECKEQ(good[0], 12);
        CHECK(good[2] < good[0]);
        if (m) CHECK(good[1] < good[0]);
        jitter_ns = 0;
    }
    /* TEST low: DIRC carries RCLK = VCO / 16 (MFM, 5/8 low): 250 kHz adjusted (p.142 step 7) */
    for (int k = 0; k < 2; k++) {
        reset_all(2793, true);
        disk_in = 0;
        F.an.vco_hz = k ? 3.6e6 : 4.0e6;
        IN.test = true;
        int tog = 0; bool p = F.pin_dirc;
        for (int i = 0; i < 10000; i++) { cycle(); if (F.pin_dirc != p) tog++; p = F.pin_dirc; }
        double khz = tog / 2.0 / 10.0;
        if (fabs(khz - (k ? 225 : 250)) >= 2) printf("  DIRC in TEST mode: %.1f kHz\n", khz);
        CHECK(fabs(khz - (k ? 225 : 250)) < 2);
        CHECK(!F.pin_wg);
        IN.test = false;
    }
    /* /MR released with /TEST low selects the external VCO (p.128); with nothing on pin 26 there
     * is no read clock and nothing reads. Released with /TEST high: the internal VCO again. */
    standard(0, true, 26);
    reset_all(2793, true);
    IN.test = true; IN.mr = true; run(60); IN.mr = false; run(2); IN.test = false;
    run_to_intrq(100000);
    CHECKEQ(read_sector(1, 0x88), 0x10);
    IN.mr = true; run(60); IN.mr = false;
    run_to_intrq(100000);
    CHECKEQ(read_sector(1, 0x88), 0x00);
    /* PUMP: a pulse early in its window pumps up */
    reset_all(2793, true);
    disk_in = 0;
    for (int i = 0; i < 100; i++) {
        cycle();
        double into = F.t_ns - (F.win_end - F.win_len);
        if (into >= 0 && into < 900) break;   /* the first half of the window */
    }
    wd279x_raw_read(&F, F.t_ns);
    edge(true, F.t_ns + 1);
    CHECKEQ(F.pump, 1);
}

static void test_precomp(void) {
    standard(0, true, 26);
    for (int pass = 0; pass < 3; pass++) {   /* 0: ENP low; 1: ENP high, MFM; 2: ENP high, FM */
        bool m = pass < 2;
        if (!m) standard(0, false, 18);
        reset_all(2793, m);
        IN.enp = pass > 0;
        F.an.precomp_ns = 200;
        write_sector(3, 0xA8, 128);
        CHECKEQ(status(), 0);
        double cell = m ? 2000 : 4000;
        int early = 0, late = 0, on = 0, other = 0;
        /* the grid from the zeros at the start (the second pulse onwards is nominal there) */
        double ref = wp[2];
        for (int i = 0; i < nwp; i++) {
            double r = fmod(wp[i] - ref + 100 * cell, cell);
            if (r > cell / 2) r -= cell;
            if (fabs(r) < 1) on++;
            else if (fabs(r + 200) < 1) early++;
            else if (fabs(r - 200) < 1) late++;
            else other++;
        }
        CHECKEQ(other, 0);
        if (pass == 1) { CHECK(early > 50); CHECK(late > 50); }
        else { CHECKEQ(early, 0); CHECKEQ(late, 0); }
        /* WD pulse width on the pin: MFM half a cycle, FM a cycle (Twp, p.140, doubled at 1 MHz);
         * with precompensation three times its value (p.126): 600 ns, a half cycle at 1 MHz */
        CHECKEQ(wd_width, pass == 2 ? 2 : 1);
        /* reads back */
        CHECKEQ(read_sector(3, 0x88), 0);
        CHECKEQ(hbuf[0], (uint8_t)(0xC3 ^ 3));
        CHECK(on > 0);
    }
    /* 300 ns: 900 ns wide, two half cycles on the pin; moved 300 ns */
    standard(0, true, 26);
    reset_all(2793, true);
    IN.enp = true;
    F.an.precomp_ns = 300;
    write_sector(3, 0xA8, 128);
    CHECKEQ(status(), 0);
    CHECKEQ(wd_width, 2);
    int moved = 0;
    for (int i = 0; i < nwp; i++) { double r = fmod(wp[i] - wp[2] + 200000.0, 2000.0); if (fabs(r - 300) < 1 || fabs(r - 1700) < 1) moved++; }
    CHECK(moved > 50);
    CHECKEQ(read_sector(3, 0x88), 0);
}

/* ---- the block at its pins ---- */

static block_t *B;
static port_t *P(void) { return &B->ports[0]; }
static void pset(int pin, int v) { P()->in[pin] = DRV_BIT(v); }
static int pout(int pin) { return DRV_LEVEL(P()->out[pin]); }
static void bsettle(double t) { B->now = (ps_t)llround(t * 1000.0); B->cls->settle(B); }

static double bt;          /* block time, ns */
static int bclk;

static void bk_fresh(const char *part) {
    if (B) B->cls->destroy(B);
    B = wd279x_create();
    if (part) CHECK(B->cls->set(B, "part", part) == NULL);
    for (int i = 1; i <= 40; i++) P()->in[i] = DRV_PULLUP;
    P()->in[WD279X_P_VCC] = DRIVE(S_SUPPLY, 1);
    P()->in[WD279X_P_GND] = DRIVE(S_SUPPLY, 0);
    pset(WD279X_P_CS, 1); pset(WD279X_P_RE, 1); pset(WD279X_P_WE, 1); pset(WD279X_P_MR, 1);
    pset(WD279X_P_READY, 1); pset(WD279X_P_HLT, 1); pset(WD279X_P_DDEN, 0); pset(WD279X_P_58, 0);
    pset(WD279X_P_RAWRD, 1); pset(WD279X_P_IP, 1); pset(WD279X_P_TR00, 1); pset(WD279X_P_CLK, 0);
    pset(WD279X_P_ENP, 0);
    bt = 1000; bclk = 0;
    head = 0; disk_in = 1; speed = 1.0; jitter_ns = 0;
    cursor(bt);
    bsettle(bt);
}

static uint8_t bus(int part_inv, int reg, int write, uint8_t v) {
    pset(WD279X_P_A0, reg & 1); pset(WD279X_P_A1, reg >> 1 & 1);
    pset(WD279X_P_CS, 0); bsettle(bt);
    uint8_t r = 0;
    if (write) {
        uint8_t x = part_inv ? (uint8_t)~v : v;
        for (int i = 0; i < 8; i++) pset(WD279X_P_DAL0 + i, x >> i & 1);
        pset(WD279X_P_WE, 0); bsettle(bt);
        pset(WD279X_P_WE, 1); bsettle(bt);
        for (int i = 0; i < 8; i++) P()->in[WD279X_P_DAL0 + i] = DRV_Z;
    } else {
        pset(WD279X_P_RE, 0); bsettle(bt);
        for (int i = 0; i < 8; i++) r |= (uint8_t)(pout(WD279X_P_DAL0 + i) << i);
        CHECKEQ(DRV_STRENGTH(P()->out[WD279X_P_DAL0]), S_STRONG);
        pset(WD279X_P_RE, 1); bsettle(bt);
        CHECK(P()->out[WD279X_P_DAL0] == DRV_Z);
        if (part_inv) r = (uint8_t)~r;
    }
    pset(WD279X_P_CS, 1); bsettle(bt);
    return r;
}

/* Runs the block for one CLK cycle (1 MHz): RAW READ pulses (150 ns low) at their times. */
static int bk_steps, bk_step_prev, bk_wd_hi, bk_wd_rise;
static void bk_cycle(void) {
    double end = bt + 1000;
    for (;;) {
        double tp = next_pulse();
        double te = bt + 500 * (bclk ? 1 : 1);
        (void)te;
        double next_clk = (bt - fmod(bt, 500.0)) + 500;
        if (tp < next_clk && tp < end) {
            pset(WD279X_P_IP, !index_at(tp));
            pset(WD279X_P_RAWRD, 0); bsettle(tp);
            pset(WD279X_P_RAWRD, 1); bsettle(tp + 150);
            pulse_taken(tp);
            bt = tp + 150;
            continue;
        }
        if (next_clk > end + 0.5) break;
        bt = next_clk;
        bclk = !bclk;
        pset(WD279X_P_IP, !index_at(bt));
        pset(WD279X_P_TR00, head != 0);
        pset(WD279X_P_CLK, bclk);
        bsettle(bt);
        int st = pout(WD279X_P_STEP);
        if (st && !bk_step_prev) { bk_steps++; head += pout(WD279X_P_DIRC) ? 1 : -1; if (head < 0) head = 0; cursor(bt); }
        bk_step_prev = st;
        if (pout(WD279X_P_WD)) { bk_wd_hi++; } else if (bk_wd_hi) { bk_wd_rise = bk_wd_hi; bk_wd_hi = 0; }
        if (bt >= end - 0.5) break;
    }
}

static void test_block(void) {
    /* the pin list: 40 names in data sheet order */
    static const char *names[40] = { "ENP", "/WE", "/CS", "/RE", "A0", "A1", "DAL0", "DAL1", "DAL2", "DAL3",
        "DAL4", "DAL5", "DAL6", "DAL7", "STEP", "DIRC", "5/8", "RPW", "/MR", "GND", "VCC", "/TEST", "PUMP",
        "CLK", "/ENMF", "VCO", "/RAW_READ", "HLD", "TG43", "WG", "WD", "READY", "WPW", "/TR00", "/IP",
        "/WPRT", "/DDEN", "DRQ", "INTRQ", "HLT" };
    for (int pass = 0; pass < 2; pass++) {
        char buf[600];
        snprintf(buf, sizeof buf, "%s", wd279x_pin_list(pass ? 2797 : 2793));
        int n = 0;
        for (char *tok = strtok(buf, " "); tok; tok = strtok(NULL, " "), n++) {
            char *colon = strchr(tok, ':');
            CHECK(colon != NULL);
            if (!colon || n >= 40) continue;
            *colon = 0;
            const char *want = (pass && n == 24) ? "SSO" : names[n];
            if (strcmp(tok, want)) { printf("FAIL pin %d is %s, expected %s\n", n + 1, tok, want); fails++; }
            checks++;
        }
        CHECKEQ(n, 40);
    }

    bk_fresh(NULL);
    CHECK(!strcmp(B->name, "WD2793"));
    /* registers through the pins, true bus */
    bus(0, 1, 1, 0x27); CHECKEQ(bus(0, 1, 0, 0), 0x27);
    bus(0, 2, 1, 0x81); CHECKEQ(bus(0, 2, 0, 0), 0x81);
    /* 2791: the bus is inverted at the pins, the registers hold true values */
    bk_fresh("2791");
    bus(0, 1, 1, 0x27);
    CHECKEQ(bus(0, 1, 0, 0), 0x27);
    CHECKEQ(bus(1, 1, 0, 0), 0xD8);
    /* /MR: restore through the STEP pin, 30 ms steps; INTRQ; a status read clears it */
    bk_fresh(NULL);
    head = 3; cursor(bt);
    pset(WD279X_P_MR, 0);
    for (int i = 0; i < 60; i++) bk_cycle();
    pset(WD279X_P_MR, 1);
    bk_steps = 0;
    int cycles = 0;
    while (!pout(WD279X_P_INTRQ) && cycles < 200000) { bk_cycle(); cycles++; }
    CHECKEQ(bk_steps, 3);
    CHECKEQ(cycles, 12 + 24 + 3 * 30000);   /* /DDEN low: the MFM sync */
    CHECKEQ(bus(0, 0, 0, 0), 0x04);
    CHECKEQ(pout(WD279X_P_INTRQ), 0);

    /* read a sector through RAW READ pulses at their times, DRQ served through the pins */
    standard(0, true, 26);
    bk_fresh(NULL);
    bus(0, 2, 1, 5);
    bus(0, 0, 1, 0x88);
    int n = 0, ok = 1;
    cycles = 0;
    while (!pout(WD279X_P_INTRQ) && cycles < 1000000) {
        bk_cycle(); cycles++;
        if (pout(WD279X_P_DRQ)) { uint8_t v = bus(0, 3, 0, 0); if (n < 128 && v != pattern(0, 5, n)) ok = 0; n++; }
    }
    CHECKEQ(n, 128); CHECK(ok);
    CHECKEQ(bus(0, 0, 0, 0), 0x00);
    /* write it through WD: one pin pulse per 1 cell, half a cycle wide in MFM */
    bus(0, 2, 1, 6);
    bus(0, 0, 1, 0xA8);
    cycles = 0; n = 0;
    int wg = 0;
    bk_wd_rise = 0;
    while (!pout(WD279X_P_INTRQ) && cycles < 1000000) {
        bk_cycle(); cycles++;
        if (pout(WD279X_P_WG)) wg = 1;
        if (pout(WD279X_P_DRQ)) bus(0, 3, 1, (uint8_t)n++);
    }
    CHECK(wg);
    CHECKEQ(bk_wd_rise, 1);
    CHECKEQ(bus(0, 0, 0, 0), 0x00);
    /* 2797: SSO on pin 25 follows U */
    bk_fresh("2797");
    CHECK(!strcmp(B->name, "WD2797"));
    pset(WD279X_P_READY, 0);
    bus(0, 0, 1, 0x82);
    for (int i = 0; i < 30; i++) bk_cycle();
    CHECKEQ(pout(WD279X_P_SSO), 0);         /* not ready: the command stops before SSO */
    pset(WD279X_P_READY, 1);
    bus(0, 0, 0, 0);
    bus(0, 0, 1, 0x82);
    for (int i = 0; i < 30; i++) bk_cycle();
    CHECKEQ(pout(WD279X_P_SSO), 1);
    bus(0, 0, 1, 0xD0);
    /* 2795: SSO and the inverted bus */
    bk_fresh("2795");
    bus(1, 2, 1, 0x3C);
    CHECKEQ(bus(1, 2, 0, 0), 0x3C);
    CHECKEQ(bus(0, 2, 0, 0), 0xC3);
    bus(1, 0, 1, 0x82);
    for (int i = 0; i < 30; i++) bk_cycle();
    CHECKEQ(pout(WD279X_P_SSO), 1);
    bus(1, 0, 1, 0xD0);
    /* /TEST low: DIRC shows RCLK */
    bk_fresh(NULL);
    disk_in = 0;
    pset(WD279X_P_TEST, 0);
    int tog = 0, p = pout(WD279X_P_DIRC);
    for (int i = 0; i < 4000; i++) { bk_cycle(); if (pout(WD279X_P_DIRC) != p) tog++; p = pout(WD279X_P_DIRC); }
    CHECK(abs(tog - 2000) < 10);
    /* parameters */
    CHECK(B->cls->set(B, "vco_hz", "3600000") == NULL);
    CHECK(B->cls->set(B, "part", "2799") != NULL);
    CHECK(B->cls->set(B, "rpw_ns", "x") != NULL);
    /* no supply: every pin let go */
    P()->in[WD279X_P_VCC] = DRV_Z;
    bsettle(bt);
    int z = 1;
    for (int i = 1; i <= 40; i++) if (P()->out[i] != DRV_Z) z = 0;
    CHECK(z);
    B->cls->destroy(B);
    B = NULL;
}

int main(void) {
    test_registers_and_mr();
    test_type1();
    test_verify_and_head();
    test_read_sector();
    test_side_and_length();
    test_density_switch();
    test_write_sector();
    test_read_address();
    test_read_track();
    test_write_track();
    test_force_interrupt();
    test_sync_delay();
    test_pll();
    test_precomp();
    test_block();
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
