/* wd1772_test.c - the WD1772 block driven at its pins.
 *
 * No drive: /IP, /TR00, /WPRT and /RD held high (nothing plugged in, the pull-ups). Restore with
 * h = 1 gives 255 STEP pulses at the r1r0 rate and ends 24 us + 255 x 3 ms after the command
 * (r1r0 = 11) with TR = 0 and no Seek Error (V = 0), or with Seek Error (V = 1); restore with
 * h = 0 turns MO on and waits for index pulses that never come (busy, no steps, S5 clear),
 * force interrupt D0 ends it without INTRQ, D8 raises INTRQ and holds it until D0; MO stays on
 * with no index pulses.
 *
 * With a drive: a test source plays a 300 rpm track (1.6 M CLK per revolution, the index hole
 * 2 ms) built here from the data sheet's MFM format: gap 4E, 12 x 00, A1 A1 A1 with the missing
 * clock, FE, track 0, side 0, sector 3, length 2 (512), CRC, 22 x 4E, 12 x 00, A1 x 3, FB, 512
 * data bytes, CRC, gap 4E to the end of the revolution. Each 1 cell is a 2 CLK low pulse on /RD.
 * Restore with spin-up and verify, Read Sector (all 512 bytes through DRQ), a sector that is not
 * there (RNF after 5 index pulses), Read Address, a data CRC error, Write Sector (the WD pulses
 * captured and decoded back: 00 x 12, the marks, data, a good CRC, FF), write protect, Seek and
 * Step with their DIRC/STEP counts, force interrupt on index, and MO dropping after 9 idle
 * index pulses.
 *
 * Single density and the WD1770 (the 1986 WD handbook, "HB p. N" = PDF page, as in
 * src/chips/wd1772.h), on a disk surface kept as pulse times in picoseconds, so that the CLK
 * period can be changed under it: 125 ns (8 MHz) or 120 ns (the XF551's 8.333 MHz, 300/288 of
 * 8 MHz). WG/WD write pulses onto the surface and /RD plays them back (0.5 us read pulses,
 * HB p. 46: 0.4-3 us in FM). With /DDEN high: Write Track of an 18 x 128 track in the FM byte
 * rules of HB p. 38/41 (DRQ count, 4 us cells, C7/D7 clocks on the marks, decoded back by the
 * test's own FM decoder), Read Address, Read Sector of all 18, a sector not there (RNF after 5
 * index pulses), Write Sector and read back, a track built by the test's own FM encoder with a
 * bad data CRC, a bad ID CRC and a deleted data mark, and the FM step pulse (8 us) and DIRC lead
 * (48 us). The WD1770 ("model" 1770): step rates 6, 12, 20, 30 ms against the WD1772's 6, 12, 2,
 * 3 ms (HB p. 31). At 8.333 MHz: a track as a 288 rpm drive writes it at 125 kbit/s (cells of
 * 3.84 us at 300 rpm) reads back, Write Track takes 3255 bytes a revolution against 3125 at
 * 8 MHz, the write cells are 3.84 us, and the step and DIRC times are 288/300 of the 8 MHz ones. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "blocks/wd1772/wd1772.h"
#include "links/chip_pins.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static block_t *b;
static port_t *P(void) { return &b->ports[0]; }
static void set(int pin, int v) { P()->in[pin] = DRV_BIT(v); }
static int out(int pin) { return DRV_LEVEL(P()->out[pin]); }
static void settle(void) { b->cls->settle(b); }

/* ---- the test's own MFM and CRC, from the data sheet ---- */

static uint16_t crc16(uint16_t crc, uint8_t v) {
    for (int i = 7; i >= 0; i--) {
        int bit = ((crc >> 15) ^ (v >> i)) & 1;
        crc = (uint16_t)(crc << 1);
        if (bit) crc ^= 0x1021;
    }
    return crc;
}

#define REV_CLKS  1600000            /* 200 ms at 8 MHz */
#define REV_CELLS (REV_CLKS / 16)
#define INDEX_CLKS 16000

static uint8_t cells[REV_CELLS];
static int ncells;
static int last_bit;

static void put_byte(uint8_t v, int missing_after_bit) {
    for (int i = 7; i >= 0; i--) {
        int d = (v >> i) & 1;
        int c = !(last_bit || d);
        if (missing_after_bit >= 0 && i == missing_after_bit) c = 0;   /* clock before bit i */
        cells[ncells++] = (uint8_t)c;
        cells[ncells++] = (uint8_t)d;
        last_bit = d;
    }
}
/* A1 with the clock "between bits 4 and 5" missing, the data sheet counting bit 0 as the first
 * bit sent: the clock cell before the sixth bit sent, data bit 2. */
static void put_a1(void) { put_byte(0xA1, 2); }

static uint8_t sector_data[512];

static void build_track(int bad_data_crc) {
    ncells = 0; last_bit = 0;
    for (int i = 0; i < 60; i++) put_byte(0x4E, -1);
    for (int i = 0; i < 12; i++) put_byte(0x00, -1);
    uint16_t c = 0xFFFF;
    for (int i = 0; i < 3; i++) { put_a1(); c = crc16(c, 0xA1); }
    uint8_t id[5] = { 0xFE, 0, 0, 3, 2 };
    for (int i = 0; i < 5; i++) { put_byte(id[i], -1); c = crc16(c, id[i]); }
    put_byte((uint8_t)(c >> 8), -1); put_byte((uint8_t)c, -1);
    for (int i = 0; i < 22; i++) put_byte(0x4E, -1);
    for (int i = 0; i < 12; i++) put_byte(0x00, -1);
    c = 0xFFFF;
    for (int i = 0; i < 3; i++) { put_a1(); c = crc16(c, 0xA1); }
    put_byte(0xFB, -1); c = crc16(c, 0xFB);
    for (int i = 0; i < 512; i++) { put_byte(sector_data[i], -1); c = crc16(c, sector_data[i]); }
    if (bad_data_crc) c ^= 1;
    put_byte((uint8_t)(c >> 8), -1); put_byte((uint8_t)c, -1);
    while (ncells < REV_CELLS) put_byte(0x4E, -1);
}

/* ---- the bench around the chip ---- */

static uint64_t now;
static int disk;                    /* a drive with a disk is there */
static int tr00_low, wprt_low;
static int steps, step_prev, step_width, step_hi;
static int intrq_rise_valid;
static uint64_t intrq_rise_at;
static int intrq_prev;
static int index_pulses;

/* the host's DRQ service */
static int host_mode;               /* 0 none, 1 read bytes, 2 write bytes */
static uint8_t host_buf[1024];
static int host_n, host_len;

/* captured write */
static uint8_t wcells[2000 * 16];
static int nwcells, wclk;

/* ---- the surface in real time (FM tests) ---- */
#define REV_PS     200000000000ull   /* 300 rpm */
#define INDEX_PS   2000000000ull     /* 2 ms index hole, as above */
#define RDP_PS     500000ull         /* read pulse width */
#define MAXFLUX    80000
static int surf;                     /* the drive plays the surface, not cells[] */
static uint64_t clk_ps = 125000;     /* CLK period */
static uint64_t flux[MAXFLUX], wflux[MAXFLUX];
static int nflux, nwflux, fi;
static uint64_t last_pos, wg_on_ps, wd_prev, wg_prev_s, step_rise_ps;
static int ip_prev_s;
static uint8_t big[8192];            /* the format bytes, or read track */
static int big_n, big_len;

static uint64_t t_ps(void) { return now * clk_ps; }

static int cmp_u64(const void *a, const void *b) {
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return x < y ? -1 : x > y;
}

static int surf_rd(uint64_t pos) {
    if (pos < last_pos) fi = 0;
    last_pos = pos;
    while (fi < nflux && flux[fi] + RDP_PS <= pos) fi++;
    return fi < nflux && flux[fi] <= pos;
}

/* After the CLK edge: what WG/WD put on the surface. The head erases what it passes over. */
static void surf_write(void) {
    uint64_t t = t_ps();
    int wg = out(WD1772_P_WG), wd = out(WD1772_P_WD);
    if (wg && !wg_prev_s) { wg_on_ps = t; nwflux = 0; }
    if (wg && wd && !wd_prev && nwflux < MAXFLUX) wflux[nwflux++] = t % REV_PS;
    if (!wg && wg_prev_s) {
        uint64_t a = wg_on_ps % REV_PS, len = t - wg_on_ps;
        int n = 0;
        for (int i = 0; i < nflux; i++) {
            uint64_t d = (flux[i] + REV_PS - a) % REV_PS;
            if (len < REV_PS && d >= len) flux[n++] = flux[i];
        }
        for (int i = 0; i < nwflux && n < MAXFLUX; i++) flux[n++] = wflux[i];
        nflux = n;
        qsort(flux, (size_t)nflux, sizeof flux[0], cmp_u64);
        fi = 0; last_pos = 0;
    }
    wg_prev_s = wg;
    wd_prev = wd;
}

/* The test's own FM encoder (HB p. 38): 16 cells a byte, clock bit then data bit, a pulse at the
 * start of each cell holding a 1. */
static uint64_t enc_ps, enc_cell;
static void enc_byte(uint8_t v, uint8_t clock) {
    for (int i = 7; i >= 0; i--) {
        if ((clock >> i) & 1) flux[nflux++] = enc_ps;
        enc_ps += enc_cell;
        if ((v >> i) & 1) flux[nflux++] = enc_ps;
        enc_ps += enc_cell;
    }
}

static void bus_write(int reg, uint8_t v) {
    set(WD1772_P_A0, reg & 1); set(WD1772_P_A1, reg >> 1 & 1);
    set(WD1772_P_RW, 0);
    for (int i = 0; i < 8; i++) set(WD1772_P_DAL0 + i, v >> i & 1);
    set(WD1772_P_CS, 0); settle();
    set(WD1772_P_CS, 1); settle();
    set(WD1772_P_RW, 1);
    for (int i = 0; i < 8; i++) P()->in[WD1772_P_DAL0 + i] = DRV_Z;
    settle();
}

static uint8_t bus_read(int reg) {
    set(WD1772_P_A0, reg & 1); set(WD1772_P_A1, reg >> 1 & 1);
    set(WD1772_P_RW, 1);
    set(WD1772_P_CS, 0); settle();
    uint8_t v = 0;
    for (int i = 0; i < 8; i++) v |= (uint8_t)(out(WD1772_P_DAL0 + i) << i);
    CHECK(DRV_STRENGTH(P()->out[WD1772_P_DAL0]) == S_STRONG);
    set(WD1772_P_CS, 1); settle();
    CHECK(P()->out[WD1772_P_DAL0] == DRV_Z);
    return v;
}

static void tick(void) {
    uint64_t pos = now % REV_CLKS;
    int ip = disk && pos < INDEX_CLKS;
    int rd = disk && cells[pos / 16] && (pos % 16) < 2;
    if (surf) {
        uint64_t sp = t_ps() % REV_PS;
        ip = disk && sp < INDEX_PS;
        rd = disk && surf_rd(sp);
        if (ip && !ip_prev_s) index_pulses++;
        ip_prev_s = ip;
    }
    set(WD1772_P_IP, !ip);
    set(WD1772_P_RD, !rd);
    set(WD1772_P_TR00, !tr00_low);
    set(WD1772_P_WPRT, !wprt_low);
    if (!surf && ip && pos == 0) index_pulses++;
    set(WD1772_P_CLK, 0); settle();
    set(WD1772_P_CLK, 1); settle();
    now++;
    if (surf) surf_write();

    int st = out(WD1772_P_STEP);
    if (st && !step_prev) { steps++; step_hi = 0; step_rise_ps = t_ps(); }
    if (st) step_hi++;
    if (!st && step_prev) step_width = step_hi;
    step_prev = st;
    int iq = out(WD1772_P_INTRQ);
    if (iq && !intrq_prev && !intrq_rise_valid) { intrq_rise_valid = 1; intrq_rise_at = now; }
    intrq_prev = iq;

    if (out(WD1772_P_WG)) {
        if (wclk % 16 == 0 && nwcells < (int)sizeof wcells) wcells[nwcells++] = 0;
        if (out(WD1772_P_WD) && nwcells) wcells[nwcells - 1] = 1;
        wclk++;
    } else {
        wclk = 0;
    }

    if (host_mode && out(WD1772_P_DRQ)) {
        if (host_mode == 1) { uint8_t v = bus_read(3); if (host_n < (int)sizeof host_buf) host_buf[host_n++] = v; }
        else if (host_mode == 3) { uint8_t v = big_n < big_len ? big[big_n] : 0xFF; big_n++; bus_write(3, v); }
        else bus_write(3, host_n < host_len ? host_buf[host_n++] : 0);
    }
}

static void run(uint64_t n) { while (n--) tick(); }
/* Runs until INTRQ goes high or the limit passes; returns the CLK cycles it took. */
static uint64_t run_to_intrq(uint64_t limit) {
    uint64_t start = now;
    while (!out(WD1772_P_INTRQ) && now - start < limit) tick();
    return now - start;
}

static void command(uint8_t c) {
    steps = 0; intrq_rise_valid = 0; intrq_prev = out(WD1772_P_INTRQ);
    bus_write(0, c);
}

static void fresh(void) {
    if (b) b->cls->destroy(b);
    b = wd1772_create();
    P()->in[WD1772_P_VCC] = DRIVE(S_SUPPLY, 1);
    P()->in[WD1772_P_GND] = DRIVE(S_SUPPLY, 0);
    set(WD1772_P_CS, 1); set(WD1772_P_RW, 1); set(WD1772_P_MR, 1); set(WD1772_P_DDEN, 0);
    set(WD1772_P_CLK, 0);
    disk = 0; tr00_low = 0; wprt_low = 0; host_mode = 0; now = 0;
    surf = 0; clk_ps = 125000; nflux = 0; fi = 0; last_pos = 0; ip_prev_s = 0; wg_prev_s = 0; wd_prev = 0;
    settle();
}

/* ---- tests ---- */

static void test_pins(void) {
    static const char *names[28] = { "/CS", "R/W", "A0", "A1", "DAL0", "DAL1", "DAL2", "DAL3",
        "DAL4", "DAL5", "DAL6", "DAL7", "/MR", "GND", "VCC", "STEP", "DIRC", "CLK", "/RD", "MO",
        "WG", "WD", "/TR00", "/IP", "/WPRT", "/DDEN", "DRQ", "INTRQ" };
    char buf[512];
    snprintf(buf, sizeof buf, "%s", WD1772_PIN_LIST);
    int n = 0;
    for (char *t = strtok(buf, " "); t; t = strtok(NULL, " "), n++) {
        char *colon = strchr(t, ':');
        CHECK(colon != NULL);
        if (colon) *colon = 0;
        CHECK(n < 28 && strcmp(t, names[n]) == 0);
    }
    CHECK(n == 28);
    fresh();
    CHECK(P()->npins == 28);
    P()->in[WD1772_P_VCC] = DRV_Z; settle();
    for (int i = 1; i <= 28; i++) CHECK(P()->out[i] == DRV_Z);
}

static void test_no_drive(void) {
    fresh();
    /* registers */
    bus_write(1, 0x42); bus_write(2, 0x07); bus_write(3, 0x99);
    CHECK(bus_read(1) == 0x42 && bus_read(2) == 0x07 && bus_read(3) == 0x99);

    /* Restore, h = 1, V = 0, 3 ms: 255 steps out, then INTRQ */
    command(0x0B);
    CHECK(bus_read(0) & 0x01);
    CHECK(out(WD1772_P_MO));
    uint64_t t = run_to_intrq(10000000);
    uint64_t expect = 1 + 192 + 255ull * 24000;   /* starts on the next CLK, DIRC lead, 255 x 3 ms */
    printf("  no drive restore: %d steps, INTRQ after %llu CLK (expected %llu)\n", steps,
           (unsigned long long)t, (unsigned long long)expect);
    CHECK(t == expect);
    CHECK(steps == 255);
    CHECK(step_width == 32);
    CHECK(out(WD1772_P_DIRC) == 0);
    uint8_t s = bus_read(0);
    printf("  status %02X TR %02X\n", s, bus_read(1));
    CHECK(s == 0xA0);                 /* motor on, spin-up done, no seek error, not track 0 */
    CHECK(bus_read(1) == 0 && bus_read(3) == 0);
    CHECK(!out(WD1772_P_INTRQ));      /* the status read cleared it */

    /* Restore with V = 1: the same time, Seek Error */
    command(0x0F);
    t = run_to_intrq(10000000);
    CHECK(t == expect);
    s = bus_read(0);
    CHECK(s == 0xB0);

    /* r1r0 = 00 is 6 ms per step */
    command(0x08);
    t = run_to_intrq(20000000);
    CHECK(steps == 255 && t == 1 + 192 + 255ull * 48000);
    bus_read(0);

    /* MO stays on with no index pulses */
    run(3 * REV_CLKS);
    CHECK(out(WD1772_P_MO));

    /* A new chip: restore with spin-up waits for index pulses that never come */
    fresh();
    command(0x03);
    run(2000000);
    CHECK(out(WD1772_P_MO));
    CHECK(steps == 0);
    s = bus_read(0);
    CHECK(s == 0x81);                 /* motor on, busy, spin-up not done */
    CHECK(!out(WD1772_P_INTRQ));
    command(0xD0);                    /* terminate, no interrupt */
    s = bus_read(0);
    CHECK(!(s & 1));
    CHECK(!out(WD1772_P_INTRQ));
    command(0xD8);                    /* immediate interrupt, held */
    CHECK(out(WD1772_P_INTRQ));
    bus_read(0);
    CHECK(out(WD1772_P_INTRQ));
    command(0xD0);
    bus_read(0);
    CHECK(!out(WD1772_P_INTRQ));

    /* /MR */
    bus_write(2, 9);
    set(WD1772_P_MR, 0); settle(); run(4); set(WD1772_P_MR, 1); settle();
    CHECK(bus_read(2) == 1);
    CHECK(!out(WD1772_P_MO));
}

static void test_disk(void) {
    for (int i = 0; i < 512; i++) sector_data[i] = (uint8_t)(i * 7 + 1);
    build_track(0);
    fresh();
    disk = 1;
    tr00_low = 1;

    /* Restore, spin-up, verify, 6 ms: no steps (head on track 0), 30 ms settle, ID on track 0 */
    run(1000);
    index_pulses = 0;
    command(0x04);
    uint64_t t = run_to_intrq(20ull * REV_CLKS);
    uint8_t s = bus_read(0);
    printf("  restore+verify: %llu CLK, %d index pulses, status %02X\n", (unsigned long long)t, index_pulses, s);
    CHECK(index_pulses >= 6 && t >= 5ull * REV_CLKS && t < 7ull * REV_CLKS + 240000);
    CHECK(steps == 0);
    CHECK((s & 0xFD) == 0xA4);       /* motor, spin-up, track 0 (index bit is live) */

    /* type I status follows /IP live */
    while (now % REV_CLKS != 10) tick();
    CHECK(bus_read(0) & 0x02);
    run(INDEX_CLKS);
    CHECK(!(bus_read(0) & 0x02));

    /* Read Sector 3 */
    bus_write(2, 3);
    host_mode = 1; host_n = 0;
    command(0x80);
    t = run_to_intrq(3ull * REV_CLKS);
    host_mode = 0;
    s = bus_read(0);
    printf("  read sector: %d bytes, status %02X, %llu CLK\n", host_n, s, (unsigned long long)t);
    CHECK(host_n == 512);
    CHECK(memcmp(host_buf, sector_data, 512) == 0);
    if (memcmp(host_buf, sector_data, 512)) for (int i = 0; i < 8; i++) printf("   %d: %02X want %02X\n", i, host_buf[i], sector_data[i]);
    CHECK(s == 0x80);

    /* sector 4 is not there: RNF after 5 index pulses */
    bus_write(2, 4);
    index_pulses = 0;
    command(0x80);
    t = run_to_intrq(8ull * REV_CLKS);
    s = bus_read(0);
    printf("  read missing sector: status %02X after %llu CLK, %d index pulses\n", s, (unsigned long long)t, index_pulses);
    CHECK(s == 0x90);
    CHECK(index_pulses == 5 || index_pulses == 6);
    CHECK(t > 4ull * REV_CLKS && t <= 5ull * REV_CLKS);

    /* Read Address */
    host_mode = 1; host_n = 0;
    command(0xC0);
    run_to_intrq(2ull * REV_CLKS);
    host_mode = 0;
    s = bus_read(0);
    CHECK(host_n == 6);
    CHECK(host_buf[0] == 0 && host_buf[1] == 0 && host_buf[2] == 3 && host_buf[3] == 2);
    CHECK(s == 0x80);
    CHECK(bus_read(2) == 0);         /* the track address goes into the sector register */

    /* a data CRC error */
    build_track(1);
    bus_write(2, 3);
    host_mode = 1; host_n = 0;
    command(0x80);
    run_to_intrq(3ull * REV_CLKS);
    host_mode = 0;
    s = bus_read(0);
    CHECK(s == 0x88);
    build_track(0);

    /* Write Sector 3: capture WD while WG is high and decode it */
    for (int i = 0; i < 512; i++) host_buf[i] = (uint8_t)(0xFF - i);
    host_len = 512; host_n = 0; host_mode = 2; nwcells = 0;
    command(0xA0);
    t = run_to_intrq(3ull * REV_CLKS);
    host_mode = 0;
    s = bus_read(0);
    printf("  write sector: %d bytes taken, status %02X, %d cells written\n", host_n, s, nwcells);
    CHECK(s == 0x80);
    CHECK(host_n == 512);
    CHECK(!out(WD1772_P_WG));
    CHECK(nwcells == (12 + 4 + 512 + 3) * 16);
    {
        /* decode: data cells are the odd ones */
        uint8_t bytes[600];
        int nb = nwcells / 16;
        for (int i = 0; i < nb; i++) {
            uint8_t v = 0;
            for (int k = 0; k < 8; k++) v = (uint8_t)(v << 1 | wcells[i * 16 + 2 * k + 1]);
            bytes[i] = v;
        }
        int zeros = 1;
        for (int i = 0; i < 12; i++) zeros &= bytes[i] == 0;
        CHECK(zeros);
        /* the three A1 have their missing clock: raw 0x4489 */
        for (int m = 12; m < 15; m++) {
            uint16_t raw = 0;
            for (int k = 0; k < 16; k++) raw = (uint16_t)(raw << 1 | wcells[m * 16 + k]);
            CHECK(raw == 0x4489);
        }
        CHECK(bytes[15] == 0xFB);
        CHECK(memcmp(bytes + 16, host_buf, 512) == 0);
        uint16_t c = 0xFFFF;
        for (int i = 12; i < 16 + 512; i++) c = crc16(c, bytes[i]);
        CHECK(bytes[528] == (c >> 8) && bytes[529] == (uint8_t)c);
        CHECK(bytes[530] == 0xFF);
        /* MFM clock rule everywhere outside the marks */
        int ok = 1, prev = 0;
        for (int i = 0; i < nb; i++) {
            for (int k = 0; k < 8; k++) {
                int cbit = wcells[i * 16 + 2 * k], dbit = wcells[i * 16 + 2 * k + 1];
                int want = !(prev || dbit);
                if (!(i >= 12 && i < 15) && cbit != want) ok = 0;
                prev = dbit;
            }
        }
        CHECK(ok);
    }

    /* write protect */
    wprt_low = 1;
    command(0xA0);
    run_to_intrq(1000);
    s = bus_read(0);
    CHECK(s == 0xC0);
    CHECK(!out(WD1772_P_WG));
    wprt_low = 0;

    /* Seek to 10 (h = 1, 3 ms): 10 steps in; then step out with update; step in without */
    tr00_low = 0;
    bus_write(1, 0); bus_write(3, 10);
    command(0x1B);
    run_to_intrq(10000000);
    printf("  seek: %d steps, DIRC %d, TR %d\n", steps, out(WD1772_P_DIRC), bus_read(1));
    CHECK(steps == 10 && out(WD1772_P_DIRC) == 1 && bus_read(1) == 10);
    command(0x7B);                   /* step out, u = 1 */
    run_to_intrq(1000000);
    CHECK(steps == 1 && out(WD1772_P_DIRC) == 0 && bus_read(1) == 9);
    command(0x4B);                   /* step in, u = 0 */
    run_to_intrq(1000000);
    CHECK(steps == 1 && out(WD1772_P_DIRC) == 1 && bus_read(1) == 9);
    command(0x2B);                   /* step, same direction, u = 0 */
    run_to_intrq(1000000);
    CHECK(steps == 1 && out(WD1772_P_DIRC) == 1);
    bus_read(0);

    /* force interrupt on every index pulse */
    while (now % REV_CLKS != REV_CLKS / 2) tick();
    command(0xD4);
    CHECK(!out(WD1772_P_INTRQ));
    t = run_to_intrq(2ull * REV_CLKS);
    CHECK(t == REV_CLKS / 2 + 1);
    command(0xD0);
    bus_read(0);

    /* MO off after 9 idle index pulses ("remains idle for 9 revolutions", 1986 handbook) */
    while (now % REV_CLKS != REV_CLKS / 2) tick();
    command(0xD0);                   /* MO stays as it is; the idle count runs from here */
    CHECK(out(WD1772_P_MO));
    bus_write(1, 0); bus_write(3, 0);
    command(0x1B);                   /* seek to where it is: done at once */
    run_to_intrq(1000);
    bus_read(0);
    index_pulses = 0;
    while (out(WD1772_P_MO) && index_pulses < 20) tick();
    printf("  MO dropped at index pulse %d after the command\n", index_pulses);
    CHECK(index_pulses == 9);
    CHECK(!(bus_read(0) & 0x80));
}

/* ---- single density, the WD1770, the 8.333 MHz CLK ---- */

#define FM_SECTORS 18
static uint8_t fm_data(int sec, int i) { return (uint8_t)((sec * 13 + i * 7 + 1) & 0x7F); }  /* no F5-FE */

/* The format bytes for Write Track: HB p. 41's single density 128 byte format (gap I 16 FF from
 * the table on HB p. 43) with 18 sectors, the Atari single density track. */
static int fmt_f7;                       /* F7 bytes in big[] */
static void build_format(int track) {
    big_len = 0; big_n = 0; fmt_f7 = 0;
    for (int i = 0; i < 16; i++) big[big_len++] = 0xFF;
    for (int s = 1; s <= FM_SECTORS; s++) {
        for (int i = 0; i < 6; i++) big[big_len++] = 0x00;
        big[big_len++] = 0xFE; big[big_len++] = (uint8_t)track; big[big_len++] = 0;
        big[big_len++] = (uint8_t)s; big[big_len++] = 0x00; big[big_len++] = 0xF7;
        for (int i = 0; i < 11; i++) big[big_len++] = 0xFF;
        for (int i = 0; i < 6; i++) big[big_len++] = 0x00;
        big[big_len++] = 0xFB;
        for (int i = 0; i < 128; i++) big[big_len++] = fm_data(s, i);
        big[big_len++] = 0xF7;
        for (int i = 0; i < 10; i++) big[big_len++] = 0xFF;
        fmt_f7 += 2;                    /* one after the ID, one after the data */
    }
}

/* What HB p. 38 says the chip writes for big[]: (data, clock) per byte, F7 as two CRC bytes. */
static uint8_t exp_d[4096], exp_c[4096];
static int nexp;
static void expect_format(void) {
    uint16_t c = 0xFFFF;
    nexp = 0;
    for (int i = 0; i < big_len; i++) {
        uint8_t v = big[i];
        if (v == 0xF7) {
            exp_d[nexp] = (uint8_t)(c >> 8); exp_c[nexp++] = 0xFF;
            exp_d[nexp] = (uint8_t)c; exp_c[nexp++] = 0xFF;
        } else if (v == 0xFE || (v >= 0xF8 && v <= 0xFB)) {
            c = crc16(0xFFFF, v); exp_d[nexp] = v; exp_c[nexp++] = 0xC7;
        } else {
            c = crc16(c, v); exp_d[nexp] = v; exp_c[nexp++] = 0xFF;
        }
    }
}

/* A track built by the test's own encoder in the same layout, cells of cell_ps. bad_data /
 * bad_id: the sector whose data or ID CRC is wrong; deleted: the sector with F8. */
static void build_fm_track(uint64_t cell_ps, int nsec, int bad_data, int bad_id, int deleted) {
    nflux = 0; fi = 0; last_pos = 0;
    enc_cell = cell_ps;
    enc_ps = 3000000000ull;                       /* 3 ms after the index hole opens */
    for (int i = 0; i < 16; i++) enc_byte(0xFF, 0xFF);
    for (int s = 1; s <= nsec; s++) {
        for (int i = 0; i < 6; i++) enc_byte(0x00, 0xFF);
        uint8_t id[5] = { 0xFE, 0, 0, (uint8_t)s, 0 };
        uint16_t c = 0xFFFF;
        for (int i = 0; i < 5; i++) { enc_byte(id[i], i ? 0xFF : 0xC7); c = crc16(c, id[i]); }
        if (s == bad_id) c ^= 0x0100;
        enc_byte((uint8_t)(c >> 8), 0xFF); enc_byte((uint8_t)c, 0xFF);
        for (int i = 0; i < 11; i++) enc_byte(0xFF, 0xFF);
        for (int i = 0; i < 6; i++) enc_byte(0x00, 0xFF);
        uint8_t m = s == deleted ? 0xF8 : 0xFB;
        enc_byte(m, 0xC7);
        c = crc16(0xFFFF, m);
        for (int i = 0; i < 128; i++) { enc_byte(fm_data(s, i), 0xFF); c = crc16(c, fm_data(s, i)); }
        if (s == bad_data) c ^= 1;
        enc_byte((uint8_t)(c >> 8), 0xFF); enc_byte((uint8_t)c, 0xFF);
        for (int i = 0; i < 10; i++) enc_byte(0xFF, 0xFF);
    }
    while (enc_ps + 16 * enc_cell < REV_PS) enc_byte(0xFF, 0xFF);
}

static uint64_t rev_clks(void) { return REV_PS / clk_ps; }

/* Read Sector s into host_buf; returns the status. */
static uint8_t read_sector(int s, uint64_t revs) {
    bus_write(2, (uint8_t)s);
    host_mode = 1; host_n = 0;
    command(0x80);
    run_to_intrq(revs * rev_clks());
    host_mode = 0;
    return bus_read(0);
}

static int sector_ok(int s) {
    if (host_n != 128) return 0;
    for (int i = 0; i < 128; i++) if (host_buf[i] != fm_data(s, i)) return 0;
    return 1;
}

/* A blank disk in a 300 rpm drive, head on track 0, /DDEN high, the motor started by a restore. */
static void fm_drive(uint64_t clk) {
    fresh();
    clk_ps = clk;
    surf = 1; disk = 1; tr00_low = 1;
    set(WD1772_P_DDEN, 1);
    settle();
    command(0x00);                                /* restore, spin-up, no verify */
    run_to_intrq(10 * rev_clks());
    bus_read(0);
}

/* Write Track 0 with build_format()'s bytes; checks what went on the surface with the test's
 * own FM decoder and returns the time WG was on, in ps. */
static uint64_t format_track(const char *what) {
    build_format(0);
    expect_format();
    host_mode = 3;
    uint64_t wg0 = 0, wg1 = 0;
    command(0xF0);
    uint64_t start = now;
    while (!out(WD1772_P_INTRQ) && now - start < 3 * rev_clks()) {
        int wg = out(WD1772_P_WG);
        tick();
        if (!wg && out(WD1772_P_WG)) wg0 = t_ps();
        if (wg && !out(WD1772_P_WG)) wg1 = t_ps();
    }
    host_mode = 0;
    uint8_t s = bus_read(0);
    uint64_t cell = 32 * clk_ps, a = wg0 % REV_PS;
    /* the cells from the start of WG, clock then data; every pulse at the same place in its cell */
    static uint8_t bits[4000 * 16];
    memset(bits, 0, sizeof bits);
    uint64_t mind = REV_PS, ph = (flux[0] + REV_PS - a) % REV_PS % cell;
    int offgrid = 0;
    for (int i = 0; i < nflux; i++) {
        uint64_t d = (flux[i] + REV_PS - a) % REV_PS;
        if (d % cell != ph) offgrid++;
        if (d / cell < sizeof bits) bits[d / cell] = 1;
        if (i && flux[i] - flux[i - 1] < mind) mind = flux[i] - flux[i - 1];
    }
    int bad = 0, nbytes = (int)((wg1 - wg0) / (16 * cell));
    for (int j = 0; j < nbytes; j++) {
        uint8_t c = 0, d = 0;
        for (int k = 0; k < 8; k++) {
            c = (uint8_t)(c << 1 | bits[j * 16 + 2 * k]);
            d = (uint8_t)(d << 1 | bits[j * 16 + 2 * k + 1]);
        }
        uint8_t wd = j < nexp ? exp_d[j] : 0xFF, wc = j < nexp ? exp_c[j] : 0xFF;
        if (c != wc || d != wd) {
            if (bad < 4) printf("   byte %d: %02X clock %02X, want %02X clock %02X\n", j, d, c, wd, wc);
            bad++;
        }
    }
    printf("  %s write track: status %02X, WG %.3f ms = %d byte times of %.2f us, %d bytes loaded,"
           " pulses %.2f us apart at the closest\n", what, s, (double)(wg1 - wg0) / 1e9, nbytes,
           (double)(16 * cell) / 1e6, big_n, (double)mind / 1e6);
    CHECK(s == 0x80);
    CHECK(nbytes > nexp && bad == 0);
    CHECK(offgrid == 0);
    CHECK(mind == cell);                          /* FF with clock FF: a pulse every cell */
    CHECK(nexp == big_len + fmt_f7);
    /* one byte loaded for every byte time but the second CRC byte of each F7, plus the first
     * (DRQ at once, before the index pulse) and one asked for as the last byte went out */
    CHECK(big_n + fmt_f7 == nbytes + 2);
    return wg1 - wg0;
}

static void test_fm(void) {
    fm_drive(125000);

    /* blank disk: Read Address finds nothing, RNF after 5 index pulses */
    index_pulses = 0;
    command(0xC0);
    run_to_intrq(8 * rev_clks());
    uint8_t s = bus_read(0);
    printf("  FM blank disk read address: status %02X, %d index pulses\n", s, index_pulses);
    CHECK(s == 0x90 && index_pulses == 5);

    /* Write Track: 200 ms / 64 us = 3125 byte times */
    uint64_t wg = format_track("FM 8 MHz");
    CHECK(wg / (512 * clk_ps) == 3125 || wg / (512 * clk_ps) == 3124);

    /* Read Address: the first ID after the command */
    host_mode = 1; host_n = 0;
    command(0xC0);
    run_to_intrq(2 * rev_clks());
    host_mode = 0;
    s = bus_read(0);
    {
        uint16_t c = crc16(0xFFFF, 0xFE);
        for (int i = 0; i < 4; i++) c = crc16(c, host_buf[i]);
        printf("  FM read address: %02X %02X %02X %02X %02X %02X, status %02X\n", host_buf[0], host_buf[1],
               host_buf[2], host_buf[3], host_buf[4], host_buf[5], s);
        CHECK(host_n == 6 && s == 0x80);
        CHECK(host_buf[0] == 0 && host_buf[1] == 0 && host_buf[2] >= 1 && host_buf[2] <= FM_SECTORS && host_buf[3] == 0);
        CHECK(host_buf[4] == (c >> 8) && host_buf[5] == (uint8_t)c);
        CHECK(bus_read(2) == 0);
    }

    /* all 18 sectors */
    int good = 0;
    for (int k = 1; k <= FM_SECTORS; k++) {
        s = read_sector(k, 2);
        if (s == 0x80 && sector_ok(k)) good++;
        else printf("   sector %d: status %02X, %d bytes\n", k, s, host_n);
    }
    printf("  FM read sector: %d of %d good\n", good, FM_SECTORS);
    CHECK(good == FM_SECTORS);

    /* sector 19 is not there */
    index_pulses = 0;
    s = read_sector(19, 8);
    printf("  FM read missing sector: status %02X, %d index pulses\n", s, index_pulses);
    CHECK(s == 0x90 && index_pulses == 5);

    /* Write Sector 5 and read 4, 5, 6 back */
    uint8_t w[128];
    for (int i = 0; i < 128; i++) w[i] = host_buf[i] = (uint8_t)(0xA5 ^ i);
    bus_write(2, 5);
    host_len = 128; host_n = 0; host_mode = 2;
    command(0xA0);
    run_to_intrq(2 * rev_clks());
    host_mode = 0;
    s = bus_read(0);
    printf("  FM write sector 5: status %02X, %d bytes taken, %d pulses written\n", s, host_n, nwflux);
    CHECK(s == 0x80 && host_n == 128);
    s = read_sector(5, 2);
    printf("  FM read sector 5 back: status %02X, %s\n", s, memcmp(host_buf, w, 128) ? "differs" : "the same");
    CHECK(s == 0x80 && host_n == 128 && memcmp(host_buf, w, 128) == 0);
    s = read_sector(4, 2); CHECK(s == 0x80 && sector_ok(4));
    s = read_sector(6, 2); CHECK(s == 0x80 && sector_ok(6));

    /* the test's own track: data CRC error on 2, ID CRC error on 3, deleted data on 4 */
    build_fm_track(32 * clk_ps, 4, 2, 3, 4);
    s = read_sector(1, 2);
    CHECK(s == 0x80 && sector_ok(1));
    s = read_sector(2, 2);
    printf("  FM data CRC error: status %02X\n", s);
    CHECK(s == 0x88);
    index_pulses = 0;
    s = read_sector(3, 8);
    printf("  FM ID CRC error: status %02X, %d index pulses\n", s, index_pulses);
    CHECK(s == 0x98);
    s = read_sector(4, 2);
    printf("  FM deleted data mark: status %02X\n", s);
    CHECK(s == 0xA0 && sector_ok(4));
    int crc_seen = 0, clean = 0;
    for (int k = 0; k < 4; k++) {
        host_mode = 1; host_n = 0;
        command(0xC0);
        run_to_intrq(2 * rev_clks());
        host_mode = 0;
        s = bus_read(0);
        if (host_buf[2] == 3) crc_seen += s == 0x88;
        else clean += s == 0x80;
    }
    CHECK(crc_seen == 1 && clean == 3);

    /* /DDEN low on the FM track: the MFM detector finds no marks, Record Not Found */
    set(WD1772_P_DDEN, 0); settle();
    s = read_sector(1, 8);
    printf("  FM track read in MFM: status %02X\n", s);
    CHECK(s == 0x90 && host_n == 0);
    set(WD1772_P_DDEN, 1); settle();

    /* FM STEP pulse 8 us, DIRC 48 us ahead (HB p. 48): step in, h = 1, 3 ms */
    tr00_low = 0;
    uint64_t c0 = t_ps();
    command(0x4B);
    uint64_t t = run_to_intrq(1000000);
    printf("  FM step: STEP %d CLK wide, %llu CLK after the command, INTRQ after %llu CLK\n", step_width,
           (unsigned long long)((step_rise_ps - c0) / clk_ps), (unsigned long long)t);
    CHECK(steps == 1 && step_width == 64);
    CHECK(step_rise_ps - c0 == (1 + 384) * clk_ps);
    CHECK(t == 1 + 384 + 24000);
    bus_read(0);
}

/* WD1770 against WD1772, r1r0 = 00..11 (HB p. 31), MFM, Step-in with h = 1, V = 0. */
static void test_wd1770(void) {
    static const int ms[2][4] = { { 6, 12, 2, 3 }, { 6, 12, 20, 30 } };
    for (int part = 0; part < 2; part++) {
        fresh();
        if (part) {
            CHECK(b->cls->set(b, "model", "1771") != NULL);
            CHECK(b->cls->set(b, "speed", "1770") != NULL);
            CHECK(b->cls->set(b, "model", "1770") == NULL);
            settle();
            CHECK(strcmp(b->name, "WD1770") == 0);
        }
        for (int r = 0; r < 4; r++) {
            command((uint8_t)(0x48 | r));
            uint64_t t = run_to_intrq(400000);
            printf("  WD%s r1r0=%d%d: %llu CLK = %.3f ms\n", part ? "1770" : "1772", r >> 1, r & 1,
                   (unsigned long long)t, (double)t / 8000);
            CHECK(steps == 1 && step_width == 32 && t == 1 + 192 + (uint64_t)ms[part][r] * 8000);
            bus_read(0);
        }
    }
}

static const char *param_got;
static void put_param(void *ctx, const char *k, const char *v) { (void)ctx; if (!strcmp(k, "model")) param_got = v; }

/* The XF551's 8.333 MHz CLK: 120 ns against 125 ns, 288/300. */
static void test_xf551_clock(void) {
    /* FM step times at both clocks: the WD1772 at 6 ms (r1r0 = 00), the WD1770 at 30 ms (11) */
    uint64_t step_ps[2][2], lead_ps[2][2];
    for (int k = 0; k < 2; k++) {
        for (int part = 0; part < 2; part++) {
            fresh();
            clk_ps = k ? 120000 : 125000;
            if (part) { b->cls->set(b, "model", "1770"); settle(); }
            param_got = NULL;
            b->cls->params(b, put_param, NULL);
            CHECK(param_got && !strcmp(param_got, part ? "1770" : "1772"));
            set(WD1772_P_DDEN, 1);
            settle();
            uint64_t c0 = t_ps();
            command(part ? 0x4B : 0x48);
            run_to_intrq(10000000);
            step_ps[k][part] = t_ps() - c0;
            lead_ps[k][part] = step_rise_ps - c0;
            CHECK(steps == 1);
            bus_read(0);
        }
    }
    printf("  STEP 48 us + 6 ms (1772): %.4f ms at 8 MHz, %.4f ms at 8.333 MHz; 48 us + 30 ms (1770): %.4f, %.4f ms\n",
           step_ps[0][0] / 1e9, step_ps[1][0] / 1e9, step_ps[0][1] / 1e9, step_ps[1][1] / 1e9);
    printf("  DIRC lead: %.2f us at 8 MHz, %.2f us at 8.333 MHz\n", lead_ps[0][0] / 1e6, lead_ps[1][0] / 1e6);
    CHECK(step_ps[0][0] == (1 + 384 + 48000) * 125000ull);
    CHECK(step_ps[0][1] == (1 + 384 + 240000) * 125000ull);
    for (int part = 0; part < 2; part++) {
        CHECK(step_ps[1][part] * 300 == step_ps[0][part] * 288);
        CHECK(lead_ps[1][part] * 300 == lead_ps[0][part] * 288);
    }

    /* a track as a 288 rpm drive writes it at 125 kbit/s: 4 us cells, 3.84 us at 300 rpm */
    fm_drive(120000);
    build_fm_track(3840000, FM_SECTORS, 0, 0, 0);
    int good = 0;
    for (int k = 1; k <= FM_SECTORS; k++) {
        uint8_t s = read_sector(k, 2);
        if (s == 0x80 && sector_ok(k)) good++;
        else printf("   sector %d: status %02X, %d bytes\n", k, s, host_n);
    }
    printf("  8.333 MHz, a track written at 288 rpm and 125 kbit/s, played at 300 rpm: %d of %d sectors good\n",
           good, FM_SECTORS);
    CHECK(good == FM_SECTORS);

    /* Write Track at 8.333 MHz: 3.84 us cells, 200 ms / 61.44 us = 3255 byte times */
    uint64_t wg = format_track("FM 8.333 MHz");
    CHECK(wg / (512 * clk_ps) == 3255 || wg / (512 * clk_ps) == 3254);
    good = 0;
    for (int k = 1; k <= FM_SECTORS; k++) good += read_sector(k, 2) == 0x80 && sector_ok(k);
    printf("  8.333 MHz, read back after the format: %d of %d sectors good\n", good, FM_SECTORS);
    CHECK(good == FM_SECTORS);
}

int main(void) {
    test_pins();
    test_no_drive();
    test_disk();
    test_fm();
    test_wd1770();
    test_xf551_clock();
    if (b) b->cls->destroy(b);
    printf("wd1772: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
