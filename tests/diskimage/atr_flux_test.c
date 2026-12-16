/* atr_flux_test.c - the disk image layer (src/diskimage): ATR/XFD to flux tracks and back.
 *
 * Checks every drive format against its sources (see atr_flux.c): sector order (Altirra HW
 * reference manual Table 53 and the XF551 ROM's placement loop), sector pitch (Table 53's
 * spacing), track skew (HRM 10.15), cells and samples per revolution (288 / 300 RPM), CRC check
 * values (HRM B.5), the XF551 side 2 mapping (HRM 10.23), double density boot sectors, round
 * trips, a WD1772 model reading the tracks, and write-back after a simulated drive writes.
 *
 * Disk images of the user's are used when a directory is given (argv[1] or DISKIMAGE_IMAGES);
 * they are read, never copied. Without one, synthetic images only. */
#include "diskimage/atr.h"
#include "diskimage/atr_flux.h"
#include "chips/wd1772.h"
#include "flux.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks, fails;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static const int ALL[] = { DIMG_810_SD, DIMG_1050_SD, DIMG_1050_ED, DIMG_1050_DD,
                           DIMG_XF551_SD, DIMG_XF551_ED, DIMG_XF551_DD, DIMG_XF551_DSDD };
#define NALL ((int)(sizeof(ALL) / sizeof(ALL[0])))

/* ---- a disk as a block would hold it ---- */

typedef struct { const dimg_profile_t *p; flux_track_t t[2][40]; } disk_t;

static const flux_track_t *disk_get(void *ctx, int side, int track) {
    disk_t *d = ctx;
    if (side < 0 || side > 1 || track < 0 || track >= 40) return NULL;
    return d->t[side][track].mag ? &d->t[side][track] : NULL;
}

static bool disk_lay(disk_t *d, const dimg_profile_t *p, const atr_image_t *img) {
    memset(d, 0, sizeof(*d));
    d->p = p;
    for (int s = 0; s < p->sides; s++)
        for (int t = 0; t < p->tracks; t++)
            if (!dimg_track_flux(p, img, s, t, &d->t[s][t])) return false;
    return true;
}

static void disk_free(disk_t *d) {
    for (int s = 0; s < 2; s++)
        for (int t = 0; t < 40; t++) flux_track_free(&d->t[s][t]);
}

static uint32_t rng = 12345;
static uint8_t rnd(void) { rng = rng * 1664525u + 1013904223u; return (uint8_t)(rng >> 24); }

static void fill_random(atr_image_t *img) { for (size_t i = 0; i < img->len; i++) img->data[i] = rnd(); }

/* Each sector carries its number, so a sector in the wrong place shows. */
static void fill_marked(atr_image_t *img) {
    for (int n = 1; n <= img->nsec; n++) {
        uint8_t *s = atr_sector(img, n);
        int z = atr_sector_size(img, n);
        for (int i = 0; i < z; i++) s[i] = (uint8_t)(i & 1 ? n >> 8 : n) ^ (uint8_t)(i * 3);
    }
}

static int same_sectors(const atr_image_t *a, const atr_image_t *b, int nsec) {
    int bad = 0;
    for (int n = 1; n <= nsec; n++) {
        int z = atr_sector_size(a, n);
        if (z != atr_sector_size(b, n) || memcmp(atr_sector_c(a, n), atr_sector_c(b, n), (size_t)z)) bad++;
    }
    return bad;
}

/* ---- 1. layouts against the sources ---- */

/* Table 53 (HRM p. 293), sector order and spacing as printed. */
static const struct { int profile; const char *order; double spacing_ms; } TABLE53[] = {
    { DIMG_810_SD,   "18,7,14,3,10,17,6,13,2,9,16,5,12,1,8,15,4,11", 11.072 },       /* 810 rev. B */
    { DIMG_1050_SD,  "1,3,5,7,9,11,13,15,17,2,4,6,8,10,12,14,16,18", 11.072 },       /* 1050 rev. L */
    { DIMG_1050_ED,  "1,3,5,7,9,11,13,15,17,19,21,23,25,2,4,6,8,10,12,14,16,18,20,22,24,26", 7.680 },
    { DIMG_1050_DD,  "1,7,13,6,12,18,5,11,17,4,10,16,3,9,15,2,8,14", 10.944 },       /* XF551 DD */
    { DIMG_XF551_SD, "1,3,5,7,9,11,13,15,17,2,4,6,8,10,12,14,16,18", 11.072 },
    { DIMG_XF551_ED, "1,3,5,7,9,11,13,15,17,19,21,23,25,2,4,6,8,10,12,14,16,18,20,22,24,26", 6.848 },
    { DIMG_XF551_DD, "1,7,13,6,12,18,5,11,17,4,10,16,3,9,15,2,8,14", 10.944 },
    { DIMG_XF551_DSDD, "1,7,13,6,12,18,5,11,17,4,10,16,3,9,15,2,8,14", 10.944 },
};

static int parse_order(const char *s, int *out) {
    int n = 0;
    while (*s) { out[n++] = (int)strtol(s, (char **)&s, 10); if (*s == ',') s++; }
    return n;
}

/* The XF551 ROM's placement loop (rev. 7.7, 05AB-05D7), re-derived: the k-th sector goes `step`
 * slots after the last one (wrapping), on to the next free slot when taken; on side 2 it is
 * numbered n+1-k. */
static void rom_order(int n, int step, int side2, int *out) {
    int used[32] = { 0 }, slot = 0;
    for (int k = 1; k <= n; k++) {
        if (k > 1) slot = (slot + step) % n;
        while (used[slot]) slot = (slot + 1) % n;
        used[slot] = 1;
        out[slot] = side2 ? n + 1 - k : k;
    }
}

static void test_layouts(void) {
    printf("layouts:\n");
    for (unsigned i = 0; i < sizeof(TABLE53) / sizeof(TABLE53[0]); i++) {
        const dimg_profile_t *p = dimg_profile(TABLE53[i].profile);
        int want[32], n = parse_order(TABLE53[i].order, want);
        dimg_slot_t sl[32];
        CHECK(dimg_track_slots(p, 0, 0, sl) == p->spt && n == p->spt, "%s: %d slots", p->name, n);
        int ok = 1;
        for (int k = 0; k < n; k++) ok &= sl[k].id == want[k];
        CHECK(ok, "%s: sector order differs from Table 53", p->name);
        /* Pitch: Table 53's spacing in byte cells (4 us FM / 2 us MFM bit cells at 288 RPM, as
         * the table states its timings). */
        double byte_us = p->mfm ? 32.0 : 64.0;
        int pitch = (sl[1].idam - sl[0].idam + p->track_bytes) % p->track_bytes;
        int pitch_ok = 1;
        for (int k = 1; k < n; k++)
            pitch_ok &= (sl[k].idam - sl[k - 1].idam + p->track_bytes) % p->track_bytes == pitch;
        CHECK(pitch_ok && fabs(pitch * byte_us / 1000.0 - TABLE53[i].spacing_ms) < 1e-9,
              "%s: pitch %d bytes = %.3f ms, Table 53 %.3f ms", p->name, pitch, pitch * byte_us / 1000.0, TABLE53[i].spacing_ms);
        /* Cells and samples per revolution against the RPM. */
        int cells = p->track_bytes * 16;
        double rev_us = p->rev_samples * FLUX_SAMPLE_US;
        double rpm = 60e6 / rev_us;
        CHECK(cells == (p->mfm ? 104160 : 52080), "%s: %d cells per revolution", p->name, cells);
        CHECK(fabs(rpm - p->rpm) / p->rpm < 0.0005, "%s: %.3f RPM from %d samples", p->name, rpm, p->rev_samples);
        double cell_us = rev_us / cells;
        double want_cell = (p->mfm ? 2.0 : 4.0) * 288.0 / p->rpm;   /* XF551: FDC clocked 8.333 MHz */
        CHECK(fabs(cell_us - want_cell) < 0.001, "%s: cell %.4f us, want %.4f", p->name, cell_us, want_cell);
        /* Gap 4 (fill to the splice) is what is left; it must be there. */
        int used = (sl[n - 1].dam - sl[0].idam + p->track_bytes) % p->track_bytes + 1 + p->sec_size + 2;
        int gap4 = p->track_bytes - used - (sl[0].idam - dimg_track_splice(p, 0));
        CHECK(gap4 > 0, "%s: no room left (%d)", p->name, gap4);
        printf("  %-18s %s %2d x %3d, %6d cells/rev, %.2f us cells, %.2f RPM, pitch %3d bytes (%.3f ms), first IDAM at byte %d, end gap %d bytes\n",
               p->name, p->mfm ? "MFM" : "FM ", p->spt, p->sec_size, cells, cell_us, rpm, pitch,
               pitch * byte_us / 1000.0, sl[0].idam, gap4);
    }
    /* XF551: the table is what the ROM's loop makes, side 2 numbered backwards. */
    static const struct { int profile, step; } R[] = {
        { DIMG_XF551_SD, 9 }, { DIMG_XF551_ED, 13 }, { DIMG_XF551_DD, 15 }, { DIMG_XF551_DSDD, 15 } };
    for (int i = 0; i < 4; i++) {
        const dimg_profile_t *p = dimg_profile(R[i].profile);
        for (int side = 0; side < p->sides; side++) {
            int want[32];
            rom_order(p->spt, R[i].step, side, want);
            dimg_slot_t sl[32];
            dimg_track_slots(p, side, 7, sl);
            int ok = 1;
            for (int k = 0; k < p->spt; k++) ok &= sl[k].id == want[k];
            CHECK(ok, "%s side %d: order differs from the ROM's placement loop", p->name, side);
        }
    }
    /* XF551 high speed skew (format $A1): the ROM's 9:1 gives Table 53's DD H/S row. */
    int hs[18], want[32];
    rom_order(18, 9, 0, hs);
    parse_order("1,3,5,7,9,11,13,15,17,2,4,6,8,10,12,14,16,18", want);
    CHECK(!memcmp(hs, want, sizeof(hs)), "ROM loop 9:1 != Table 53 DD H/S");

    /* Skew. XF551 and 810: none (index to index); the first ID mark right after gap 1 and the
     * ID sync: XF551 FM 40 + 6, MFM 60 + 12 + 3 bytes after the index. */
    for (int i = 0; i < NALL; i++) {
        const dimg_profile_t *p = dimg_profile(ALL[i]);
        dimg_slot_t a[32], b[32];
        dimg_track_slots(p, 0, 0, a);
        dimg_track_slots(p, 0, 39, b);
        if (p->drive == DIMG_DRIVE_1050 && p->skew_bytes) continue;
        CHECK(a[0].idam == b[0].idam, "%s: track 39 not at track 0's angle", p->name);
        if (p->drive == DIMG_DRIVE_XF551)
            CHECK(a[0].idam == (p->mfm ? 75 : 46), "%s: first IDAM at byte %d", p->name, a[0].idam);
    }
    {   /* 810: drive810.c's layout: 6 x 00 + index mark + 16 x 00, so the first ID mark at byte 23 */
        dimg_slot_t a[32];
        dimg_track_slots(dimg_profile(DIMG_810_SD), 0, 5, a);
        CHECK(a[0].idam == 23, "810: first IDAM at byte %d, drive810.c has 23", a[0].idam);
    }
    /* 1050 ED: "track 2, sector 1 has approximately the same angular position as track 1,
     * sector 5" (HRM 10.15). */
    {
        const dimg_profile_t *p = dimg_profile(DIMG_1050_ED);
        for (int t = 0; t < 39; t++) {
            dimg_slot_t a[32], b[32];
            dimg_track_slots(p, 0, t, a);
            dimg_track_slots(p, 0, t + 1, b);
            int s5 = -1, s1 = -1;
            for (int k = 0; k < 26; k++) { if (a[k].id == 5) s5 = a[k].idam; if (b[k].id == 1) s1 = b[k].idam; }
            CHECK(s5 == s1, "1050 ED: track %d sector 1 at byte %d, track %d sector 5 at %d", t + 1, s1, t, s5);
        }
        dimg_slot_t a[32];
        dimg_track_slots(p, 0, 39, a);
        printf("  1050 skew: ED splice of track t at t x 480 bytes; track 39 sector 1 at byte %d\n", a[0].idam);
    }
}

/* ---- 2. CRC check values, HRM B.5 ---- */

static void test_crc_values(void) {
    printf("CRC check values (HRM B.5):\n");
    static const struct { int profile; uint16_t id, data; } V[] = {
        { DIMG_810_SD, 0xD2C3, 0xA580 }, { DIMG_1050_SD, 0xD2C3, 0xA580 }, { DIMG_XF551_SD, 0xD2C3, 0xA580 },
        { DIMG_1050_ED, 0xEA2D, 0x9A17 }, { DIMG_XF551_ED, 0xEA2D, 0x9A17 },
    };
    dimg_rec_t *recs = malloc(64 * sizeof(dimg_rec_t));
    for (unsigned i = 0; i < sizeof(V) / sizeof(V[0]); i++) {
        const dimg_profile_t *p = dimg_profile(V[i].profile);
        atr_image_t img;
        atr_new(&img, dimg_sectors(p), p->sec_size);       /* all $00 as the computer sees it */
        flux_track_t t = { 0 };
        dimg_track_flux(p, &img, 0, 0, &t);
        int n = dimg_scan_track(&t, p->mfm, p->track_bytes * 16, recs, 64);
        int found = 0;
        for (int k = 0; k < n; k++) if (recs[k].sector == 1) {
            found = 1;
            CHECK(recs[k].id_crc == V[i].id && recs[k].data_crc == V[i].data && recs[k].id_crc_ok && recs[k].data_crc_ok,
                  "%s: T0 S1 CRCs %04X %04X, want %04X %04X", p->name, recs[k].id_crc, recs[k].data_crc, V[i].id, V[i].data);
            CHECK(recs[k].data[0] == 0xFF, "%s: blank data not stored as FF", p->name);
            printf("  %-10s T0 S1: ID CRC %04X, data CRC %04X\n", p->name, recs[k].id_crc, recs[k].data_crc);
        }
        CHECK(found && n == p->spt, "%s: %d records", p->name, n);
        flux_track_free(&t);
        atr_free(&img);
    }
    free(recs);
}

/* ---- 3. round trips ---- */

static void round_trip(const char *what, int profile, const atr_image_t *img) {
    const dimg_profile_t *p = dimg_profile(profile);
    disk_t *d = malloc(sizeof(disk_t));
    CHECK(disk_lay(d, p, img), "%s on %s: lay down", what, p->name);
    atr_image_t out;
    uint8_t *st = calloc((size_t)dimg_sectors(p) + 1, 1);
    int good = dimg_extract(p, disk_get, d, &out, st);
    int nsec = img->nsec < out.nsec ? img->nsec : out.nsec;
    int bad = same_sectors(img, &out, nsec);
    /* Every sector of the format, with its CRCs, read back clean. */
    CHECK(good == dimg_sectors(p), "%s on %s: %d of %d sectors read clean", what, p->name, good, dimg_sectors(p));
    CHECK(bad == 0, "%s on %s: %d sectors differ", what, p->name, bad);
    int det = dimg_detect(p->drive, disk_get, d);
    CHECK(det == profile, "%s on %s: detected as %s", what, p->name, det >= 0 ? dimg_profile(det)->name : "blank");
    printf("  %-26s on %-18s %4d sectors, %4d clean, %d differ, detected %s\n", what, p->name, nsec, good, bad,
           det >= 0 ? dimg_profile(det)->name : "nothing");
    free(st);
    atr_free(&out);
    disk_free(d);
    free(d);
}

static void test_round_trips(void) {
    printf("round trips (synthetic):\n");
    for (int i = 0; i < NALL; i++) {
        const dimg_profile_t *p = dimg_profile(ALL[i]);
        atr_image_t img;
        atr_new(&img, dimg_sectors(p), p->sec_size);
        fill_random(&img);
        round_trip("random", ALL[i], &img);
        atr_free(&img);
    }
}

/* ---- 4. the XF551's side 2 and DD boot sectors ---- */

static void test_side2_and_boot(void) {
    printf("XF551 side 2 and DD boot sectors:\n");
    const dimg_profile_t *p = dimg_profile(DIMG_XF551_DSDD);
    static const struct { int lsn, side, track, sector; } M[] = {
        { 1, 0, 0, 1 }, { 18, 0, 0, 18 }, { 19, 0, 1, 1 }, { 720, 0, 39, 18 },
        { 721, 1, 39, 18 }, { 722, 1, 39, 17 }, { 738, 1, 39, 1 }, { 739, 1, 38, 18 }, { 1440, 1, 0, 1 },
    };
    for (unsigned i = 0; i < sizeof(M) / sizeof(M[0]); i++) {
        int s, t, c;
        bool ok = dimg_locate(p, M[i].lsn, &s, &t, &c);
        CHECK(ok && s == M[i].side && t == M[i].track && c == M[i].sector, "sector %d at side %d track %d sector %d",
              M[i].lsn, s, t, c);
        CHECK(dimg_logical(p, M[i].side, M[i].track, M[i].sector) == M[i].lsn, "inverse of %d", M[i].lsn);
    }
    int all = 1;
    for (int l = 1; l <= 1440; l++) { int s, t, c; dimg_locate(p, l, &s, &t, &c); all &= dimg_logical(p, s, t, c) == l; }
    CHECK(all, "mapping is not one to one");

    atr_image_t img;
    atr_new(&img, 1440, 256);
    fill_marked(&img);
    flux_track_t t0 = { 0 }, t39 = { 0 };
    dimg_track_flux(p, &img, 1, 39, &t39);
    dimg_track_flux(p, &img, 0, 0, &t0);
    dimg_rec_t *r = malloc(64 * sizeof(dimg_rec_t));
    int n = dimg_scan_track(&t39, true, p->track_bytes * 16, r, 64);
    CHECK(n == 18, "side 2 track 39: %d records", n);
    int order_ok = 1, side_ok = 1, data_ok = 1;
    for (int k = 0; k < n; k++) {
        order_ok &= r[k].sector == 19 - p->order[k];
        side_ok &= r[k].side == 1 && r[k].track == 39;
        int lsn = dimg_logical(p, 1, 39, r[k].sector);
        const uint8_t *src = atr_sector_c(&img, lsn);
        for (int i = 0; i < 256; i++) data_ok &= (uint8_t)~r[k].data[i] == src[i];
    }
    CHECK(order_ok, "side 2: physical order is not side 1's with numbers reversed");
    CHECK(side_ok, "side 2: ID fields do not say side 1, track 39");
    CHECK(data_ok, "side 2: data in the wrong sector");
    printf("  side 2 track 39 physical order:");
    for (int k = 0; k < n; k++) printf(" %d", r[k].sector);
    printf("  (sector 18 = logical 721 first)\n");

    /* Boot sectors: 256 bytes on the media (size code 1), the 128 of the image twice. */
    n = dimg_scan_track(&t0, true, p->track_bytes * 16, r, 64);
    int boot = 0;
    for (int k = 0; k < n; k++) {
        if (r[k].sector > 3) { CHECK(r[k].len_code == 1, "sector %d size code %d", r[k].sector, r[k].len_code); continue; }
        boot++;
        const uint8_t *src = atr_sector_c(&img, r[k].sector);
        int ok = r[k].len_code == 1 && r[k].data_len == 256 && r[k].data_crc_ok;
        for (int i = 0; i < 128; i++) ok &= (uint8_t)~r[k].data[i] == src[i] && r[k].data[i + 128] == r[k].data[i];
        CHECK(ok, "boot sector %d: not 256 bytes with the 128 mirrored", r[k].sector);
    }
    CHECK(boot == 3, "%d boot sectors", boot);
    CHECK(atr_save(&img, NULL, 0) == 16 + 3 * 128 + 1437 * 256, "DSDD ATR size %zu", atr_save(&img, NULL, 0));
    free(r);
    flux_track_free(&t0);
    flux_track_free(&t39);
    atr_free(&img);

    /* A DD disk in a 1050: laid down as it is, 256 byte MFM sectors; nothing in FM. */
    atr_image_t dd;
    atr_new(&dd, 720, 256);
    CHECK(dimg_profile_for(DIMG_DRIVE_1050, &dd) == DIMG_1050_DD, "DD image in a 1050");
    CHECK(dimg_profile_for(DIMG_DRIVE_XF551, &dd) == DIMG_XF551_DD, "DD image in an XF551");
    const dimg_profile_t *q = dimg_profile(DIMG_1050_DD);
    flux_track_t t1 = { 0 };
    dimg_track_flux(q, &dd, 0, 1, &t1);
    r = malloc(64 * sizeof(dimg_rec_t));
    int nfm_any = dimg_scan_track(&t1, false, 3255 * 16, r, 64), nfm = 0;
    for (int k = 0; k < nfm_any; k++) nfm += r[k].id_crc_ok;     /* MFM read as FM: noise, no valid ID */
    int nmfm = dimg_scan_track(&t1, true, 6510 * 16, r, 64);
    int all256 = nmfm == 18;
    for (int k = 0; k < nmfm; k++) all256 &= r[k].len_code == 1;
    CHECK(nfm == 0 && all256, "1050 DD track 1: %d FM records, %d MFM", nfm, nmfm);
    printf("  DD in a 1050, track 1 (where its firmware probes the density): %d valid FM IDs (%d false marks), %d MFM IDs of 256 bytes\n",
           nfm, nfm_any, nmfm);
    free(r);
    flux_track_free(&t1);
    atr_free(&dd);
}

/* ---- 5. a WD1772 model reading the tracks ---- */

/* Run the chip at `mhz` over the surface through flux.h's read chain; read sector `sec` of
 * track `trk`. Returns the status, the bytes in buf. */
static int wd_read(const flux_track_t *t, bool mfm, double mhz, int trk, int sec, uint8_t *buf, int *nbytes) {
    wd1772_t f;
    memset(&f, 0, sizeof(f));
    wd1772_power_on(&f);
    flux_head_t h;
    flux_head_init(&h, 0x1772u + (uint32_t)sec);
    wd1772_in_t in = { .mfm = mfm };
    double dt = 1.0 / mhz, ds = dt / FLUX_SAMPLE_US;
    wd1772_write(&f, 1, (uint8_t)trk);
    wd1772_write(&f, 2, (uint8_t)sec);
    wd1772_write(&f, 0, 0x88);              /* read sector, spin-up off */
    int rd = 0, n = 0;
    long limit = (long)(4.0 * t->samples / ds);
    for (long c = 0; c < limit && !f.intrq; c++) {
        flux_head_read(&h, t, dt, ds, 0.0, 1.0);
        if (flux_head_pulse(&h)) rd = 2;
        in.rd = rd > 0;
        if (rd) rd--;
        in.ip = h.pos < 4000.0 / FLUX_SAMPLE_US;     /* a 4 ms index pulse */
        wd1772_clock(&f, &in);
        if (f.drq) {
            uint8_t b = wd1772_peek(&f, &in, 3);
            wd1772_read(&f, 3);
            if (n < 1024) buf[n++] = b;
        }
    }
    *nbytes = n;
    return f.intrq ? wd1772_peek(&f, &in, 0) : -1;
}

static void test_wd1772(void) {
    printf("WD1772 model reading the laid down tracks (flux.h read chain):\n");
    static const struct { int profile, track, sector; double mhz; } W[] = {
        { DIMG_XF551_SD, 0, 1, 8.333333 }, { DIMG_XF551_SD, 21, 18, 8.333333 },
        { DIMG_XF551_ED, 3, 26, 8.333333 }, { DIMG_XF551_DD, 0, 2, 8.333333 }, { DIMG_XF551_DD, 39, 14, 8.333333 },
        { DIMG_1050_SD, 17, 9, 8.0 }, { DIMG_1050_ED, 39, 13, 8.0 }, { DIMG_1050_ED, 1, 1, 8.0 },
        { DIMG_810_SD, 5, 11, 8.0 }, { DIMG_1050_DD, 2, 5, 8.0 },
    };
    uint8_t buf[1024];
    for (unsigned i = 0; i < sizeof(W) / sizeof(W[0]); i++) {
        const dimg_profile_t *p = dimg_profile(W[i].profile);
        atr_image_t img;
        atr_new(&img, dimg_sectors(p), p->sec_size);
        fill_random(&img);
        flux_track_t t = { 0 };
        dimg_track_flux(p, &img, 0, W[i].track, &t);
        int n = 0;
        int st = wd_read(&t, p->mfm, W[i].mhz, W[i].track, W[i].sector, buf, &n);
        int lsn = dimg_logical(p, 0, W[i].track, W[i].sector);
        const uint8_t *src = atr_sector_c(&img, lsn);
        int isz = atr_sector_size(&img, lsn);
        int ok = n == p->sec_size;
        for (int k = 0; k < isz && k < n; k++) ok &= (uint8_t)~buf[k] == src[k];
        /* status bit 7 is Motor On on the 1772; nothing else may be set */
        CHECK(st >= 0 && (st & 0x7F) == 0 && ok, "%s T%d S%d: WD1772 status %02X, %d bytes, data %s", p->name, W[i].track, W[i].sector,
              st & 0xFF, n, ok ? "ok" : "wrong");
        printf("  %-18s track %2d sector %2d at %.3f MHz: status %02X, %d bytes %s\n", p->name, W[i].track,
               W[i].sector, W[i].mhz, st & 0xFF, n, ok ? "match the image" : "DIFFER");
        flux_track_free(&t);
        atr_free(&img);
    }
    /* The 1050 formats without the index, so some sectors lie across it (HRM B.5 "Index
     * position"); the controller reads them like any other. */
    for (int pi = 0; pi < 2; pi++) {
        const dimg_profile_t *p = dimg_profile(pi ? DIMG_1050_ED : DIMG_1050_SD);
        int found = 0;
        for (int trk = 0; trk < 40 && !found; trk++) {
            dimg_slot_t sl[32];
            dimg_track_slots(p, 0, trk, sl);
            for (int k = 0; k < p->spt && !found; k++) {
                if (sl[k].dam > sl[k].idam && sl[k].dam + 1 + 128 + 2 <= p->track_bytes) continue;   /* not across */
                found = 1;
                atr_image_t img;
                atr_new(&img, dimg_sectors(p), 128);
                fill_random(&img);
                flux_track_t t = { 0 };
                dimg_track_flux(p, &img, 0, trk, &t);
                int n = 0;
                int st = wd_read(&t, p->mfm, 8.0, trk, sl[k].id, buf, &n);
                const uint8_t *src = atr_sector_c(&img, sl[k].lsn);
                int ok = n == 128;
                for (int j = 0; j < 128 && ok; j++) ok &= (uint8_t)~buf[j] == src[j];
                CHECK(st >= 0 && (st & 0x7F) == 0 && ok, "%s T%d S%d across the index: status %02X", p->name, trk, sl[k].id, st & 0xFF);
                printf("  %-18s track %2d sector %2d (across the index: ID mark at byte %d, data mark at %d): status %02X, %s\n",
                       p->name, trk, sl[k].id, sl[k].idam, sl[k].dam, st & 0xFF, ok ? "match the image" : "DIFFER");
                flux_track_free(&t);
                atr_free(&img);
            }
        }
        CHECK(found, "%s: no sector across the index on any track", p->name);
    }
}

/* ---- 6. write-back: the drive writes, the image is saved ---- */

/* A write head moving over `t` from sample `start`, the spindle at `speed` x nominal, laying down
 * the cells of `raw` (16 each, bit 15 first), as a WD controller clocks them. */
typedef struct { flux_head_t h; int pol; double cell; } writer_t;

static void wr_begin(writer_t *w, flux_track_t *t, double start, int cells, double speed) {
    flux_head_init(&w->h, 7);
    w->h.pos = start;
    w->pol = flux_get(t, (int)start % t->samples);
    w->cell = (double)t->samples / cells * speed;
}

static void wr_raw(writer_t *w, flux_track_t *t, uint16_t raw) {
    for (int i = 15; i >= 0; i--) {
        if ((raw >> i) & 1) w->pol = !w->pol;
        flux_head_write(&w->h, t, w->cell * FLUX_SAMPLE_US, w->cell, w->pol);
    }
}

/* The bytes of a Write Track as the WD177X/279X data sheets define them: in MFM F5 is A1 with a
 * missing clock (the first of a run presets the CRC), in FM the marks carry clock C7 (FC: D7) and
 * preset the CRC; F7 writes the two CRC bytes. Data bytes go out with their normal clock. */
typedef struct { writer_t w; bool mfm, prev, in_a1; uint16_t crc; } wt_t;

static void wt_put(wt_t *s, flux_track_t *t, uint16_t raw, uint8_t b) {
    s->prev = b & 1;
    wr_raw(&s->w, t, raw);
}

static void wt_byte(wt_t *s, flux_track_t *t, uint8_t b) {
    s->in_a1 = false;
    s->crc = wd1772_crc16(s->crc, b);
    wt_put(s, t, s->mfm ? wd1772_mfm(b, s->prev, 0) : wd1772_fm(b, 0xFF), b);
}

static void wt_a1(wt_t *s, flux_track_t *t) {          /* MFM F5 */
    if (!s->in_a1) s->crc = 0xFFFF;
    s->in_a1 = true;
    s->crc = wd1772_crc16(s->crc, 0xA1);
    wt_put(s, t, wd1772_mfm(0xA1, s->prev, 0x0020), 0xA1);
}

static void wt_mark(wt_t *s, flux_track_t *t, uint8_t m) {
    if (s->mfm) { wt_byte(s, t, m); return; }
    s->crc = wd1772_crc16(0xFFFF, m);
    wt_put(s, t, wd1772_fm(m, m == 0xFC ? 0xD7 : 0xC7), m);
}

static void wt_crc(wt_t *s, flux_track_t *t) {          /* F7 */
    uint16_t c = s->crc;
    wt_byte(s, t, (uint8_t)(c >> 8));
    wt_byte(s, t, (uint8_t)c);
}

static void wt_run(wt_t *s, flux_track_t *t, int n, uint8_t b) { while (n--) wt_byte(s, t, b); }

/* Format a track the way a drive's firmware does it, index to index, with its own order. */
static void format_track(flux_track_t *t, bool mfm, int track, int side, const int *order, int spt, int size, double speed) {
    wt_t s = { .mfm = mfm };
    wr_begin(&s.w, t, 0, (mfm ? 6510 : 3255) * 16, speed);
    uint8_t gap = mfm ? 0x4E : 0x00;
    wt_run(&s, t, mfm ? 60 : 40, gap);
    for (int k = 0; k < spt; k++) {
        wt_run(&s, t, mfm ? 12 : 6, 0x00);
        if (mfm) for (int j = 0; j < 3; j++) wt_a1(&s, t);
        wt_mark(&s, t, 0xFE);
        wt_byte(&s, t, (uint8_t)track); wt_byte(&s, t, (uint8_t)side);
        wt_byte(&s, t, (uint8_t)order[k]); wt_byte(&s, t, size == 256 ? 1 : 0);
        wt_crc(&s, t);
        wt_run(&s, t, mfm ? 22 : 11, gap);
        wt_run(&s, t, mfm ? 12 : 6, 0x00);
        if (mfm) for (int j = 0; j < 3; j++) wt_a1(&s, t);
        wt_mark(&s, t, 0xFB);
        wt_run(&s, t, size, 0xFF);           /* $00 to the computer */
        wt_crc(&s, t);
        wt_run(&s, t, mfm ? 24 : 12, gap);
    }
    while (s.w.h.pos + s.w.cell * 16 < t->samples) wt_byte(&s, t, gap);   /* until the index */
}

/* Write Sector: after the ID field the controller waits (FM 11 bytes / MFM 22), then writes the
 * sync, the data mark, the data, the CRC and one gap byte. */
static void write_sector(flux_track_t *t, const dimg_profile_t *p, int idam_byte, const uint8_t *data, int size, double speed) {
    wt_t s = { .mfm = p->mfm };
    double bytes = (double)t->samples / p->track_bytes;
    double start = (idam_byte + 7 + (p->mfm ? 22 : 11)) * bytes;
    wr_begin(&s.w, t, start, p->track_bytes * 16, speed);
    wt_run(&s, t, p->mfm ? 12 : 6, 0x00);
    if (p->mfm) for (int j = 0; j < 3; j++) wt_a1(&s, t);
    wt_mark(&s, t, 0xFB);
    for (int i = 0; i < size; i++) wt_byte(&s, t, (uint8_t)~data[i]);
    wt_crc(&s, t);
    wt_byte(&s, t, p->mfm ? 0x4E : 0xFF);
}

static void test_write_back(void) {
    printf("write-back:\n");
    /* (a) Sectors rewritten by drives running 1.5 % fast and 2 % slow; the rest stays. */
    for (int i = 0; i < NALL; i++) {
        const dimg_profile_t *p = dimg_profile(ALL[i]);
        atr_image_t img;
        atr_new(&img, dimg_sectors(p), p->sec_size);
        fill_random(&img);
        disk_t *d = malloc(sizeof(disk_t));
        disk_lay(d, p, &img);
        int side = p->sides - 1, track = 13;
        dimg_slot_t sl[32];
        dimg_track_slots(p, side, track, sl);
        uint8_t data[256];
        int changed[2] = { 0, 0 };
        for (int w = 0; w < 2; w++) {
            int k = w ? p->spt - 1 : 2;
            int lsn = sl[k].lsn;
            for (int j = 0; j < 256; j++) data[j] = (uint8_t)(0xA5 ^ j ^ w);
            int isz = atr_sector_size(&img, lsn);
            if (isz == 128 && p->sec_size == 256) memcpy(data + 128, data, 128);
            write_sector(&d->t[side][track], p, sl[k].idam, data, p->sec_size, w ? 0.98 : 1.015);
            memcpy(atr_sector(&img, lsn), data, (size_t)isz);
            changed[w] = lsn;
        }
        atr_image_t out;
        atr_new(&out, dimg_sectors(p), p->sec_size);
        memcpy(out.data, img.data, img.len);
        uint8_t *st = calloc((size_t)dimg_sectors(p) + 1, 1);
        for (int k = 0; k < p->spt; k++) memset(atr_sector(&out, sl[k].lsn), 0x55, (size_t)atr_sector_size(&out, sl[k].lsn));
        int good = dimg_read_track(p, &out, side, track, &d->t[side][track], st);
        CHECK(good == p->spt && same_sectors(&img, &out, img.nsec) == 0, "%s: after writing sectors %d and %d: %d clean, %d differ",
              p->name, changed[0], changed[1], good, same_sectors(&img, &out, img.nsec));
        /* The whole disk saved and loaded again. */
        atr_image_t back, re;
        dimg_extract(p, disk_get, d, &back, NULL);
        size_t len = atr_save(&back, NULL, 0);
        uint8_t *file = malloc(len);
        atr_save(&back, file, len);
        char msg[128];
        bool ok = atr_parse(&re, file, len, msg, sizeof(msg));
        CHECK(ok && same_sectors(&img, &re, img.nsec) == 0, "%s: saved ATR differs (%s)", p->name, msg);
        printf("  %-18s sectors %4d (+1.5 %% speed) and %4d (-2 %%) rewritten: track reads %d/%d clean, saved ATR %zu bytes %s\n",
               p->name, changed[0], changed[1], good, p->spt, len, ok && same_sectors(&img, &re, img.nsec) == 0 ? "matches" : "DIFFERS");
        free(file);
        free(st);
        atr_free(&re);
        atr_free(&back);
        atr_free(&out);
        atr_free(&img);
        disk_free(d);
        free(d);
    }

    /* (b) A blank disk formatted by an XF551 running 1 % slow, double sided, with the
     * high-speed 9:1 order, then saved: detected as DSDD, every sector $00. */
    {
        disk_t *d = malloc(sizeof(disk_t));
        memset(d, 0, sizeof(*d));
        int hs[18];
        for (int side = 0; side < 2; side++) {
            rom_order(18, 9, side, hs);
            for (int t = 0; t < 40; t++) {
                flux_track_alloc(&d->t[side][t], 800000);
                format_track(&d->t[side][t], true, t, side, hs, 18, 256, 0.99);
            }
        }
        int det = dimg_detect(DIMG_DRIVE_XF551, disk_get, d);
        CHECK(det == DIMG_XF551_DSDD, "formatted DSDD detected as %d", det);
        atr_image_t out;
        uint8_t *st = calloc(1441, 1);
        int good = dimg_extract(dimg_profile(DIMG_XF551_DSDD), disk_get, d, &out, st);
        int zero = 1;
        for (size_t i = 0; i < out.len; i++) zero &= out.data[i] == 0;
        CHECK(good == 1440 && zero, "formatted DSDD: %d clean, %s", good, zero ? "blank" : "not blank");
        CHECK(atr_save(&out, NULL, 0) == 368272, "DSDD ATR %zu bytes", atr_save(&out, NULL, 0));
        printf("  XF551 format (9:1, 1 %% slow) of a blank DSDD disk: detected %s, %d/1440 sectors clean and $00, ATR %zu bytes\n",
               det >= 0 ? dimg_profile(det)->name : "nothing", good, atr_save(&out, NULL, 0));
        free(st);
        atr_free(&out);
        /* An FM format by a 1050 running 2 % fast reads as 1050 SD. */
        disk_free(d);
        memset(d, 0, sizeof(*d));
        int sd[18];
        rom_order(18, 9, 0, sd);
        for (int t = 0; t < 40; t++) {
            flux_track_alloc(&d->t[0][t], 833280);
            format_track(&d->t[0][t], false, t, 0, sd, 18, 128, 1.02);
        }
        det = dimg_detect(DIMG_DRIVE_1050, disk_get, d);
        good = dimg_extract(dimg_profile(DIMG_1050_SD), disk_get, d, &out, NULL);
        CHECK(det == DIMG_1050_SD && good == 720, "1050 SD format: detected %d, %d clean", det, good);
        printf("  1050 FM format (2 %% fast): detected %s, %d/720 clean\n", det >= 0 ? dimg_profile(det)->name : "nothing", good);
        atr_free(&out);
        disk_free(d);
        free(d);
    }

    /* (c) Damage is reported: a data field hit, an ID field gone, a track never written. */
    {
        const dimg_profile_t *p = dimg_profile(DIMG_1050_ED);
        atr_image_t img;
        atr_new(&img, 1040, 128);
        fill_random(&img);
        disk_t *d = malloc(sizeof(disk_t));
        disk_lay(d, p, &img);
        dimg_slot_t sl[32];
        dimg_track_slots(p, 0, 5, sl);
        flux_track_t *t = &d->t[0][5];
        double bs = (double)t->samples / p->track_bytes;
        int a = (int)((sl[4].dam + 40) * bs), b = (int)((sl[9].idam + 2) * bs);
        for (int k = 0; k < 40; k++) flux_set(t, a + k, !flux_get(t, a + k));      /* a scratch, 10 us */
        for (int k = 0; k < (int)(4 * bs); k++) flux_set(t, b + k, 0);             /* ID bytes erased */
        flux_track_free(&d->t[0][30]);                                            /* never formatted */
        atr_image_t out;
        uint8_t *st = calloc(1041, 1);
        int good = dimg_extract(p, disk_get, d, &out, st);
        int crc = sl[4].lsn, gone = sl[9].lsn;
        int t30 = 1;
        for (int s = 1; s <= 26; s++) t30 &= st[30 * 26 + s] == DIMG_MISSING;
        CHECK(st[crc] == DIMG_DATA_CRC, "scratched sector %d: %s", crc, dimg_status_name(st[crc]));
        CHECK(st[gone] == DIMG_MISSING || st[gone] == DIMG_ID_CRC, "erased ID sector %d: %s", gone, dimg_status_name(st[gone]));
        CHECK(t30, "unformatted track 30 not reported missing");
        CHECK(good == 1040 - 2 - 26, "%d clean", good);
        printf("  damage: sector %d %s, sector %d %s, track 30 %s; %d clean\n", crc, dimg_status_name(st[crc]),
               gone, dimg_status_name(st[gone]), t30 ? "missing" : "?", good);
        free(st);
        atr_free(&out);
        atr_free(&img);
        disk_free(d);
        free(d);
    }
}

/* ---- 7. the user's images (read only) ---- */

static void test_images(const char *dir) {
    if (!dir) { printf("user images: no directory given, skipped\n"); return; }
    printf("user images from %s:\n", dir);
    static const struct { const char *file; int profiles[4]; } I[] = {
        { "DOS II 2.0S.atr",        { DIMG_810_SD, DIMG_1050_SD, DIMG_XF551_SD, -1 } },
        { "DOS XE 1.0.atr",         { DIMG_810_SD, DIMG_1050_SD, DIMG_XF551_SD, -1 } },
        { "DOS II 2.5.xfd",         { DIMG_1050_SD, DIMG_XF551_SD, -1, -1 } },
        { "DOS II 2.5 (v2).atr",    { DIMG_1050_ED, DIMG_XF551_ED, -1, -1 } },
        { "DOS II 2.0D.atr",        { DIMG_1050_DD, DIMG_XF551_DD, -1, -1 } },
        { "DOS II 4.0 CP (v2).atr", { DIMG_XF551_DSDD, -1, -1, -1 } },
    };
    for (unsigned i = 0; i < sizeof(I) / sizeof(I[0]); i++) {
        char path[1024], msg[256];
        snprintf(path, sizeof(path), "%s/%s", dir, I[i].file);
        atr_image_t img;
        if (!atr_load_file(&img, path, msg, sizeof(msg))) { printf("  %s: %s, skipped\n", I[i].file, msg); continue; }
        /* The container round trip is byte exact. */
        FILE *f = fopen(path, "rb");
        uint8_t *orig = malloc(400000);
        size_t on = fread(orig, 1, 400000, f);
        fclose(f);
        size_t sn = atr_save(&img, NULL, 0);
        uint8_t *saved = malloc(sn);
        atr_save(&img, saved, sn);
        CHECK(sn == on && !memcmp(saved, orig, on), "%s: saved file is not identical", I[i].file);
        free(saved);
        free(orig);
        for (int k = 0; k < 4 && I[i].profiles[k] >= 0; k++) {
            int want = I[i].profiles[k];
            CHECK(dimg_profile_for(dimg_profile(want)->drive, &img) == want, "%s: profile for %s", I[i].file, dimg_profile(want)->name);
            round_trip(I[i].file, want, &img);
        }
        atr_free(&img);
    }
}

/* ---- 8. the container ---- */

static void test_container(void) {
    printf("ATR/XFD container:\n");
    static const struct { size_t len; int nsec, size, boot; } X[] = {
        { 92160, 720, 128, 128 }, { 133120, 1040, 128, 128 }, { 183936, 720, 256, 128 },
        { 184320, 720, 256, 256 }, { 368256, 1440, 256, 128 }, { 368640, 1440, 256, 256 },
    };
    for (unsigned i = 0; i < sizeof(X) / sizeof(X[0]); i++) {
        uint8_t *buf = calloc(X[i].len, 1);
        buf[0] = 0x12;
        atr_image_t img;
        char msg[128];
        bool ok = atr_parse(&img, buf, X[i].len, msg, sizeof(msg));
        CHECK(ok && img.xfd && img.nsec == X[i].nsec && img.sec_size == X[i].size && img.boot_size == X[i].boot,
              "XFD %zu: %s", X[i].len, msg);
        CHECK(atr_save(&img, NULL, 0) == X[i].len, "XFD %zu saves as %zu", X[i].len, atr_save(&img, NULL, 0));
        atr_free(&img);
        free(buf);
    }
    atr_image_t img;
    atr_new(&img, 720, 256);
    img.hdr[8] = 0x5A;
    img.write_protect = true;
    uint8_t file[200000];
    size_t n = atr_save(&img, file, sizeof(file));
    CHECK(n == 183952 && file[2] == 0xE8 && file[3] == 0x2C && file[4] == 0 && file[5] == 1 && file[15] == 1 && file[8] == 0x5A,
          "DD ATR header %02X %02X %02X %02X", file[2], file[3], file[4], file[5]);
    atr_image_t back;
    char msg[128];
    CHECK(atr_parse(&back, file, n, msg, sizeof(msg)) && back.nsec == 720 && back.boot_size == 128 && back.write_protect,
          "DD ATR back: %s", msg);
    CHECK(atr_sector_size(&back, 3) == 128 && atr_sector_size(&back, 4) == 256 && !atr_sector(&back, 721), "sector sizes");
    atr_free(&back);
    atr_free(&img);
    CHECK(!atr_parse(&img, (const uint8_t *)"\x96\x02\x01\x00\x00\x02", 6, msg, sizeof(msg)), "512 byte sectors refused");
}

int main(int argc, char **argv) {
    const char *dir = argc > 1 ? argv[1] : getenv("DISKIMAGE_IMAGES");
    test_container();
    test_layouts();
    test_crc_values();
    test_round_trips();
    test_side2_and_boot();
    test_wd1772();
    test_write_back();
    test_images(dir);
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
