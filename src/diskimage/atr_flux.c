/* atr_flux.c - Atari disk images as physical tracks (see atr_flux.h).
 *
 * Track layouts and where each number comes from:
 *
 *   810 (rev. B): fujibench's drive810.c format_track, kept byte for byte: 6 x 00, the index mark
 *     (FC, clock D7), 16 x 00, then per sector ID field, 17 x 00, data field and, between sectors,
 *     9 x 00, 3 x FF, 6 x 00. Sector pitch 173 bytes = 11.072 ms, as [HRM] Table 53 gives for the
 *     810; order 18,7,14,3,10,17,6,13,2,9,16,5,12,1,8,15,4,11 ([HRM] Table 53, rev. B).
 *
 *   XF551, all densities ([ROM], format routine at 0597-07E3 of rev. 7.7):
 *     FM:  gap 1 = 40 x 00; per sector 6 x 00, FE, track, side, sector, 00, CRC, 11 x 00, 6 x 00,
 *          FB, 128 data, CRC, 12 x 00; 00 to the index. Pitch 173 bytes ([HRM] Table 53: 11.072 ms).
 *     MFM: gap 1 = 60 x 4E; per sector 12 x 00, 3 x A1, FE, track, side, sector, size, CRC,
 *          22 x 4E, 12 x 00, 3 x A1, FB, data, CRC, 24 x 4E; 4E to the index. Pitch 214 bytes in
 *          ED (6.848 ms) and 342 in DD (10.944 ms), both as [HRM] Table 53 has them. These are the
 *          WD177X recommended formats ([WD] p. 42) except the FM gap byte (00, not FF) and FM
 *          gap 3 (12, not 10).
 *     The side byte is the side select line (0 bottom, 1 top), the size byte 0 for 128 and 1 for
 *     256 (boot sectors included). Formatted index to index ([HRM] Table 52 "Index"), so every
 *     track starts at the same angle. Sector order ([HRM] Table 53 and the ROM's placement
 *     loop): SD 9:1 1,3,..,17,2,..,18; ED 13:1 1,3,..,25,2,..,26; DD 15:1
 *     1,7,13,6,12,18,5,11,17,4,10,16,3,9,15,2,8,14. On side 2 the ROM numbers the k-th placed
 *     sector n+1-k instead of k: the slots are the same, the numbers reversed, so the logical
 *     sectors of side 2 (721 = sector 18, 722 = sector 17, ...) come round with the same timing
 *     as those of side 1.
 *
 *   1050 (rev. L): no firmware here to read. Order from [HRM] Table 53 (SD as the XF551, ED
 *     1,3,..,25,2,..,26). Pitch from Table 53: SD 11.072 ms = 173 bytes, ED 7.680 ms = 240 bytes.
 *     Gap contents assumed as the XF551's (the 1050's controller is a 279X of the same family),
 *     with the ED pitch's 26 extra bytes put in gap 3 (50 x 4E) [assumption]. Formatted by
 *     "overlap" ([HRM] Table 52: no index; a long track whose end overwrites its start) with about
 *     two sectors of skew from track to track ([HRM] 10.15 p. 318: "track 2, sector 1 has
 *     approximately the same angular position as track 1, sector 5", i.e. two slots in 13:1): the
 *     splice of track t lies t x 2 sector pitches after the index. SD the same two pitches
 *     [assumption: 1050-PLAN.md says the SD skew is still to be measured].
 *
 *   DD in a 1050: what the XF551 writes, laid down at 288 RPM (the same bits per revolution).
 */
#include "diskimage/atr_flux.h"
#include "chips/wd1772.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define FM_REV_BYTES   3255
#define MFM_REV_BYTES  6510
#define REV288_SAMPLES 833280     /* 3255 x 64 us / 0.25 us */
#define REV300_SAMPLES 800000     /* 200 ms / 0.25 us */

static const uint8_t ORDER_810B[18] = { 18, 7, 14, 3, 10, 17, 6, 13, 2, 9, 16, 5, 12, 1, 8, 15, 4, 11 };
static const uint8_t ORDER_SD9[18]  = { 1, 3, 5, 7, 9, 11, 13, 15, 17, 2, 4, 6, 8, 10, 12, 14, 16, 18 };
static const uint8_t ORDER_ED13[26] = { 1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25,
                                        2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26 };
static const uint8_t ORDER_DD15[18] = { 1, 7, 13, 6, 12, 18, 5, 11, 17, 4, 10, 16, 3, 9, 15, 2, 8, 14 };

#define R(n, b) { n, b, DIMG_RUN_DATA }
#define MK(n, b) { n, b, DIMG_RUN_MARK }
#define IX(n, b) { n, b, DIMG_RUN_INDEX }

/* FM as the XF551 writes it (and assumed for the 1050). */
#define FM_GAPS \
    .gap1 = { R(40, 0x00) }, .id_sync = { R(6, 0x00) }, .gap2 = { R(11, 0x00), R(6, 0x00) }, \
    .gap3 = { R(12, 0x00) }, .fill = 0x00, .gap3_last = true
/* MFM as the XF551 writes it; gap 3 given per profile. */
#define MFM_GAPS \
    .gap1 = { R(60, 0x4E) }, .id_sync = { R(12, 0x00), MK(3, 0xA1) }, \
    .gap2 = { R(22, 0x4E), R(12, 0x00), MK(3, 0xA1) }, .fill = 0x4E, .gap3_last = true

static const dimg_profile_t PROFILES[DIMG_PROFILES] = {
    [DIMG_810_SD] = {
        .name = "810 SD", .drive = DIMG_DRIVE_810, .mfm = false, .sides = 1, .tracks = 40, .spt = 18,
        .sec_size = 128, .rpm = 288.0, .track_bytes = FM_REV_BYTES, .rev_samples = REV288_SAMPLES,
        .order = ORDER_810B,
        .gap1 = { R(6, 0x00), IX(1, 0xFC), R(16, 0x00) }, .id_sync = { { 0, 0, 0 } },
        .gap2 = { R(17, 0x00) }, .gap3 = { R(9, 0x00), R(3, 0xFF), R(6, 0x00) },
        .fill = 0x00, .gap3_last = false,
    },
    [DIMG_1050_SD] = {
        .name = "1050 SD", .drive = DIMG_DRIVE_1050, .mfm = false, .sides = 1, .tracks = 40, .spt = 18,
        .sec_size = 128, .rpm = 288.0, .track_bytes = FM_REV_BYTES, .rev_samples = REV288_SAMPLES,
        .order = ORDER_SD9, FM_GAPS, .skew_bytes = 2 * 173,
    },
    [DIMG_1050_ED] = {
        .name = "1050 ED", .drive = DIMG_DRIVE_1050, .mfm = true, .sides = 1, .tracks = 40, .spt = 26,
        .sec_size = 128, .rpm = 288.0, .track_bytes = MFM_REV_BYTES, .rev_samples = REV288_SAMPLES,
        .order = ORDER_ED13, MFM_GAPS, .gap3 = { R(50, 0x4E) }, .skew_bytes = 2 * 240,
    },
    [DIMG_1050_DD] = {
        .name = "1050 DD (foreign)", .drive = DIMG_DRIVE_1050, .mfm = true, .sides = 1, .tracks = 40,
        .spt = 18, .sec_size = 256, .rpm = 288.0, .track_bytes = MFM_REV_BYTES,
        .rev_samples = REV288_SAMPLES, .order = ORDER_DD15, MFM_GAPS, .gap3 = { R(24, 0x4E) },
        .boot_mirror = true,
    },
    [DIMG_XF551_SD] = {
        .name = "XF551 SD", .drive = DIMG_DRIVE_XF551, .mfm = false, .sides = 1, .tracks = 40, .spt = 18,
        .sec_size = 128, .rpm = 300.0, .track_bytes = FM_REV_BYTES, .rev_samples = REV300_SAMPLES,
        .order = ORDER_SD9, FM_GAPS,
    },
    [DIMG_XF551_ED] = {
        .name = "XF551 ED", .drive = DIMG_DRIVE_XF551, .mfm = true, .sides = 1, .tracks = 40, .spt = 26,
        .sec_size = 128, .rpm = 300.0, .track_bytes = MFM_REV_BYTES, .rev_samples = REV300_SAMPLES,
        .order = ORDER_ED13, MFM_GAPS, .gap3 = { R(24, 0x4E) },
    },
    [DIMG_XF551_DD] = {
        .name = "XF551 DD", .drive = DIMG_DRIVE_XF551, .mfm = true, .sides = 1, .tracks = 40, .spt = 18,
        .sec_size = 256, .rpm = 300.0, .track_bytes = MFM_REV_BYTES, .rev_samples = REV300_SAMPLES,
        .order = ORDER_DD15, MFM_GAPS, .gap3 = { R(24, 0x4E) }, .boot_mirror = true,
    },
    [DIMG_XF551_DSDD] = {
        .name = "XF551 DSDD", .drive = DIMG_DRIVE_XF551, .mfm = true, .sides = 2, .tracks = 40, .spt = 18,
        .sec_size = 256, .rpm = 300.0, .track_bytes = MFM_REV_BYTES, .rev_samples = REV300_SAMPLES,
        .order = ORDER_DD15, MFM_GAPS, .gap3 = { R(24, 0x4E) }, .boot_mirror = true,
        .side2_reversed = true,
    },
};

const dimg_profile_t *dimg_profile(int id) {
    return id >= 0 && id < DIMG_PROFILES ? &PROFILES[id] : NULL;
}

int dimg_profile_for(int drive, const atr_image_t *img) {
    enum { SD, ED, DD, DSDD } g;
    if (img->sec_size == 128 && img->nsec <= 720) g = SD;
    else if (img->sec_size == 128 && img->nsec <= 1040) g = ED;
    else if (img->sec_size == 256 && img->nsec <= 720) g = DD;
    else if (img->sec_size == 256 && img->nsec <= 1440) g = DSDD;
    else return -1;
    switch (drive) {
    case DIMG_DRIVE_810:  return g == SD ? DIMG_810_SD : g == ED ? DIMG_1050_ED : DIMG_1050_DD;
    case DIMG_DRIVE_1050: return g == SD ? DIMG_1050_SD : g == ED ? DIMG_1050_ED : DIMG_1050_DD;
    case DIMG_DRIVE_XF551:
        return g == SD ? DIMG_XF551_SD : g == ED ? DIMG_XF551_ED : g == DD ? DIMG_XF551_DD : DIMG_XF551_DSDD;
    default: return -1;
    }
}

/* ------------------------------------------------------------------------ */
/* Logical <-> physical                                                      */
/* ------------------------------------------------------------------------ */

int dimg_sectors(const dimg_profile_t *p) { return p->sides * p->tracks * p->spt; }
int dimg_phys_size(const dimg_profile_t *p) { return p->sec_size; }

bool dimg_locate(const dimg_profile_t *p, int lsn, int *side, int *track, int *sector) {
    int per_side = p->tracks * p->spt;
    if (lsn < 1 || lsn > dimg_sectors(p)) return false;
    int v = lsn - 1;
    if (v < per_side) {
        *side = 0;
        *track = v / p->spt;
        *sector = v % p->spt + 1;
        return true;
    }
    v -= per_side;
    *side = 1;
    if (p->side2_reversed) {
        *track = p->tracks - 1 - v / p->spt;
        *sector = p->spt - v % p->spt;
    } else {
        *track = v / p->spt;
        *sector = v % p->spt + 1;
    }
    return true;
}

int dimg_logical(const dimg_profile_t *p, int side, int track, int sector) {
    if (side < 0 || side >= p->sides || track < 0 || track >= p->tracks || sector < 1 || sector > p->spt)
        return 0;
    if (side == 0) return track * p->spt + sector;
    int base = p->tracks * p->spt;
    if (p->side2_reversed) return base + (p->tracks - 1 - track) * p->spt + (p->spt + 1 - sector);
    return base + track * p->spt + sector;
}

/* ------------------------------------------------------------------------ */
/* Laying a track down                                                       */
/* ------------------------------------------------------------------------ */

static int slot_id(const dimg_profile_t *p, int side, int k) {
    int id = p->order[k];
    return side && p->side2_reversed ? p->spt + 1 - id : id;
}

int dimg_track_splice(const dimg_profile_t *p, int track) {
    return (int)(((long)track * p->skew_bytes) % p->track_bytes);
}

typedef struct {
    const dimg_profile_t *p;
    uint16_t *cells;     /* NULL: only count */
    long      pos;       /* bytes written since the splice */
    int       start;
} lay_t;

static void lay(lay_t *l, uint16_t v) {
    if (l->cells && l->pos < l->p->track_bytes) l->cells[(l->start + l->pos) % l->p->track_bytes] = v;
    l->pos++;
}

static void lay_runs(lay_t *l, const dimg_run_t *r) {
    for (int i = 0; i < DIMG_MAX_RUNS && r[i].n; i++) {
        uint16_t v = r[i].byte;
        if (r[i].kind == DIMG_RUN_MARK) v |= DIMG_CELL_MARK;
        if (r[i].kind == DIMG_RUN_INDEX) v |= DIMG_CELL_INDEX;
        for (int k = 0; k < r[i].n; k++) lay(l, v);
    }
}

static uint16_t crc_after_mark(const dimg_profile_t *p, uint8_t mark) {
    uint16_t c = 0xFFFF;
    if (p->mfm) for (int i = 0; i < 3; i++) c = wd1772_crc16(c, 0xA1);
    return wd1772_crc16(c, mark);
}

/* Lay the track out; with slots != NULL, note where each sector went. */
static bool layout(const dimg_profile_t *p, const atr_image_t *img, int side, int track,
                   uint16_t *cells, dimg_slot_t *slots) {
    if (side < 0 || side >= p->sides || track < 0 || track >= p->tracks) return false;
    lay_t l = { p, cells, 0, dimg_track_splice(p, track) };
    uint16_t mark = p->mfm ? 0 : DIMG_CELL_MARK;
    uint8_t phys[256];
    int psz = p->sec_size;
    lay_runs(&l, p->gap1);
    for (int k = 0; k < p->spt; k++) {
        int id = slot_id(p, side, k);
        int lsn = dimg_logical(p, side, track, id);
        lay_runs(&l, p->id_sync);
        if (slots) {
            slots[k].id = (uint8_t)id;
            slots[k].lsn = lsn;
            slots[k].idam = (int)((l.start + l.pos) % p->track_bytes);
        }
        uint8_t idf[4] = { (uint8_t)track, (uint8_t)(p->drive == DIMG_DRIVE_XF551 ? side : 0),
                           (uint8_t)id, (uint8_t)(psz == 256 ? 1 : 0) };
        uint16_t crc = crc_after_mark(p, 0xFE);
        lay(&l, mark | 0xFE);
        for (int i = 0; i < 4; i++) { crc = wd1772_crc16(crc, idf[i]); lay(&l, idf[i]); }
        lay(&l, crc >> 8);
        lay(&l, crc & 0xFF);
        lay_runs(&l, p->gap2);
        if (slots) slots[k].dam = (int)((l.start + l.pos) % p->track_bytes);
        /* The sector as the computer sees it, then complemented onto the media. */
        memset(phys, 0, sizeof(phys));
        if (img) {
            int isz = atr_sector_size(img, lsn);
            const uint8_t *src = atr_sector_c(img, lsn);
            if (src) {
                memcpy(phys, src, (size_t)(isz < psz ? isz : psz));
                if (isz == 128 && psz == 256 && p->boot_mirror) memcpy(phys + 128, src, 128);
            }
        }
        crc = crc_after_mark(p, 0xFB);
        lay(&l, mark | 0xFB);
        for (int i = 0; i < psz; i++) {
            uint8_t b = (uint8_t)~phys[i];
            crc = wd1772_crc16(crc, b);
            lay(&l, b);
        }
        lay(&l, crc >> 8);
        lay(&l, crc & 0xFF);
        if (k < p->spt - 1 || p->gap3_last) lay_runs(&l, p->gap3);
    }
    if (l.pos > p->track_bytes) return false;       /* the format does not fit a revolution */
    while (l.pos < p->track_bytes) lay(&l, p->fill);
    return true;
}

int dimg_track_slots(const dimg_profile_t *p, int side, int track, dimg_slot_t *slots) {
    return layout(p, NULL, side, track, NULL, slots) ? p->spt : 0;
}

bool dimg_track_bytes(const dimg_profile_t *p, const atr_image_t *img, int side, int track, uint16_t *cells) {
    return layout(p, img, side, track, cells, NULL);
}

int dimg_track_cells_len(const dimg_profile_t *p) { return p->track_bytes * 2; }

static uint16_t raw_cells(const dimg_profile_t *p, uint16_t v, bool *prev) {
    uint8_t b = (uint8_t)v;
    uint16_t raw;
    if (p->mfm) {
        uint16_t missing = (v & DIMG_CELL_MARK) ? 0x0020 : (v & DIMG_CELL_INDEX) ? 0x0080 : 0;
        raw = wd1772_mfm(b, *prev, missing);
    } else {
        uint8_t clock = (v & DIMG_CELL_MARK) ? 0xC7 : (v & DIMG_CELL_INDEX) ? 0xD7 : 0xFF;
        raw = wd1772_fm(b, clock);
    }
    *prev = b & 1;
    return raw;
}

bool dimg_track_cells(const dimg_profile_t *p, const atr_image_t *img, int side, int track, uint8_t *bits) {
    int tb = p->track_bytes;
    uint16_t *cells = malloc((size_t)tb * sizeof(uint16_t));
    if (!cells) return false;
    if (!layout(p, img, side, track, cells, NULL)) { free(cells); return false; }
    int start = dimg_track_splice(p, track);
    bool prev = false;
    int ones = 0;
    /* Encoded in the order the head wrote them, from the splice on, so the MFM clock rule holds
     * everywhere but across the splice. */
    for (int i = 0; i < tb; i++) {
        int at = (start + i) % tb;
        uint16_t raw = raw_cells(p, cells[at], &prev);
        bits[at * 2] = (uint8_t)(raw >> 8);
        bits[at * 2 + 1] = (uint8_t)raw;
        for (uint16_t r = raw; r; r &= (uint16_t)(r - 1)) ones++;
    }
    free(cells);
    if (ones & 1) {             /* the last cell before the splice takes the ring's mismatch */
        int n = tb * 16;
        int c = (start * 16 + n - 1) % n;
        bits[c >> 3] ^= (uint8_t)(0x80u >> (c & 7));
    }
    return true;
}

bool dimg_track_flux(const dimg_profile_t *p, const atr_image_t *img, int side, int track, flux_track_t *t) {
    int len = dimg_track_cells_len(p);
    uint8_t *bits = malloc((size_t)len);
    if (!bits) return false;
    bool ok = dimg_track_cells(p, img, side, track, bits);
    if (ok && t->samples != p->rev_samples) {
        flux_track_free(t);
        ok = flux_track_alloc(t, p->rev_samples);
    }
    if (ok) flux_write_cells(t, bits, p->track_bytes * 16);
    free(bits);
    return ok;
}

/* ------------------------------------------------------------------------ */
/* Reading flux back                                                         */
/* ------------------------------------------------------------------------ */

enum { S_SEARCH, S_SYNC, S_FIELD };

typedef struct {
    bool        mfm;
    uint16_t    sr;
    int         state, bitn, need, got, a1;
    bool        is_id;
    uint8_t     mark;
    uint16_t    crc;
    uint8_t     buf[1024 + 2];
    long        cellno;
    long        id_end;         /* cellno at the end of the last ID field */
    int         last_id;        /* record of the last ID field, -1 none */
    int         mark_pos;
    double      pos;            /* sample of the cell just shifted in */
    dimg_rec_t *recs;
    int         n, max;
    uint16_t    fm_idam, fm_dam[4];
} scan_t;

static uint8_t data_bits(uint16_t sr) {
    uint8_t b = 0;
    for (int i = 7; i >= 0; i--) b = (uint8_t)(b << 1 | ((sr >> (2 * i)) & 1));
    return b;
}

static void start_field(scan_t *s, uint8_t mark) {
    s->mark = mark;
    s->is_id = mark == 0xFE;
    if (s->is_id) {
        s->need = 6;
    } else {
        /* A data field belongs to the ID field before it when it starts within 30 (FM) or 43
         * (MFM) bytes of that field's CRC, as the WD controllers look for it. */
        long window = (s->mfm ? 43 : 30) * 16 + 16;
        if (s->last_id < 0 || s->recs[s->last_id].has_data || s->cellno - s->id_end > window) {
            s->state = S_SEARCH;
            return;
        }
        s->need = s->recs[s->last_id].data_len + 2;
    }
    s->crc = 0xFFFF;
    if (s->mfm) for (int i = 0; i < 3; i++) s->crc = wd1772_crc16(s->crc, 0xA1);
    s->crc = wd1772_crc16(s->crc, mark);
    s->got = 0;
    s->bitn = 0;
    s->mark_pos = (int)s->pos;
    s->state = S_FIELD;
}

static void end_field(scan_t *s) {
    uint16_t crc = s->crc;
    int len = s->need - 2;
    for (int i = 0; i < len; i++) crc = wd1772_crc16(crc, s->buf[i]);
    uint16_t stored = (uint16_t)(s->buf[len] << 8 | s->buf[len + 1]);
    if (s->is_id) {
        if (s->n < s->max) {
            dimg_rec_t *r = &s->recs[s->n];
            memset(r, 0, offsetof(dimg_rec_t, data));
            r->pos = s->mark_pos;
            r->track = s->buf[0];
            r->side = s->buf[1];
            r->sector = s->buf[2];
            r->len_code = s->buf[3];
            r->id_crc = stored;
            r->id_crc_ok = crc == stored;
            r->data_len = 128 << (r->len_code & 3);
            s->last_id = s->n++;
            s->id_end = s->cellno;
        } else {
            s->last_id = -1;            /* no room: its data field is not taken either */
        }
    } else {
        dimg_rec_t *r = &s->recs[s->last_id];
        r->has_data = true;
        r->dam = s->mark;
        r->data_crc = stored;
        r->data_crc_ok = crc == stored;
        memcpy(r->data, s->buf, (size_t)len);
    }
    s->state = S_SEARCH;
}

static void shift(scan_t *s, int bit) {
    s->cellno++;
    s->sr = (uint16_t)(s->sr << 1 | (unsigned)bit);
    switch (s->state) {
    case S_SEARCH:
        if (s->mfm) {
            if (s->sr == 0x4489) { s->state = S_SYNC; s->bitn = 0; s->a1 = 1; }
        } else if (s->sr == s->fm_idam) {
            start_field(s, 0xFE);
        } else {
            for (int i = 0; i < 4; i++)
                if (s->sr == s->fm_dam[i]) { start_field(s, (uint8_t)(0xF8 + i)); break; }
        }
        break;
    case S_SYNC:
        if (++s->bitn < 16) break;
        s->bitn = 0;
        if (s->sr == 0x4489) { s->a1++; break; }
        {
            uint8_t b = data_bits(s->sr);
            if (b == 0xFE || (b >= 0xF8 && b <= 0xFB)) start_field(s, b);
            else s->state = S_SEARCH;
        }
        break;
    case S_FIELD:
        if (++s->bitn < 16) break;
        s->bitn = 0;
        s->buf[s->got++] = data_bits(s->sr);
        if (s->got == s->need) end_field(s);
        break;
    }
}

static int rec_score(const dimg_rec_t *r) {
    return (r->id_crc_ok ? 4 : 0) + (r->has_data ? 2 : 0) + (r->data_crc_ok ? 1 : 0);
}

static int cmp_pos(const void *a, const void *b) {
    const dimg_rec_t *x = a, *y = b;
    return (x->pos > y->pos) - (x->pos < y->pos);
}

int dimg_scan_track(const flux_track_t *t, bool mfm, int cells, dimg_rec_t *out, int max) {
    if (!t || !t->mag || t->samples <= 0 || cells <= 0 || max <= 0) return 0;
    int S = t->samples;
    /* The reversals around the ring. */
    int cap = 4096, nrev = 0;
    int *rev = malloc((size_t)cap * sizeof(int));
    if (!rev) return 0;
    int prev = flux_get(t, S - 1);
    for (int i = 0; i < S; ) {
        if ((i & 7) == 0 && i + 8 <= S && t->mag[i >> 3] == (prev ? 0xFF : 0x00)) { i += 8; continue; }
        int b = flux_get(t, i);
        if (b != prev) {
            if (nrev == cap) {
                int *nr = realloc(rev, (size_t)cap * 2 * sizeof(int));
                if (!nr) { free(rev); return 0; }
                rev = nr;
                cap *= 2;
            }
            rev[nrev++] = i;
            prev = b;
        }
        i++;
    }
    if (nrev < 2) { free(rev); return 0; }

    scan_t s;
    memset(&s, 0, sizeof(s));
    s.mfm = mfm;
    s.last_id = -1;
    s.recs = out;
    s.max = max;
    s.fm_idam = wd1772_fm(0xFE, 0xC7);
    for (int i = 0; i < 4; i++) s.fm_dam[i] = wd1772_fm((uint8_t)(0xF8 + i), 0xC7);

    /* Data separator: the interval since the last reversal in cells, the cell length following
     * the pulses (a slow loop, clamped to +-20 % of nominal). Two laps, so that a sector across
     * the index is read whole once. */
    const double c0 = (double)S / cells;
    double c = c0;
    double last = rev[0];
    for (long j = 1; j <= 2L * nrev; j++) {
        int lap = (int)(j / nrev);
        double x = rev[j % nrev] + (double)lap * S;
        double d = x - last;
        int n = (int)(d / c + 0.5);
        if (n < 1) continue;                        /* a glitch (a splice): not a cell */
        if (n > 64) n = 64;                          /* nothing recorded here: a run of zeros */
        else if (n <= 4) {
            c += (d / n - c) * 0.05;
            if (c < c0 * 0.8) c = c0 * 0.8;
            if (c > c0 * 1.2) c = c0 * 1.2;
        }
        for (int k = 1; k < n; k++) { s.pos = last + k * c; shift(&s, 0); }
        s.pos = x;
        shift(&s, 1);
        last = x;
    }
    free(rev);

    /* Fold the second lap onto the first: a record seen twice is kept once, the better copy. */
    double tol = 64 * c0;
    int n = 0;
    for (int i = 0; i < s.n; i++) {
        dimg_rec_t r = out[i];      /* (copied: out[] is compacted in place) */
        if (r.pos >= S) r.pos -= S;
        if (r.pos >= S) r.pos -= S;
        int dup = -1;
        for (int k = 0; k < n; k++) {
            double d = r.pos - out[k].pos;
            if (d < 0) d = -d;
            if (d > S / 2.0) d = S - d;
            if (d < tol && out[k].sector == r.sector && out[k].track == r.track) { dup = k; break; }
        }
        if (dup < 0) out[n++] = r;
        else if (rec_score(&r) > rec_score(&out[dup])) out[dup] = r;
    }
    qsort(out, (size_t)n, sizeof(out[0]), cmp_pos);
    return n;
}

const char *dimg_status_name(int s) {
    static const char *names[DIMG_STATUS_N] = {
        "ok", "deleted mark", "wrong size", "data CRC error", "no data field", "ID CRC error", "missing"
    };
    return s >= 0 && s < DIMG_STATUS_N ? names[s] : "?";
}

#define MAX_RECS 96

static int rec_status(const dimg_profile_t *p, const dimg_rec_t *r) {
    if (!r->id_crc_ok) return DIMG_ID_CRC;
    if (!r->has_data) return DIMG_NO_DATA;
    if (!r->data_crc_ok) return DIMG_DATA_CRC;
    if (r->data_len != p->sec_size) return DIMG_SIZE;
    if (r->dam != 0xFB) return DIMG_DELETED;
    return DIMG_OK;
}

int dimg_read_track(const dimg_profile_t *p, atr_image_t *img, int side, int track,
                    const flux_track_t *t, uint8_t *status) {
    dimg_rec_t *recs = NULL;
    int n = 0;
    if (t && t->mag) {
        recs = malloc(MAX_RECS * sizeof(dimg_rec_t));
        if (!recs) return -1;
        n = dimg_scan_track(t, p->mfm, p->track_bytes * 16, recs, MAX_RECS);
    }
    int good = 0;
    for (int id = 1; id <= p->spt; id++) {
        int lsn = dimg_logical(p, side, track, id);
        if (!lsn || lsn > img->nsec) continue;
        int best = DIMG_MISSING;
        const dimg_rec_t *br = NULL;
        for (int i = 0; i < n; i++) {
            const dimg_rec_t *r = &recs[i];
            if (r->sector != id || r->track != track) continue;
            int st = rec_status(p, r);
            if (st < best) { best = st; br = r; }
        }
        uint8_t *dst = atr_sector(img, lsn);
        int isz = atr_sector_size(img, lsn);
        memset(dst, 0, (size_t)isz);
        if (br && br->has_data) {
            int m = isz < br->data_len ? isz : br->data_len;
            for (int i = 0; i < m; i++) dst[i] = (uint8_t)~br->data[i];
        }
        if (status) status[lsn] = (uint8_t)best;
        if (best == DIMG_OK) good++;
    }
    free(recs);
    return good;
}

/* What track `track` of `side` holds: 0 nothing, else FM / MFM 128 / MFM 256 records. */
static void probe(const flux_track_t *t, bool mfm, int cells, dimg_rec_t *recs, int *n128, int *n256, int *maxid) {
    *n128 = *n256 = *maxid = 0;
    int n = dimg_scan_track(t, mfm, cells, recs, MAX_RECS);
    for (int i = 0; i < n; i++) {
        if (!recs[i].id_crc_ok) continue;
        if ((recs[i].len_code & 3) == 1) (*n256)++;
        else (*n128)++;
        if (recs[i].sector > *maxid) *maxid = recs[i].sector;
    }
}

int dimg_detect(int drive, dimg_surface_fn get, void *ctx) {
    dimg_rec_t *recs = malloc(MAX_RECS * sizeof(dimg_rec_t));
    if (!recs) return -1;
    int result = -1;
    for (int track = 0; track < 2 && result < 0; track++) {
        const flux_track_t *t = get(ctx, 0, track);
        if (!t) continue;
        int n128, n256, maxid;
        probe(t, false, FM_REV_BYTES * 16, recs, &n128, &n256, &maxid);
        if (n128 + n256) {
            result = drive == DIMG_DRIVE_810 ? DIMG_810_SD : drive == DIMG_DRIVE_1050 ? DIMG_1050_SD : DIMG_XF551_SD;
            break;
        }
        probe(t, true, MFM_REV_BYTES * 16, recs, &n128, &n256, &maxid);
        if (n256) {
            result = drive == DIMG_DRIVE_XF551 ? DIMG_XF551_DD : DIMG_1050_DD;
            if (drive == DIMG_DRIVE_XF551) {
                const flux_track_t *t2 = get(ctx, 1, track);
                if (t2) {
                    probe(t2, true, MFM_REV_BYTES * 16, recs, &n128, &n256, &maxid);
                    if (n256) result = DIMG_XF551_DSDD;
                }
            }
        } else if (n128) {
            result = drive == DIMG_DRIVE_XF551 ? DIMG_XF551_ED : DIMG_1050_ED;
        }
    }
    free(recs);
    return result;
}

int dimg_extract(const dimg_profile_t *p, dimg_surface_fn get, void *ctx, atr_image_t *img, uint8_t *status) {
    if (!atr_new(img, dimg_sectors(p), p->sec_size)) return -1;
    int good = 0;
    for (int side = 0; side < p->sides; side++)
        for (int track = 0; track < p->tracks; track++) {
            int g = dimg_read_track(p, img, side, track, get(ctx, side, track), status);
            if (g < 0) { atr_free(img); return -1; }
            good += g;
        }
    return good;
}
