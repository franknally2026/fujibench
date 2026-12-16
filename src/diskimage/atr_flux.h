/* atr_flux.h - Atari disk images as physical tracks: an ATR/XFD laid down as the magnetic flux a
 * real drive writes (flux.h), and flux read back into an image.
 *
 * Shared by the disk drive blocks (810, 1050, XF551). A block holds the surfaces of its disk
 * (one flux_track_t per side and track); this layer only turns an image into surfaces and
 * surfaces into an image. It holds no drive state.
 *
 * Sources (pages are the PDF's; see NOTES.md for the full list):
 *   [HRM] Altirra Hardware Reference Manual (Avery Lee, PDF of 2026-01-03):
 *         B.1-B.5 (pp. 482-485) bit cells, address and data fields, data inversion, CRC and its
 *         check values; 10.5 Table 53 (p. 293) sector order and spacing per drive and format;
 *         Table 52 (p. 292) index vs. overlap formatting; 10.15 (p. 318) 1050 enhanced density
 *         skew; 10.23 (pp. 341-343) XF551 formats and the side 2 mapping; 10.3 (p. 281) boot
 *         sectors of double density disks (the XF551 mirrors the first 128 bytes).
 *   [WD]  WD177X-00 data sheet, WD 1986 Storage Management Products Handbook (bitsavers),
 *         PDF pp. 41-42: the recommended FM and MFM track formats and gap sizes; the WD279X-02
 *         data sheet (1984 handbook) p. 138 gives the same table.
 *   [ROM] The XF551's own format routine (rev. 7.7 firmware, CRC-32 38B97AE3, the user's file
 *         read for reference, not included): gap bytes and lengths, sector order, side byte.
 *
 * Cells: a "cell" is one raw bit cell, a clock cell or a data cell (16 per byte, the convention of
 * chips/wd1772.h). At 288 RPM a revolution holds 3255 FM bytes (52,080 cells of 4 us) or 6510 MFM
 * bytes (104,160 cells of 2 us); 1050-PLAN.md 3.2 item 8, [HRM] B.2. The XF551 turns at 300 RPM
 * and clocks its FDC 4.2 % faster [HRM 10.24], so its revolution holds the same 3255 / 6510 bytes.
 * The flux surface of a track is sampled every FLUX_SAMPLE_US at the drive's nominal speed:
 * 833,280 samples at 288 RPM (3255 x 64 us), 800,000 at 300 RPM; sample 0 is at the index hole.
 *
 * On the media all Atari drives store sector data complemented ([HRM] B.4 "Data inversion");
 * address marks, ID fields and CRCs are true. Images hold the data as the computer sees it. */
#ifndef DISKIMAGE_ATR_FLUX_H
#define DISKIMAGE_ATR_FLUX_H

#include <stdbool.h>
#include <stdint.h>

#include "flux.h"
#include "diskimage/atr.h"

/* Drive families: which layouts a drive writes. */
enum { DIMG_DRIVE_810 = 0, DIMG_DRIVE_1050, DIMG_DRIVE_XF551 };

/* Physical formats, one per drive family and density. */
enum {
    DIMG_810_SD = 0,   /* 810 rev. B: 18 x 128 FM, 13:1 (fujibench's drive810.c layout) */
    DIMG_1050_SD,      /* 1050 rev. L: 18 x 128 FM, 9:1, track skew */
    DIMG_1050_ED,      /* 1050: 26 x 128 MFM, 13:1, about 2 sectors of skew per track */
    DIMG_1050_DD,      /* a double density disk (as an XF551 writes it) at 288 RPM: foreign to a stock 1050 */
    DIMG_XF551_SD,     /* XF551: 18 x 128 FM, 9:1, index to index */
    DIMG_XF551_ED,     /* XF551: 26 x 128 MFM, 13:1 */
    DIMG_XF551_DD,     /* XF551: 18 x 256 MFM, 15:1 */
    DIMG_XF551_DSDD,   /* XF551: DD on both sides, side 2 reversed */
    DIMG_PROFILES
};

/* One run of identical bytes in a gap. */
enum { DIMG_RUN_DATA = 0, DIMG_RUN_MARK, DIMG_RUN_INDEX };   /* MARK: FM clock C7 / MFM A1 sync; INDEX: FM clock D7 / MFM C2 */
typedef struct { uint16_t n; uint8_t byte, kind; } dimg_run_t;
#define DIMG_MAX_RUNS 4

typedef struct {
    const char *name;
    int         drive;          /* DIMG_DRIVE_* */
    bool        mfm;
    int         sides, tracks, spt, sec_size;
    double      rpm;            /* nominal spindle speed */
    int         track_bytes;    /* byte cells per revolution */
    int         rev_samples;    /* flux samples per revolution at the nominal speed */
    const uint8_t *order;       /* sector ID in each physical slot after the start, side 0 */
    /* The track as written from the write splice on: gap 1, then per sector the ID sync, the ID
     * field (mark, track, side, sector, length, CRC), gap 2 (sync for the data field included),
     * the data field (mark, data, CRC) and gap 3; then `fill` up to the splice. Runs end at n 0. */
    dimg_run_t  gap1[DIMG_MAX_RUNS], id_sync[DIMG_MAX_RUNS], gap2[DIMG_MAX_RUNS], gap3[DIMG_MAX_RUNS];
    uint8_t     fill;
    bool        gap3_last;      /* gap 3 also after the last sector */
    int         skew_bytes;     /* the splice of track t lies t x skew_bytes after the index */
    bool        side2_reversed; /* XF551: side 2 tracks and sector numbers reversed */
    bool        boot_mirror;    /* 256 byte boot sectors: the second half repeats the first */
} dimg_profile_t;

const dimg_profile_t *dimg_profile(int id);
/* The format a drive of family `drive` lays an image down in, from the image's geometry:
 * SD 128 x <= 720, ED 128 x 721-1040, DD 256 x <= 720, DSDD 256 x 721-1440. A drive that cannot
 * write the density still gets the disk as it physically is (an ED image in an 810 is laid down
 * as a 1050 would write it; a DD image in a 1050 as the XF551 would). The 1050 is single sided:
 * a DSDD image in it shows side 1 only (DIMG_1050_DD). -1 when the geometry is none of these. */
int dimg_profile_for(int drive, const atr_image_t *img);

/* Logical sectors of the format (720, 1040 or 1440). */
int  dimg_sectors(const dimg_profile_t *p);
/* Where logical sector `lsn` (1-based) lies; false when the format has no such sector. On the
 * XF551's side 2 (side 1 here) tracks and sector numbers run backwards: sector 721 is track 39
 * sector 18, 722 track 39 sector 17, 1440 track 0 sector 1 ([HRM] 10.23 p. 342). */
bool dimg_locate(const dimg_profile_t *p, int lsn, int *side, int *track, int *sector);
/* The logical sector recorded as `sector` on `side`/`track`, 0 when none. */
int  dimg_logical(const dimg_profile_t *p, int side, int track, int sector);

/* Bytes of the sector on the media (256 for all DD sectors, the boot sectors included). */
int  dimg_phys_size(const dimg_profile_t *p);

/* Where the sectors of a track lie, in physical order from the first one after the splice. */
typedef struct {
    uint8_t id;       /* sector number in the ID field */
    int     lsn;      /* logical sector */
    int     idam;     /* byte cell of the ID address mark (FE), counted from the index */
    int     dam;      /* byte cell of the data address mark (FB) */
} dimg_slot_t;
int  dimg_track_slots(const dimg_profile_t *p, int side, int track, dimg_slot_t *slots);
int  dimg_track_splice(const dimg_profile_t *p, int track);    /* byte cell of the write splice */

/* The media bytes of a track, from the index: byte | DIMG_CELL_MARK for FM marks and MFM A1
 * syncs, | DIMG_CELL_INDEX for the FM index mark FC / MFM C2. `cells` holds p->track_bytes. */
#define DIMG_CELL_MARK  0x100
#define DIMG_CELL_INDEX 0x200
bool dimg_track_bytes(const dimg_profile_t *p, const atr_image_t *img, int side, int track, uint16_t *cells);
/* The raw bit cells of a track from the index, first cell in bit 7 of bits[0] (as
 * flux_write_cells and floppy525_load_track take them): p->track_bytes x 16 cells, a 1 for each
 * reversal. The count of reversals is even, so the ring closes; whatever mismatch the write
 * leaves is at the splice, in the gap, as on a real disk. */
int  dimg_track_cells_len(const dimg_profile_t *p);            /* bytes of `bits` */
bool dimg_track_cells(const dimg_profile_t *p, const atr_image_t *img, int side, int track, uint8_t *bits);
/* The track as a flux surface (p->rev_samples samples); allocates t when it has another size. */
bool dimg_track_flux(const dimg_profile_t *p, const atr_image_t *img, int side, int track, flux_track_t *t);

/* ---- reading flux back ---- */

/* One field pair found on a track. */
typedef struct {
    int      pos;             /* sample of the ID address mark, 0 .. samples-1 */
    uint8_t  track, side, sector, len_code;
    uint16_t id_crc;          /* as recorded */
    bool     id_crc_ok;
    bool     has_data;        /* a data field followed within the gap the FDC allows */
    uint8_t  dam;             /* FB, or F8-FA */
    uint16_t data_crc;
    bool     data_crc_ok;
    int      data_len;        /* 128 << (len_code & 3) */
    uint8_t  data[1024];      /* as on the media (complemented) */
} dimg_rec_t;

/* Decode a surface as FM or MFM with a data separator that follows speed changes of up to about
 * +-20 %, around one revolution (sectors across the index included). `cells` is the nominal
 * number of cells per revolution (p->track_bytes x 16). Two laps are decoded and folded, so give
 * `out` room for twice the sectors of a track. Returns the records found, in order of position. */
int  dimg_scan_track(const flux_track_t *t, bool mfm, int cells, dimg_rec_t *out, int max);

/* What became of a logical sector when the disk was read back. */
enum {
    DIMG_OK = 0,
    DIMG_DELETED,     /* read, but with a deleted / user data mark (F8-FA) */
    DIMG_SIZE,        /* the ID gives another sector length (data truncated or padded with 0) */
    DIMG_DATA_CRC,    /* data field CRC error (data as read) */
    DIMG_NO_DATA,     /* an ID field but no data field after it */
    DIMG_ID_CRC,      /* only an ID field with a CRC error */
    DIMG_MISSING,     /* no ID field with this track and sector (sector left 0) */
    DIMG_STATUS_N
};
const char *dimg_status_name(int s);

/* Decode one surface (NULL: nothing recorded) into the image sectors that lie on it (write-back
 * after the drive wrote a track). status[lsn] gets each one's DIMG_* (status may be NULL).
 * Returns how many read as DIMG_OK. */
int  dimg_read_track(const dimg_profile_t *p, atr_image_t *img, int side, int track,
                     const flux_track_t *t, uint8_t *status);

/* The drive's surfaces, as the block holds them (NULL: nothing recorded there). */
typedef const flux_track_t *(*dimg_surface_fn)(void *ctx, int side, int track);
/* Which format a disk in a drive of family `drive` carries, from track 0 (track 1 when track 0
 * gives nothing): FM -> SD; MFM with 256 byte sectors -> DD, DSDD when side 2 (XF551) has them
 * too; MFM with 128 -> ED. -1 for a blank disk. */
int  dimg_detect(int drive, dimg_surface_fn get, void *ctx);
/* A new image of the format's geometry from the surfaces. status (dimg_sectors + 1 bytes, or
 * NULL) gets each sector's DIMG_*. Returns the number read as DIMG_OK, -1 on no memory. */
int  dimg_extract(const dimg_profile_t *p, dimg_surface_fn get, void *ctx, atr_image_t *img, uint8_t *status);

#endif
