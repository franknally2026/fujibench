/* atr.h - Atari disk images as files: ATR (with its 16 byte header) and XFD (raw sectors).
 *
 * An image is a list of logical sectors, numbered from 1 as the SIO protocol numbers them. It
 * says nothing about how a drive lays them on a disk; that is atr_flux.h.
 *
 * ATR header (little endian): 0-1 magic 96 02, 2-3 image size / 16 (low word), 4-5 sector size,
 * 6 image size / 16 (high byte), 7-15 extensions, kept as they were. Bit 0 of byte 15 is read as
 * the write protect flag, as fujibench's 810 block reads it.
 *
 * Sector sizes: 128 for single and enhanced density. With 256 byte sectors the first three
 * (the boot sectors) are 128 bytes in the usual image (3 x 128 + n x 256); an image whose payload
 * is a whole number of 256 byte sectors keeps all of them at 256, with the boot sector's 128
 * bytes in the first half. Altirra HW ref. manual 10.3 "Double density" and B.1: the boot
 * sectors are exposed as 128 bytes.
 *
 * XFD has no header: the geometry comes from the size (92160 SD, 133120 ED, 183936 or 184320 DD,
 * 368256 or 368640 DSDD; any other multiple of 128 as 128 byte sectors). */
#ifndef DISKIMAGE_ATR_H
#define DISKIMAGE_ATR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    int      sec_size;        /* 128 or 256 */
    int      nsec;            /* logical sectors */
    int      boot_size;       /* bytes of sectors 1-3 in the image: 128, or sec_size */
    bool     xfd;             /* came from (and saves as) a headerless image */
    bool     write_protect;   /* ATR byte 15 bit 0 */
    uint8_t  hdr[16];         /* the header as loaded (extensions kept on save) */
    uint8_t *data;            /* the payload, sector 1 first */
    size_t   len;             /* payload bytes */
} atr_image_t;

/* A blank image (all sectors zero). Standard boot sector layout for 256 byte sectors. */
bool    atr_new(atr_image_t *img, int nsec, int sec_size);
/* Parse an ATR (by its magic) or an XFD (by its size) from memory; the image owns a copy. */
bool    atr_parse(atr_image_t *img, const uint8_t *buf, size_t len, char *msg, int msglen);
bool    atr_load_file(atr_image_t *img, const char *path, char *msg, int msglen);
void    atr_free(atr_image_t *img);

/* Bytes of logical sector n (1-based) in the image, 0 when out of range. */
int     atr_sector_size(const atr_image_t *img, int n);
/* Logical sector n, or NULL when out of range. */
uint8_t       *atr_sector(atr_image_t *img, int n);
const uint8_t *atr_sector_c(const atr_image_t *img, int n);

/* The file: ATR with its header (or raw XFD when img->xfd). Returns the length written, 0 when
 * `cap` is too small; with out == NULL returns the length needed. */
size_t  atr_save(const atr_image_t *img, uint8_t *out, size_t cap);
bool    atr_save_file(const atr_image_t *img, const char *path, char *msg, int msglen);

#endif
