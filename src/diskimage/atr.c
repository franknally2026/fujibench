/* atr.c - Atari disk images as files (see atr.h). */
#include "diskimage/atr.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static size_t payload_len(int nsec, int sec_size, int boot_size) {
    if (nsec <= 0) return 0;
    int boot = nsec < 3 ? nsec : 3;
    return (size_t)boot * (size_t)boot_size + (size_t)(nsec - boot) * (size_t)sec_size;
}

static bool alloc_payload(atr_image_t *img) {
    img->len = payload_len(img->nsec, img->sec_size, img->boot_size);
    img->data = calloc(img->len ? img->len : 1, 1);
    return img->data != NULL;
}

bool atr_new(atr_image_t *img, int nsec, int sec_size) {
    memset(img, 0, sizeof(*img));
    if (nsec <= 0 || nsec > 65535 || (sec_size != 128 && sec_size != 256)) return false;
    img->sec_size = sec_size;
    img->nsec = nsec;
    img->boot_size = 128;
    img->hdr[0] = 0x96;
    img->hdr[1] = 0x02;
    return alloc_payload(img);
}

void atr_free(atr_image_t *img) {
    free(img->data);
    memset(img, 0, sizeof(*img));
}

/* Geometry of `n` payload bytes with `sec` byte sectors; false when it is not a whole layout. */
static bool geometry(atr_image_t *img, size_t n, int sec) {
    img->sec_size = sec;
    if (sec == 128) {
        if (n == 0 || n % 128) return false;
        img->boot_size = 128;
        img->nsec = (int)(n / 128);
        return true;
    }
    if (n >= 384 && (n - 384) % 256 == 0) {         /* 3 x 128 boot sectors, then 256 */
        img->boot_size = 128;
        img->nsec = 3 + (int)((n - 384) / 256);
        return true;
    }
    if (n % 256 == 0 && n) {                         /* every sector 256, boot ones included */
        img->boot_size = 256;
        img->nsec = (int)(n / 256);
        return true;
    }
    return false;
}

bool atr_parse(atr_image_t *img, const uint8_t *buf, size_t len, char *msg, int msglen) {
    memset(img, 0, sizeof(*img));
    const uint8_t *pay;
    size_t n;
    int sec;
    if (len >= 16 && buf[0] == 0x96 && buf[1] == 0x02) {
        size_t paras = (size_t)buf[2] | (size_t)buf[3] << 8 | (size_t)buf[6] << 16;
        sec = buf[4] | buf[5] << 8;
        n = paras * 16;
        if (n > len - 16) n = len - 16;              /* a short file: take what is there */
        pay = buf + 16;
        memcpy(img->hdr, buf, 16);
        img->write_protect = buf[15] & 1;
        if (sec != 128 && sec != 256) {
            snprintf(msg, (size_t)msglen, "ATR: sector size %d is not supported", sec);
            return false;
        }
    } else {
        pay = buf;
        n = len;
        img->xfd = true;
        img->hdr[0] = 0x96;
        img->hdr[1] = 0x02;
        switch (len) {
        case 183936: case 184320: case 368256: case 368640: sec = 256; break;
        default: sec = 128; break;
        }
    }
    if (!geometry(img, n, sec)) {
        snprintf(msg, (size_t)msglen, "%s: %zu bytes is not a whole number of %d byte sectors",
                 img->xfd ? "XFD" : "ATR", n, sec);
        return false;
    }
    if (!alloc_payload(img)) { snprintf(msg, (size_t)msglen, "out of memory"); return false; }
    memcpy(img->data, pay, img->len);
    snprintf(msg, (size_t)msglen, "%s: %d sectors of %d bytes", img->xfd ? "XFD" : "ATR", img->nsec, img->sec_size);
    return true;
}

bool atr_load_file(atr_image_t *img, const char *path, char *msg, int msglen) {
    memset(img, 0, sizeof(*img));
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(msg, (size_t)msglen, "cannot open %s", path); return false; }
    size_t cap = 1u << 16, n = 0;
    uint8_t *buf = malloc(cap);
    while (buf) {
        n += fread(buf + n, 1, cap - n, f);
        if (n < cap) break;
        if (cap >= (64u << 20)) { free(buf); buf = NULL; break; }
        uint8_t *nb = realloc(buf, cap * 2);
        if (!nb) { free(buf); buf = NULL; break; }
        buf = nb;
        cap *= 2;
    }
    fclose(f);
    if (!buf) { snprintf(msg, (size_t)msglen, "%s: too large or out of memory", path); return false; }
    bool ok = atr_parse(img, buf, n, msg, msglen);
    free(buf);
    return ok;
}

static size_t sector_offset(const atr_image_t *img, int n) {
    if (n <= 3) return (size_t)(n - 1) * (size_t)img->boot_size;
    return 3 * (size_t)img->boot_size + (size_t)(n - 4) * (size_t)img->sec_size;
}

int atr_sector_size(const atr_image_t *img, int n) {
    if (n < 1 || n > img->nsec) return 0;
    return n <= 3 ? img->boot_size : img->sec_size;
}

uint8_t *atr_sector(atr_image_t *img, int n) {
    if (n < 1 || n > img->nsec || !img->data) return NULL;
    return img->data + sector_offset(img, n);
}

const uint8_t *atr_sector_c(const atr_image_t *img, int n) {
    if (n < 1 || n > img->nsec || !img->data) return NULL;
    return img->data + sector_offset(img, n);
}

size_t atr_save(const atr_image_t *img, uint8_t *out, size_t cap) {
    size_t need = img->len + (img->xfd ? 0 : 16);
    if (!out) return need;
    if (cap < need) return 0;
    uint8_t *p = out;
    if (!img->xfd) {
        size_t paras = img->len / 16;
        memcpy(p, img->hdr, 16);
        p[0] = 0x96;
        p[1] = 0x02;
        p[2] = (uint8_t)paras;
        p[3] = (uint8_t)(paras >> 8);
        p[4] = (uint8_t)img->sec_size;
        p[5] = (uint8_t)(img->sec_size >> 8);
        p[6] = (uint8_t)(paras >> 16);
        p[15] = (uint8_t)((p[15] & ~1u) | (img->write_protect ? 1u : 0u));
        p += 16;
    }
    memcpy(p, img->data, img->len);
    return need;
}

bool atr_save_file(const atr_image_t *img, const char *path, char *msg, int msglen) {
    size_t n = atr_save(img, NULL, 0);
    uint8_t *buf = malloc(n);
    if (!buf) { snprintf(msg, (size_t)msglen, "out of memory"); return false; }
    atr_save(img, buf, n);
    FILE *f = fopen(path, "wb");
    bool ok = f && fwrite(buf, 1, n, f) == n;
    if (f && fclose(f)) ok = false;
    free(buf);
    snprintf(msg, (size_t)msglen, ok ? "saved %s" : "cannot write %s", path);
    return ok;
}
