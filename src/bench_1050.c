/* bench_1050.c - the Atari 1050 on the command-line bench: see bench_1050.h. */
#include "bench_1050.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bench_cart.h"
#include "bench_fujinet.h"
#include "blocks/atari1050/atari1050.h"
#include "blocks/atari_9vac/atari_9vac.h"

static block_t *drive, *adapter;

block_t *bench_1050(void) {
    if (!drive) {
        drive = ATARI1050_BLOCK.create();
        adapter = atari_9vac_create();
        if (drive) graph_add(bench_graph(), drive);
        if (adapter) graph_add(bench_graph(), adapter);
        if (drive && adapter) graph_link(bench_graph(), block_port(adapter, "PLUG"), &drive->ports[A1050_J13]);
    }
    return drive;
}

bool bench_1050_attached(const atari800_t *a) {
    const port_t *in = drive ? &drive->ports[A1050_SIO_IN] : NULL;
    if (!in || !in->link) return false;
    const port_t *far = in->link->a == in ? in->link->b : in->link->a;
    return far->owner == &a->blk;
}

void bench_1050_set_attached(atari800_t *a, bool on) {
    block_t *d = bench_1050();
    if (!d || on == bench_1050_attached(a)) return;
    bool fuji = bench_fujinet_attached(a);
    if (fuji) bench_fujinet_set_attached(a, false);
    if (on) {
        link_t *l = graph_link(bench_graph(), atari800_sio_port(a), &d->ports[A1050_SIO_IN]);
        sio_cable_cfg_t cfg;
        sio_cable_defaults(&cfg, 1.0f);
        if (l) sio_cable_link_attach(l, &cfg);
    } else {
        graph_unlink(bench_graph(), &d->ports[A1050_SIO_IN]);
    }
    if (fuji) bench_fujinet_set_attached(a, true);
}

static uint8_t *read_file(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *buf = n > 0 && n < 64L * 1024 * 1024 ? malloc((size_t)n) : NULL;
    if (buf && fread(buf, 1, (size_t)n, f) != (size_t)n) { free(buf); buf = NULL; }
    fclose(f);
    *len = buf ? (size_t)n : 0;
    return buf;
}

bool bench_1050_rom_file(const char *path, char *msg, int msglen) {
    const char *why = block_set(bench_1050(), "rom", path);
    if (why) snprintf(msg, (size_t)msglen, "1050 ROM %s: %s", path, why);
    else snprintf(msg, (size_t)msglen, "1050 ROM loaded from %s", path);
    return why == NULL;
}

bool bench_1050_insert_file(const char *path, char *msg, int msglen) {
    size_t len;
    uint8_t *buf = read_file(path, &len);
    if (!buf) { snprintf(msg, (size_t)msglen, "cannot read %s", path); return false; }
    const char *base = strrchr(path, '/') ? strrchr(path, '/') + 1 : path;
    bool ok = atari1050_insert(bench_1050(), buf, len, base, false, msg, msglen);
    free(buf);
    if (ok) snprintf(msg, (size_t)msglen, "1050: %s in the drive", base);
    return ok;
}

bool bench_1050_save_file(const char *path, char *msg, int msglen) {
    size_t len;
    uint8_t *img = drive ? atari1050_image(drive, &len) : NULL;
    if (!img) { snprintf(msg, (size_t)msglen, "no diskette in the 1050"); return false; }
    FILE *f = fopen(path, "wb");
    bool ok = f && fwrite(img, 1, len, f) == len;
    if (f) ok = (fclose(f) == 0) && ok;
    free(img);
    snprintf(msg, (size_t)msglen, ok ? "1050: diskette saved to %s" : "write error saving %s", path);
    return ok;
}

sio_cable_t *bench_1050_cable(void) {
    return drive ? sio_cable_of_link(drive->ports[A1050_SIO_IN].link) : NULL;
}

void bench_1050_run_alone(double seconds) {
    block_t *d = bench_1050();
    if (!d) return;
    ps_t end = d->now + (ps_t)(seconds * 1e12);
    while (d->now < end) {
        ps_t reached = d->cls->step(d);
        d->now = reached > d->now ? reached : d->now + 1;
    }
}
