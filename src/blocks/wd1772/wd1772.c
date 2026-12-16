/* wd1772.c - WD1772 block: see wd1772.h. */
#include "wd1772.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chips/wd1772.h"
#include "links/chip_pins.h"

static const int dal_pins[8] = { 5, 6, 7, 8, 9, 10, 11, 12 };

const char WD1772_PIN_LIST[] =
    "/CS:T R/W:T A0:T A1:T DAL0:X DAL1:X DAL2:X DAL3:X DAL4:X DAL5:X DAL6:X DAL7:X /MR:T GND:P "
    "VCC:P STEP:O DIRC:O CLK:T /RD:T MO:O WG:O WD:O /TR00:T /IP:T /WPRT:T /DDEN:T DRQ:O INTRQ:O";

typedef struct {
    block_t   blk;
    port_t    pins;
    wd1772_t  fdc;
    bool      powered;
    bool      clk;
    bool      cs;          /* /CS was low */
    bool      rd;          /* the access under way is a read */
    int       reg;
    uint8_t   dal;         /* the byte on DAL during a write */
} wdb_t;

static wdb_t *self(const block_t *b) { return b->self; }

static void drive_in(const port_t *p, wd1772_in_t *in) {
    in->rd = !chip_in(p, WD1772_P_RD);
    in->ip = !chip_in(p, WD1772_P_IP);
    in->tr00 = !chip_in(p, WD1772_P_TR00);
    in->wprt = !chip_in(p, WD1772_P_WPRT);
    in->mfm = !chip_in(p, WD1772_P_DDEN);
}

static void wdb_settle(block_t *b) {
    wdb_t *w = self(b);
    port_t *p = &w->pins;
    if (!chip_powered(p, WD1772_P_VCC, WD1772_P_GND)) {
        w->powered = false;
        chip_release(p);
        return;
    }
    if (!w->powered) {
        w->powered = true;
        wd1772_power_on(&w->fdc);
        w->cs = false;
        w->clk = chip_in(p, WD1772_P_CLK);
    }
    wd1772_t *f = &w->fdc;
    wd1772_in_t in;
    drive_in(p, &in);

    if (!chip_in(p, WD1772_P_MR)) wd1772_master_reset(f);

    bool cs = !chip_in(p, WD1772_P_CS);
    bool rw = chip_in(p, WD1772_P_RW);
    if (cs && !w->cs) {
        w->rd = rw;
        w->reg = (chip_in(p, WD1772_P_A1) << 1) | chip_in(p, WD1772_P_A0);
    }
    if (cs && !w->rd) w->dal = (uint8_t)chip_in_bus(p, dal_pins, 8);
    if (!cs && w->cs) {
        if (w->rd) wd1772_read(f, w->reg);
        else if (chip_in(p, WD1772_P_MR)) wd1772_write(f, w->reg, w->dal);
    }
    w->cs = cs;

    bool clk = chip_in(p, WD1772_P_CLK);
    if (clk && !w->clk) wd1772_clock(f, &in);
    w->clk = clk;

    int reg = (chip_in(p, WD1772_P_A1) << 1) | chip_in(p, WD1772_P_A0);
    chip_out_bus(p, dal_pins, 8, wd1772_peek(f, &in, cs ? w->reg : reg), cs && rw);
    chip_bit(p, WD1772_P_STEP, f->step);
    chip_bit(p, WD1772_P_DIRC, f->dirc);
    chip_bit(p, WD1772_P_MO, f->mo);
    chip_bit(p, WD1772_P_WG, f->wg);
    chip_bit(p, WD1772_P_WD, f->wd);
    chip_bit(p, WD1772_P_DRQ, f->drq);
    chip_bit(p, WD1772_P_INTRQ, f->intrq);
}

/* "model": 1772 or 1770, the same 28 pins (HB p. 26-28: the WD1770 and WD1772 differ in the
 * step rates). A different chip: it powers up afresh at the next settle. */
static const char *wdb_set(block_t *b, const char *key, const char *value) {
    wdb_t *w = self(b);
    if (strcmp(key, "model")) return "no such parameter";
    if (!strcmp(value, "1772")) w->fdc.part = WD_PART_1772;
    else if (!strcmp(value, "1770")) w->fdc.part = WD_PART_1770;
    else return "model is 1772 or 1770";
    snprintf(b->name, sizeof b->name, "WD%s", value);
    w->powered = false;
    return NULL;
}

static void wdb_params(block_t *b, void (*put)(void *ctx, const char *key, const char *value), void *ctx) {
    put(ctx, "model", self(b)->fdc.part == WD_PART_1770 ? "1770" : "1772");
}

block_t *wd1772_create(void) {
    wdb_t *w = calloc(1, sizeof *w);
    if (!w) return NULL;
    w->blk.cls = &WD1772_BLOCK;
    w->blk.self = w;
    snprintf(w->blk.name, sizeof w->blk.name, "WD1772");
    if (!port_init_wires(&w->pins, &w->blk, "PINS", "pins-wd1772", 28)) { free(w); return NULL; }
    w->blk.ports = &w->pins;
    w->blk.nports = 1;
    wd1772_power_on(&w->fdc);
    return &w->blk;
}

static void wdb_destroy(block_t *b) {
    wdb_t *w = self(b);
    port_free(&w->pins);
    free(w);
}

const block_class_t WD1772_BLOCK = {
    .type = "wd1772", .title = "WD1772 FDC",
    .create = wd1772_create, .destroy = wdb_destroy, .settle = wdb_settle,
    .set = wdb_set, .params = wdb_params,
};
