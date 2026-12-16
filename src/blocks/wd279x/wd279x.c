/* wd279x.c - WD279X block: see wd279x.h. */
#include "wd279x.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chips/wd279x.h"
#include "links/chip_pins.h"

static const int dal_pins[8] = { 7, 8, 9, 10, 11, 12, 13, 14 };

/* T: pulled up inside (p.138); M: plain input; -: analog (a potentiometer or the VCO capacitor) */
#define PINS_1_24 "ENP:T /WE:M /CS:M /RE:M A0:M A1:M DAL0:X DAL1:X DAL2:X DAL3:X DAL4:X DAL5:X " \
                  "DAL6:X DAL7:X STEP:O DIRC:O 5/8:T RPW:- /MR:T GND:P VCC:P /TEST:T PUMP:O CLK:M "
#define PINS_26_40 " VCO:- /RAW_READ:M HLD:O TG43:O WG:O WD:O READY:M WPW:- /TR00:M /IP:M /WPRT:T " \
                   "/DDEN:T DRQ:O INTRQ:O HLT:T"
const char WD279X_PIN_LIST_ENMF[] = PINS_1_24 "/ENMF:T" PINS_26_40;
const char WD279X_PIN_LIST_SSO[] = PINS_1_24 "SSO:O" PINS_26_40;

const char *wd279x_pin_list(int part) {
    return part == 2795 || part == 2797 ? WD279X_PIN_LIST_SSO : WD279X_PIN_LIST_ENMF;
}

typedef struct {
    block_t   blk;
    port_t    pins;
    wd279x_t  fdc;
    int       part;
    wd279x_analog_t an;
    bool      powered;
    bool      clk, rawrd;
    bool      rd, wr;          /* a read (/CS and /RE low) or write (/CS and /WE low) under way */
    int       reg;
    uint8_t   dal;             /* the byte on DAL during a write, true sense */
} wdb_t;

static wdb_t *self(const block_t *b) { return b->self; }
static bool inverted(const wdb_t *w) { return w->part == 2791 || w->part == 2795; }
static bool has_enmf(const wdb_t *w) { return w->part == 2791 || w->part == 2793; }

static void inputs(const wdb_t *w, wd279x_in_t *in) {
    const port_t *p = &w->pins;
    in->mr = !chip_in(p, WD279X_P_MR);
    in->ip = !chip_in(p, WD279X_P_IP);
    in->tr00 = !chip_in(p, WD279X_P_TR00);
    in->wprt = !chip_in(p, WD279X_P_WPRT);
    in->ready = chip_in(p, WD279X_P_READY);
    in->hlt = chip_in(p, WD279X_P_HLT);
    in->mfm = !chip_in(p, WD279X_P_DDEN);
    in->enp = chip_in(p, WD279X_P_ENP);
    in->eight = chip_in(p, WD279X_P_58);
    in->enmf = has_enmf(w) && !chip_in(p, WD279X_P_ENMF);
    in->test = !chip_in(p, WD279X_P_TEST);
}

static void power_up(wdb_t *w) {
    wd279x_init(&w->fdc, w->part);
    w->fdc.an = w->an;
    w->rd = w->wr = false;
    w->clk = chip_in(&w->pins, WD279X_P_CLK);
    w->rawrd = chip_in(&w->pins, WD279X_P_RAWRD);
}

static void wdb_settle(block_t *b) {
    wdb_t *w = self(b);
    port_t *p = &w->pins;
    if (!chip_powered(p, WD279X_P_VCC, WD279X_P_GND)) {
        w->powered = false;
        chip_release(p);
        return;
    }
    if (!w->powered) { w->powered = true; power_up(w); }
    wd279x_t *f = &w->fdc;
    wd279x_in_t in;
    inputs(w, &in);
    double t = (double)b->now / 1000.0;

    bool rawrd = chip_in(p, WD279X_P_RAWRD);
    if (!rawrd && w->rawrd) wd279x_raw_read(f, t);
    w->rawrd = rawrd;

    bool cs = !chip_in(p, WD279X_P_CS), re = !chip_in(p, WD279X_P_RE), we = !chip_in(p, WD279X_P_WE);
    int reg = (chip_in(p, WD279X_P_A1) << 1) | chip_in(p, WD279X_P_A0);
    bool rd = cs && re, wr = cs && we;
    if (rd && !w->rd) w->reg = reg;
    if (wr && !w->wr) w->reg = reg;
    if (wr) {
        uint8_t v = (uint8_t)chip_in_bus(p, dal_pins, 8);
        w->dal = inverted(w) ? (uint8_t)~v : v;
    }
    if (!rd && w->rd) wd279x_read(f, w->reg);
    if (!wr && w->wr) wd279x_write(f, w->reg, w->dal);
    w->rd = rd;
    w->wr = wr;

    bool clk = chip_in(p, WD279X_P_CLK);
    if (clk != w->clk) wd279x_clk(f, &in, clk, t);
    w->clk = clk;

    uint8_t v = wd279x_peek(f, &in, rd ? w->reg : reg);
    chip_out_bus(p, dal_pins, 8, inverted(w) ? (uint8_t)~v : v, rd);
    chip_bit(p, WD279X_P_STEP, f->step);
    chip_bit(p, WD279X_P_DIRC, f->pin_dirc);
    chip_bit(p, WD279X_P_HLD, f->hld);
    chip_bit(p, WD279X_P_TG43, f->pin_tg43);
    chip_bit(p, WD279X_P_WG, f->pin_wg);
    chip_bit(p, WD279X_P_WD, f->pin_wd);
    chip_bit(p, WD279X_P_DRQ, f->drq);
    chip_bit(p, WD279X_P_INTRQ, f->intrq);
    if (!has_enmf(w)) chip_bit(p, WD279X_P_SSO, f->sso);
    chip_out(p, WD279X_P_PUMP, f->pump > 0 ? DRV_HI : f->pump < 0 ? DRV_LO : DRV_Z);
}

block_t *wd279x_create(void) {
    wdb_t *w = calloc(1, sizeof *w);
    if (!w) return NULL;
    w->blk.cls = &WD279X_BLOCK;
    w->blk.self = w;
    w->part = 2793;
    wd279x_analog_default(&w->an);
    snprintf(w->blk.name, sizeof w->blk.name, "WD2793");
    if (!port_init_wires(&w->pins, &w->blk, "PINS", "pins-wd279x", 40)) { free(w); return NULL; }
    w->blk.ports = &w->pins;
    w->blk.nports = 1;
    wd279x_init(&w->fdc, w->part);
    return &w->blk;
}

static void wdb_destroy(block_t *b) {
    wdb_t *w = self(b);
    port_free(&w->pins);
    free(w);
}

static const char *wdb_set(block_t *b, const char *key, const char *value) {
    wdb_t *w = self(b);
    char *end;
    if (!strcmp(key, "part")) {
        const char *s = !strncmp(value, "WD", 2) ? value + 2 : value;
        long n = strtol(s, &end, 10);
        if (*end || (n != 2791 && n != 2793 && n != 2795 && n != 2797)) return "part is 2791, 2793, 2795 or 2797";
        w->part = (int)n;
        snprintf(w->blk.name, sizeof w->blk.name, "WD%d", w->part);
        w->powered = false;                    /* another chip: it comes up as a new one */
        wd279x_init(&w->fdc, w->part);
        w->fdc.an = w->an;
        return NULL;
    }
    double d = strtod(value, &end);
    if (end == value || *end) return "not a number";
    if (!strcmp(key, "vco_hz")) { if (d <= 0) return "vco_hz must be above 0"; w->an.vco_hz = d; }
    else if (!strcmp(key, "rpw_ns")) { if (d <= 0) return "rpw_ns must be above 0"; w->an.rpw_ns = d; }
    else if (!strcmp(key, "precomp_ns")) { if (d < 0) return "precomp_ns must be 0 or more"; w->an.precomp_ns = d; }
    else if (!strcmp(key, "loop_gain")) { if (d < 0) return "loop_gain must be 0 or more"; w->an.loop_gain = d; }
    else return "a WD279X has part, vco_hz, rpw_ns, precomp_ns and loop_gain";
    w->fdc.an = w->an;
    return NULL;
}

static void wdb_params(block_t *b, void (*put)(void *ctx, const char *key, const char *value), void *ctx) {
    wdb_t *w = self(b);
    char s[32];
    snprintf(s, sizeof s, "%d", w->part); put(ctx, "part", s);
    snprintf(s, sizeof s, "%.17g", w->an.vco_hz); put(ctx, "vco_hz", s);
    snprintf(s, sizeof s, "%.17g", w->an.rpw_ns); put(ctx, "rpw_ns", s);
    snprintf(s, sizeof s, "%.17g", w->an.precomp_ns); put(ctx, "precomp_ns", s);
    snprintf(s, sizeof s, "%.17g", w->an.loop_gain); put(ctx, "loop_gain", s);
}

const block_class_t WD279X_BLOCK = {
    .type = "wd279x", .title = "WD279X FDC",
    .create = wd279x_create, .destroy = wdb_destroy, .settle = wdb_settle,
    .set = wdb_set, .params = wdb_params,
};
