/* gtia.c (block) - GTIA as a block: see gtia.h. */
#include "gtia.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../chips/gtia.h"
#include "links/chip_pins.h"
#include <stddef.h>
#include "graph/state.h"

enum {
    P_VSS = 3, P_T0 = 8, P_S0 = 12, P_PAL = 16, P_AN0 = 18, P_AN1 = 19, P_AN2 = 20, P_COL = 21,
    P_LUM0 = 22, P_LUM1 = 23, P_LUM2 = 24, P_CSYNC = 25, P_HALT = 26, P_VCC = 27, P_OSC = 28,
    P_FPHI0 = 29, P_PHI2 = 30, P_LUM3 = 31, P_CS = 32, P_RW = 33,
};
static const int addr_pins[5] = { 2, 1, 40, 39, 38 };
static const int data_pins[8] = { 7, 6, 5, 4, 37, 36, 35, 34 };

const char GTIA_PIN_LIST[] =
    "A1:m A0:m VSS:P D3:B D2:B D1:B D0:B T0:m T1:m T2:m T3:m S0:B S1:B S2:B S3:B "
    "PAL:m DEL:m AN0:m AN1:m AN2:m COL:O LUM0:O LUM1:O LUM2:O CSYNC:O /HALT:m VCC:P "
    "OSC:M FPHI0:O PHI2:M LUM3:O /CS:M R/W:M D7:B D6:B D5:B D4:B A4:m A3:m A2:m";

typedef struct {
    block_t  blk;
    port_t   pins;
    gtia_t   g;
    int      cclk;                      /* color clock of the line, 0-227 */
    int      line;                      /* line of the frame being drawn */
    uint8_t  last_an;
    uint8_t  frame[2][GTIA_FRAME_H * GTIA_FRAME_W];
    int      shown;                     /* which frame is the last whole one */
    uint64_t frames;
    bool     vsync;
    bool     osc, phi2;
    bool     powered;
    /* the video pins over the last color clock */
    uint16_t vid_cols;
    bool     vid_sync, vid_burst;
} chip_t;

static chip_t *self(const block_t *b) { return b->self; }

static bool blank_sym(uint8_t an) { return an >= 1 && an <= 3; }

void gtia_clock(block_t *b, uint8_t an) {
    chip_t *c = self(b);
    an &= 7;
    if (blank_sym(c->last_an) && !blank_sym(an)) c->cclk = 34;
    c->last_an = an;
    /* vertical sync: the frame drawn so far is whole */
    bool vs = an == 1;
    if (vs && !c->vsync) {
        c->shown ^= 1;
        c->frames++;
        c->line = 0;
    }
    c->vsync = vs;
    uint16_t cols = gtia_cycle(&c->g, an, c->line, c->cclk);
    /* gtia_cycle's colors and cur_csync are the clock before (GTIA_PIPE); burst follows them */
    c->vid_cols = cols;
    c->vid_sync = c->g.cur_csync;
    c->vid_burst = !c->g.cur_csync && c->cclk >= 20 + GTIA_PIPE && c->cclk < 28 + GTIA_PIPE;
    if (c->line < GTIA_FRAME_H && c->cclk >= GTIA_PIPE) {
        uint8_t *row = c->frame[c->shown ^ 1] + c->line * GTIA_FRAME_W + (c->cclk - GTIA_PIPE) * 2;
        row[0] = (uint8_t)cols;
        row[1] = (uint8_t)(cols >> 8);
    }
    if (++c->cclk >= 228) {
        c->cclk = 0;
        c->line++;
    }
}

void gtia_cycle_end(block_t *b, bool write, uint8_t addr, uint8_t data, bool halt_low, uint8_t trig) {
    chip_t *c = self(b);
    if (write) gtia_write(&c->g, addr & 0x1F, data);
    gtia_bus_cycle(&c->g, halt_low, data);
    if (c->g.gractl & 0x04)
        for (int t = 0; t < 4; t++)
            if (!((trig >> t) & 1)) c->g.trig_latch[t] = 0;
}

uint8_t gtia_cycle_read(const block_t *b, uint8_t addr, uint8_t trig, uint8_t consol) {
    return gtia_read(&self(b)->g, addr & 0x1F, trig, consol);
}

uint16_t gtia_video(const block_t *b, bool *sync, bool *burst) {
    const chip_t *c = self(b);
    *sync = c->vid_sync;
    *burst = c->vid_burst;
    return c->vid_cols;
}

uint8_t gtia_consol_pins(const block_t *b) { return (uint8_t)(self(b)->g.consol_out & 0x0F); }

const uint8_t *gtia_frame(const block_t *b, uint64_t *frames) {
    const chip_t *c = self(b);
    if (frames) *frames = c->frames;
    return c->frame[c->shown];
}

static uint8_t pins_trig(const port_t *p) {
    uint8_t t = 0;
    for (int i = 0; i < 4; i++) t |= (uint8_t)(chip_in(p, P_T0 + i) << i);
    return t;
}

static uint8_t pins_consol(const port_t *p) {
    uint8_t s = 0;
    for (int i = 0; i < 4; i++) s |= (uint8_t)(chip_in(p, P_S0 + i) << i);
    return s;
}

static void drive(chip_t *c) {
    port_t *p = &c->pins;
    const gtia_t *g = &c->g;
    p->out[P_FPHI0] = DRV_BIT(c->osc);
    p->out[P_LUM0] = (g->cur_lum & 1) ? DRV_Z : DRV_LO;
    p->out[P_LUM1] = (g->cur_lum & 2) ? DRV_Z : DRV_LO;
    p->out[P_LUM2] = (g->cur_lum & 4) ? DRV_Z : DRV_LO;
    p->out[P_LUM3] = (g->cur_lum & 8) ? DRV_Z : DRV_LO;
    p->out[P_CSYNC] = g->cur_csync ? DRV_LO : DRV_HI;
    p->out[P_COL] = DRV_BIT(g->cur_hue && c->osc);
    for (int i = 0; i < 4; i++) {
        p->out[P_T0 + i] = DRV_PULLUP;
        p->out[P_S0 + i] = ((g->consol_out >> i) & 1) ? DRV_PULLUP : DRV_LO;
    }
    bool rd = !chip_in(p, P_CS) && chip_in(p, P_RW) && chip_in(p, P_PHI2);
    uint8_t v = rd ? gtia_cycle_read(&c->blk, (uint8_t)chip_in_bus(p, addr_pins, 5), pins_trig(p), pins_consol(p)) : 0;
    chip_out_bus(p, data_pins, 8, v, rd);
}

static void chip_settle(block_t *b) {
    chip_t *c = self(b);
    port_t *p = &c->pins;
    if (!chip_powered(p, P_VCC, P_VSS)) {
        chip_release(p);
        c->powered = false;
        return;
    }
    if (!c->powered) {
        c->powered = true;
        gtia_reset(&c->g);
    }
    bool osc = chip_in(p, P_OSC);
    if (osc != c->osc) {
        c->osc = osc;
        if (osc) {
            uint8_t an = (uint8_t)(chip_in(p, P_AN0) | (chip_in(p, P_AN1) << 1) | (chip_in(p, P_AN2) << 2));
            gtia_clock(b, an);
        }
    }
    bool phi2 = chip_in(p, P_PHI2);
    if (phi2 != c->phi2) {
        c->phi2 = phi2;
        if (!phi2)
            gtia_cycle_end(b, !chip_in(p, P_CS) && !chip_in(p, P_RW), (uint8_t)chip_in_bus(p, addr_pins, 5),
                           (uint8_t)chip_in_bus(p, data_pins, 8), !chip_in(p, P_HALT), pins_trig(p));
    }
    drive(c);
}

block_t *gtia_chip_create(void) {
    chip_t *c = calloc(1, sizeof *c);
    if (!c) return NULL;
    c->blk.cls = &GTIA_BLOCK;
    c->blk.self = c;
    snprintf(c->blk.name, sizeof c->blk.name, "GTIA");
    if (!port_init_wires(&c->pins, &c->blk, "PINS", "pins-dip40", 40)) { free(c); return NULL; }
    c->blk.ports = &c->pins;
    c->blk.nports = 1;
    gtia_init(&c->g);
    return &c->blk;
}

static void chip_power(block_t *b, bool on) {
    chip_t *c = self(b);
    if (on && !c->powered) gtia_reset(&c->g);
    c->powered = on;
}

static void chip_destroy(block_t *b) {
    chip_t *c = self(b);
    port_free(&c->pins);
    free(c);
}

/* Save states: the chip's registers and counters, and what it last took from its pins. */
static void chip_save(block_t *b, state_out_t *o) {
    state_put_struct(o, "GTIA", b->self, offsetof(chip_t, g), sizeof(chip_t), NULL, 0);
}

static const char *chip_load(block_t *b, state_in_t *in) {
    state_get_struct(in, "GTIA", b->self, offsetof(chip_t, g), sizeof(chip_t), NULL, 0);
    return NULL;
}

const block_class_t GTIA_BLOCK = {
    .type = "gtia", .title = "GTIA",
    .create = gtia_chip_create, .destroy = chip_destroy, .power = chip_power, .settle = chip_settle,
    .state_version = 3, .save = chip_save, .load = chip_load,
};
