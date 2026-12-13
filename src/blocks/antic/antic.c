/* antic.c (block) - ANTIC as a block: see antic.h. */
#include "antic.h"

#include <stdio.h>
#include <stdlib.h>

#include "antic.h"
#include "../../chips/antic.h"
#include "links/chip_pins.h"
#include <stddef.h>
#include "graph/state.h"

enum {
    P_VSS = 1, P_AN0 = 2, P_AN1 = 3, P_LP = 4, P_AN2 = 5, P_RNMI = 6, P_NMI = 7, P_REF = 8,
    P_HALT = 9, P_RW = 14, P_RDY = 15, P_VCC = 21, P_PHI2 = 29, P_PHI0 = 34, P_FPHI0 = 35, P_RES = 36,
};
static const int addr_pins[16] = { 13, 12, 11, 10, 28, 27, 26, 25, 24, 23, 16, 22, 17, 18, 19, 20 };
static const int data_pins[8] = { 30, 31, 32, 33, 40, 39, 38, 37 };

const char ANTIC_PIN_LIST[] =
    "VSS:P AN0:O AN1:O /LP:m AN2:O /RNMI:m /NMI:O /REF:O /HALT:O A3:B A2:B A1:B A0:B R/W:m RDY:O "
    "A10:B A12:B A13:B A14:B A15:B VCC:P A11:B A9:B A8:B A7:B A6:B A5:B A4:B PHI2:m "
    "D0:B D1:B D2:B D3:B PHI0:O FPHI0:M /RES:m D7:B D6:B D5:B D4:B";

typedef struct {
    block_t blk;
    port_t  pins;
    antic_t an;
    bool    fphi0, phi0;
    bool    powered;
} chip_t;

static chip_t *self(const block_t *b) { return b->self; }

static bool mine(uint16_t addr) { return (addr & 0xFF00u) == 0xD400u; }

void antic_cycle_now(const block_t *b, antic_cycle_t *o) {
    const antic_t *a = &self(b)->an;
    o->halt = a->halt_active;
    o->ref = a->ref_active;
    o->addr = a->dma_addr;
    o->an1 = a->an_phi1;
    o->an2 = a->an_phi2;
    o->nmi = a->nmi_pulse;
    o->rdy_low = a->wsync_halt;
}

void antic_cycle_end(block_t *b, bool rw_read, uint16_t addr, uint8_t data, bool rnmi_low, bool lp_low,
                     bool res_low, antic_cycle_t *next) {
    antic_t *a = &self(b)->an;
    if (a->halt_active) antic_complete_dma(a, data);
    else {
        if (a->virt_active) antic_complete_dma(a, data);   /* a virtual fetch takes in the bus */
        if (!rw_read && mine(addr)) antic_write(a, (uint8_t)addr, data);
    }
    if (res_low) a->nmien = 0;
    antic_end_cycle(a);
    antic_begin_cycle(a, !rnmi_low, !lp_low);
    if (next) antic_cycle_now(b, next);
}

int antic_cycle_read(const block_t *b, uint16_t addr) {
    return mine(addr) ? antic_read(&self(b)->an, (uint8_t)addr) : -1;
}

void antic_beam(const block_t *b, int *line, int *cycle) {
    *line = self(b)->an.scan_y;
    *cycle = self(b)->an.cycle_x;
}

static void drive(chip_t *c) {
    port_t *p = &c->pins;
    const antic_t *a = &c->an;
    uint8_t an = c->phi0 ? a->an_phi2 : a->an_phi1;
    p->out[P_AN0] = DRV_BIT(an & 1);
    p->out[P_AN1] = DRV_BIT(an & 2);
    p->out[P_AN2] = DRV_BIT(an & 4);
    p->out[P_PHI0] = DRV_BIT(c->phi0);
    p->out[P_HALT] = DRV_BIT(!a->halt_active);
    p->out[P_REF] = DRV_BIT(!a->ref_active);
    p->out[P_RDY] = a->wsync_halt ? DRV_LO : DRV_Z;
    p->out[P_NMI] = a->nmi_pulse ? DRV_LO : DRV_Z;
    chip_out_bus(p, addr_pins, 16, a->dma_addr, a->halt_active);
    uint16_t addr = (uint16_t)chip_in_bus(p, addr_pins, 16);
    bool rd = !a->halt_active && chip_in(p, P_RW) && chip_in(p, P_PHI2) && mine(addr);
    chip_out_bus(p, data_pins, 8, rd ? antic_read(a, (uint8_t)addr) : 0, rd);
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
        antic_reset(&c->an);
        c->phi0 = c->fphi0 = false;
    }
    bool f = chip_in(p, P_FPHI0);
    if (f != c->fphi0) {
        c->fphi0 = f;
        if (f) {
            c->phi0 = !c->phi0;
            if (!c->phi0)
                antic_cycle_end(b, chip_in(p, P_RW), (uint16_t)chip_in_bus(p, addr_pins, 16),
                                (uint8_t)chip_in_bus(p, data_pins, 8), !chip_in(p, P_RNMI), !chip_in(p, P_LP),
                                !chip_in(p, P_RES), NULL);
        }
    }
    drive(c);
}

block_t *antic_chip_create(void) {
    chip_t *c = calloc(1, sizeof *c);
    if (!c) return NULL;
    c->blk.cls = &ANTIC_BLOCK;
    c->blk.self = c;
    snprintf(c->blk.name, sizeof c->blk.name, "ANTIC");
    if (!port_init_wires(&c->pins, &c->blk, "PINS", "pins-dip40", 40)) { free(c); return NULL; }
    c->blk.ports = &c->pins;
    c->blk.nports = 1;
    antic_init(&c->an);
    return &c->blk;
}

static void chip_power(block_t *b, bool on) {
    chip_t *c = self(b);
    if (on && !c->powered) {
        antic_reset(&c->an);
        c->phi0 = c->fphi0 = false;
    }
    c->powered = on;
}

static void chip_destroy(block_t *b) {
    chip_t *c = self(b);
    port_free(&c->pins);
    free(c);
}

/* Save states: the chip's registers and counters, and what it last took from its pins. */
static void chip_save(block_t *b, state_out_t *o) {
    state_put_struct(o, "ANTIC", b->self, offsetof(chip_t, an), sizeof(chip_t), NULL, 0);
}

static const char *chip_load(block_t *b, state_in_t *in) {
    state_get_struct(in, "ANTIC", b->self, offsetof(chip_t, an), sizeof(chip_t), NULL, 0);
    return NULL;
}

const block_class_t ANTIC_BLOCK = {
    .type = "antic", .title = "ANTIC",
    .create = antic_chip_create, .destroy = chip_destroy, .power = chip_power, .settle = chip_settle,
    .state_version = 1, .save = chip_save, .load = chip_load,
};
