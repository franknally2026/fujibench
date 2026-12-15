/* i8040.c - an MCS-48 microcomputer as a block: see i8040.h. */
#include "blocks/i8040/i8040.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "links/chip_pins.h"

const char I8040_PIN_LIST[] =
    "T0:B XTAL1:M XTAL2:O /RESET:t /SS:t /INT:t EA:t /RD:O /PSEN:O /WR:O ALE:O "
    "DB0:B DB1:B DB2:B DB3:B DB4:B DB5:B DB6:B DB7:B VSS:P P20:B P21:B P22:B P23:B PROG:O VDD:P "
    "P10:B P11:B P12:B P13:B P14:B P15:B P16:B P17:B P24:B P25:B P26:B P27:B T1:t VCC:P";
/* Only XTAL1 wakes the chip: it reads every other input at the end of a state. */

int i8040_port_pin(int port, int bit) {
    if (bit < 0 || bit > 7) return 0;
    switch (port) {
    case 0: return 12 + bit;
    case 1: return 27 + bit;
    case 2: return bit < 4 ? 21 + bit : 31 + bit;
    default: return 0;
    }
}

typedef struct {
    block_t  blk;
    port_t   pins;
    mcs48_t  cpu;
    mcs48_type_t type;
    uint8_t  rom[4096];                 /* the mask ROM, kept through power cycles */
    uint8_t  ram[256];                  /* the RAM, kept while VDD holds */
    bool     powered, ram_kept;
    bool     xtal1;
    int      h;                         /* XTAL1 edges into the state, 0-5 */
} chip_t;

static chip_t *self(const block_t *b) { return b->self; }

static void name_chip(chip_t *c) { snprintf(c->blk.name, sizeof c->blk.name, "%s", mcs48_type_name(c->type)); }

static uint8_t port_level(const chip_t *c, int port) {
    uint8_t v = 0;
    for (int bit = 0; bit < 8; bit++) v |= (uint8_t)(chip_in(&c->pins, i8040_port_pin(port, bit)) << bit);
    return v;
}

/* The end of a state: the levels on the inputs, then the state's work. */
static void state_ends(chip_t *c) {
    mcs48_t *m = &c->cpu;
    const port_t *p = &c->pins;
    m->in_db = port_level(c, 0);
    m->in_p1 = port_level(c, 1);
    m->in_p2 = port_level(c, 2);
    m->in_t0 = chip_in(p, I8040_P_T0);
    m->in_t1 = chip_in(p, I8040_P_T1);
    m->in_int_low = !chip_in(p, I8040_P_INT);
    m->in_ea = chip_in(p, I8040_P_EA);
    m->in_ss_low = !chip_in(p, I8040_P_SS);
    m->in_reset_low = !chip_in(p, I8040_P_RESET);
    mcs48_state(m);
}

static drive_t quasi(uint8_t level, uint8_t strong, uint8_t off, int bit) {
    if (off >> bit & 1) return DRV_Z;
    if (strong >> bit & 1) return DRV_BIT(level >> bit & 1);
    return (level >> bit & 1) ? DRV_PULLUP : DRV_LO;
}

static void drive(chip_t *c) {
    port_t *p = &c->pins;
    mcs48_pins_t o;
    mcs48_pins(&c->cpu, c->h, &o);
    p->out[I8040_P_ALE] = DRV_BIT(o.ale);
    p->out[I8040_P_PSEN] = DRV_BIT(o.psen);
    p->out[I8040_P_RD] = DRV_BIT(o.rd);
    p->out[I8040_P_WR] = DRV_BIT(o.wr);
    p->out[I8040_P_PROG] = DRV_BIT(o.prog);
    for (int bit = 0; bit < 8; bit++) {
        p->out[i8040_port_pin(0, bit)] = o.db_out ? DRV_BIT(o.db >> bit & 1) : DRV_Z;
        p->out[i8040_port_pin(1, bit)] = quasi(o.p1, o.p1_strong, 0, bit);
        p->out[i8040_port_pin(2, bit)] = quasi(o.p2, o.p2_strong, o.p2_off, bit);
    }
    p->out[I8040_P_T0] = o.t0_out ? DRV_BIT(o.t0) : DRV_Z;
    p->out[I8040_P_XTAL2] = DRV_Z;
}

/* A new chip of the type, with its ROM and whatever RAM survived. */
static void power_up(chip_t *c) {
    mcs48_init(&c->cpu, c->type);
    if (c->cpu.rom_size) memcpy(c->cpu.rom, c->rom, (size_t)c->cpu.rom_size);
    if (c->ram_kept) memcpy(c->cpu.ram, c->ram, sizeof c->ram);
    c->ram_kept = false;
    c->h = 0;
}

static void chip_settle(block_t *b) {
    chip_t *c = self(b);
    port_t *p = &c->pins;
    bool vdd = chip_in(p, I8040_P_VDD) && !chip_in(p, I8040_P_VSS);
    if (!chip_powered(p, I8040_P_VCC, I8040_P_VSS) || !vdd) {
        if (c->powered) {
            /* UM 2-13: VDD alone keeps the RAM */
            c->ram_kept = vdd;
            if (vdd) memcpy(c->ram, c->cpu.ram, sizeof c->ram);
        }
        if (!vdd) c->ram_kept = false;
        c->powered = false;
        chip_release(p);
        return;
    }
    if (!c->powered) {
        c->powered = true;
        power_up(c);
        c->xtal1 = chip_in(p, I8040_P_XTAL1);
    }
    bool x = chip_in(p, I8040_P_XTAL1);
    if (x != c->xtal1) {
        c->xtal1 = x;
        if (++c->h == 6) { c->h = 0; state_ends(c); }
    }
    drive(c);
}

static void chip_power(block_t *b, bool on) {
    if (!on) { chip_t *c = self(b); c->powered = false; c->ram_kept = false; }
}

const char *i8040_block_load_rom(block_t *b, const uint8_t *rom, size_t len) {
    chip_t *c = self(b);
    int size = mcs48_rom_size(c->type);
    static char why[64];
    if (size == 0) { snprintf(why, sizeof why, "the %s has no ROM", mcs48_type_name(c->type)); return why; }
    if (len != (size_t)size) { snprintf(why, sizeof why, "the %s's mask ROM is %d bytes", mcs48_type_name(c->type), size); return why; }
    memcpy(c->rom, rom, len);
    memcpy(c->cpu.rom, rom, len);
    return NULL;
}

static const char *chip_set(block_t *b, const char *key, const char *value) {
    chip_t *c = self(b);
    if (!strcmp(key, "type")) {
        mcs48_type_t t;
        if (!mcs48_type_from_name(value, &t)) return "the type is 8048, 8049, 8050, 8035, 8039 or 8040";
        if (t != c->type) {
            /* another chip in the socket: its own (empty) ROM, nothing remembered */
            c->type = t;
            memset(c->rom, 0, sizeof c->rom);
            c->ram_kept = false;
            mcs48_init(&c->cpu, t);
            c->powered = false;
            name_chip(c);
        }
        return NULL;
    }
    if (strcmp(key, "rom")) return "unknown parameter";
    FILE *f = fopen(value, "rb");
    if (!f) return "cannot open the ROM file";
    uint8_t buf[4096 + 1];
    size_t n = fread(buf, 1, sizeof buf, f);
    fclose(f);
    return i8040_block_load_rom(b, buf, n);
}

block_t *i8040_create(void) {
    chip_t *c = calloc(1, sizeof *c);
    if (!c) return NULL;
    c->blk.cls = &I8040_BLOCK;
    c->blk.self = c;
    c->type = MCS48_8040;
    name_chip(c);
    mcs48_init(&c->cpu, c->type);
    if (!port_init_wires(&c->pins, &c->blk, "PINS", "pins-dip40", 40)) { free(c); return NULL; }
    c->blk.ports = &c->pins;
    c->blk.nports = 1;
    return &c->blk;
}

static void chip_destroy(block_t *b) {
    chip_t *c = self(b);
    port_free(&c->pins);
    free(c);
}

const mcs48_t *i8040_block_cpu(const block_t *b) { return &self(b)->cpu; }
mcs48_t *i8040_block_cpu_rw(block_t *b) { return &self(b)->cpu; }

const block_class_t I8040_BLOCK = {
    .type = "i8040", .title = "Intel 8040 microcomputer (MCS-48)",
    .create = i8040_create, .destroy = chip_destroy, .power = chip_power, .settle = chip_settle,
    .set = chip_set,
};
