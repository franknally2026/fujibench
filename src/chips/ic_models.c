/* ic_models.c - pin-level IC and passive component models for the Atari 800. */
#include "ic_models.h"
#include <stdlib.h>
#include <string.h>

void ic_bind_type(net_sim_t *s, int part_idx, const ic_type_t *t) {
    sim_part_t *p = &s->parts[part_idx];
    p->name = t->name;
    p->eval = t->eval;
    p->commit = t->commit;
    p->reset = t->reset;
    p->tech = (uint8_t)t->tech;
    if (t->state_size) { p->state = calloc(1, t->state_size); p->state_size = t->state_size; }

    char *copy = strdup(t->pins), *save = NULL;
    int number = 1;
    for (char *tok = strtok_r(copy, " ", &save); tok; tok = strtok_r(NULL, " ", &save), number++) {
        char *colon = strchr(tok, ':');
        uint8_t flags = 0;
        if (colon) {
            *colon = 0;
            switch (colon[1]) {
            case 'T': flags = PIN_TTL | PIN_SENSE | PIN_IN; break;
            case 'M': flags = PIN_SENSE | PIN_IN; break;
            case 'm': flags = PIN_IN; break;
            case 't': flags = PIN_TTL | PIN_IN; break;
            case 'O': flags = PIN_OUT; break;
            case 'B': flags = PIN_IN | PIN_OUT; break;
            case 'X': flags = PIN_SENSE | PIN_IN | PIN_OUT; break;
            case 'P': flags = PIN_POWER; break;
            case 'S': flags = PIN_SENSE | PIN_SWITCH | PIN_IN | PIN_OUT; break;
            default:  flags = 0; break;
            }
        }
        int pi = part_pin(p, number);
        if (pi >= 0) {
            free((char *)s->pin_names[pi]);
            s->pin_names[pi] = strdup(tok);
            s->pins[pi].flags = flags;
        }
    }
    free(copy);
}

unsigned ic_read_bus(net_sim_t *s, sim_part_t *p, const int *pins, int n) {
    return net_sim_read_group(s, p, pins, n);
}

void ic_drive_bus(net_sim_t *s, sim_part_t *p, const int *pins, int n, unsigned v, bool enable) {
    for (int i = 0; i < n; i++)
        pin_out(s, p, pins[i], enable ? DRV_BIT((v >> i) & 1) : DRV_Z);
}

/* ------------------------------------------------------------------------ */
/* Standard 74LSxx TTL Gates                                                 */
/* ------------------------------------------------------------------------ */

static const int quad_std[4][3] = { {1, 2, 3}, {4, 5, 6}, {9, 10, 8}, {12, 13, 11} };

/* 74LS00: quad 2-input NAND (Z402 on Personality Card). */
static void ls00_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 4; i++)
        pin_out(s, p, quad_std[i][2],
                DRV_BIT(!(pin_in(s, p, quad_std[i][0]) && pin_in(s, p, quad_std[i][1]))));
}
const ic_type_t IC_74LS00 = {
    "74LS00",
    "1A:T 1B:T 1Y:O 2A:T 2B:T 2Y:O GND:P 3Y:O 3A:T 3B:T 4Y:O 4A:T 4B:T VCC:P",
    ls00_eval, 0, 0, 0, TECH_TTL
};

/* 74LS02: quad 2-input NOR (Z301 on CPU Card; note pinout differs from 74LS00: Y is 1,4,10,13.). */
static const int quad_nor[4][3] = { {2, 3, 1}, {5, 6, 4}, {8, 9, 10}, {11, 12, 13} };
static void ls02_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 4; i++)
        pin_out(s, p, quad_nor[i][2],
                DRV_BIT(!(pin_in(s, p, quad_nor[i][0]) || pin_in(s, p, quad_nor[i][1]))));
}
const ic_type_t IC_74LS02 = {
    "74LS02",
    "1Y:O 1A:T 1B:T 2Y:O 2A:T 2B:T GND:P 3A:T 3B:T 3Y:O 4A:T 4B:T 4Y:O VCC:P",
    ls02_eval, 0, 0, 0, TECH_TTL
};

/* 74LS09: quad 2-input AND with OPEN-COLLECTOR outputs (Z403 on Personality Card). */
static void ls09_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 4; i++) {
        bool high = pin_in(s, p, quad_std[i][0]) && pin_in(s, p, quad_std[i][1]);
        pin_out(s, p, quad_std[i][2], high ? DRV_Z : DRV_LO);
    }
}
const ic_type_t IC_74LS09 = {
    "74LS09",
    "1A:T 1B:T 1Y:O 2A:T 2B:T 2Y:O GND:P 3Y:O 3A:T 3B:T 4Y:O 4A:T 4B:T VCC:P",
    ls09_eval, 0, 0, 0, TECH_TTL_OC
};

/* 74LS07: hex buffer, open collector (FujiNet SIO buffers U3/U4). Y sinks while A is low. */
static const int hex_buf[6][2] = { {1, 2}, {3, 4}, {5, 6}, {9, 8}, {11, 10}, {13, 12} };
static void ls07_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 6; i++)
        pin_out(s, p, hex_buf[i][1], pin_in(s, p, hex_buf[i][0]) ? DRV_Z : DRV_LO);
}
const ic_type_t IC_74LS07 = {
    "74LS07",
    "1A:T 1Y:O 2A:T 2Y:O 3A:T 3Y:O GND:P 4Y:O 4A:T 5Y:O 5A:T 6Y:O 6A:T VCC:P",
    ls07_eval, 0, 0, 0, TECH_TTL_OC
};

/* 74LS10: triple 3-input NAND (Z501 on each 16K RAM Card). */
static const int triple_nand[3][4] = { {1, 2, 13, 12}, {3, 4, 5, 6}, {9, 10, 11, 8} };
static void ls10_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 3; i++) {
        bool all = pin_in(s, p, triple_nand[i][0]) &&
                   pin_in(s, p, triple_nand[i][1]) &&
                   pin_in(s, p, triple_nand[i][2]);
        pin_out(s, p, triple_nand[i][3], DRV_BIT(!all));
    }
}
const ic_type_t IC_74LS10 = {
    "74LS10",
    "1A:T 1B:T 2A:T 2B:T 2C:T 2Y:O GND:P 3Y:O 3A:T 3B:T 3C:T 1Y:O 1C:T VCC:P",
    ls10_eval, 0, 0, 0, TECH_TTL
};

/* 74LS32: quad 2-input OR (Z102 on Motherboard). */
static void ls32_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 4; i++)
        pin_out(s, p, quad_std[i][2],
                DRV_BIT(pin_in(s, p, quad_std[i][0]) || pin_in(s, p, quad_std[i][1])));
}
const ic_type_t IC_74LS32 = {
    "74LS32",
    "1A:T 1B:T 1Y:O 2A:T 2B:T 2Y:O GND:P 3Y:O 3A:T 3B:T 4Y:O 4A:T 4B:T VCC:P",
    ls32_eval, 0, 0, 0, TECH_TTL
};

/* 74LS42: BCD-to-decimal 4-to-10 active-low decoder (Z101 on Motherboard).
 * Inputs: A=pin 15 (weight 1), B=pin 14 (weight 2), C=pin 13 (weight 4), D=pin 12 (weight 8).
 * Outputs Y0..Y9: pins 1, 2, 3, 4, 5, 6, 7, 9, 10, 11. */
static const int ls42_outs[10] = { 1, 2, 3, 4, 5, 6, 7, 9, 10, 11 };
static void ls42_eval(net_sim_t *s, sim_part_t *p) {
    unsigned sel = (unsigned)pin_in(s, p, 15) |
                   ((unsigned)pin_in(s, p, 14) << 1) |
                   ((unsigned)pin_in(s, p, 13) << 2) |
                   ((unsigned)pin_in(s, p, 12) << 3);
    for (unsigned i = 0; i < 10; i++)
        pin_out(s, p, ls42_outs[i], DRV_BIT(sel != i));
}
const ic_type_t IC_74LS42 = {
    "74LS42",
    "Y0:O Y1:O Y2:O Y3:O Y4:O Y5:O Y6:O GND:P Y7:O Y8:O Y9:O D:T C:T B:T A:T VCC:P",
    ls42_eval, 0, 0, 0, TECH_TTL
};

/* 74LS138: 3-to-8 active-low decoder (Z401 on Personality Card).
 * Enabled when G1(6)=1, /G2A(4)=0, /G2B(5)=0. Select: A(1), B(2), C(3).
 * Outputs Y0..Y7: pins 15, 14, 13, 12, 11, 10, 9, 7. */
static const int ls138_outs[8] = { 15, 14, 13, 12, 11, 10, 9, 7 };
static void ls138_eval(net_sim_t *s, sim_part_t *p) {
    bool en = pin_in(s, p, 6) && !pin_in(s, p, 4) && !pin_in(s, p, 5);
    unsigned sel = (unsigned)pin_in(s, p, 1) |
                   ((unsigned)pin_in(s, p, 2) << 1) |
                   ((unsigned)pin_in(s, p, 3) << 2);
    for (unsigned i = 0; i < 8; i++)
        pin_out(s, p, ls138_outs[i], DRV_BIT(!(en && sel == i)));
}
const ic_type_t IC_74LS138 = {
    "74LS138",
    "A:T B:T C:T /G2A:T /G2B:T G1:T Y7:O GND:P Y6:O Y5:O Y4:O Y3:O Y2:O Y1:O Y0:O VCC:P",
    ls138_eval, 0, 0, 0, TECH_TTL
};

/* 74LS158: quad 2-to-1 inverting multiplexer (Z503, Z504 on 16K RAM Cards).
 * SEL(1)=0 selects A, SEL(1)=1 selects B; /G(15)=0 enables; when /G=1, inverted outputs are HIGH (1). */
static const int ls158_a[4] = { 2, 5, 11, 14 };
static const int ls158_b[4] = { 3, 6, 10, 13 };
static const int ls158_y[4] = { 4, 7,  9, 12 };
typedef struct { int32_t cache; } ls158_state_t;

static void ls158_eval(net_sim_t *s, sim_part_t *p) {
    ls158_state_t *st = p->state;
    bool en = !pin_in(s, p, 15);
    unsigned val = 0xF;
    if (en) {
        int sel = pin_in(s, p, 1);
        val = (~ic_read_bus(s, p, sel ? ls158_b : ls158_a, 4)) & 0xFu;
    }
    ic_drive_bus_cached(s, p, ls158_y, 4, val, true, &st->cache);
}
const ic_type_t IC_74LS158 = {
    "74LS158",
    "S:T 1A:t 1B:t 1Y:O 2A:t 2B:t 2Y:O GND:P 3Y:O 3B:t 3A:T 4Y:O 4B:t 4A:t /G:T VCC:P",
    ls158_eval, 0, 0, sizeof(ls158_state_t), TECH_TTL
};

/* 74LS74: dual positive-edge-triggered D flip-flop with asynchronous active-low
 * preset (/PR) and clear (/CLR) (Z302 on CPU Card).
 * Note: in 74LS74, if both /PR=0 and /CLR=0 simultaneously, BOTH Q and /Q go HIGH (1). */
static const int ls74_ff[2][6] = {
    /* /CLR, D, CLK, /PR, Q, /Q */
    { 1,  2,  3,  4, 5, 6 },
    { 13, 12, 11, 10, 9, 8 },
};
static void ls74_eval(net_sim_t *s, sim_part_t *p) {
    ls74_state_t *st = p->state;
    for (int i = 0; i < 2; i++) {
        int nclr = pin_in(s, p, ls74_ff[i][0]);
        int npr  = pin_in(s, p, ls74_ff[i][3]);
        uint8_t q = st->q[i], nq = st->nq[i];
        if (!npr && !nclr) { q = 1; nq = 1; }
        else if (!npr)     { q = 1; nq = 0; }
        else if (!nclr)    { q = 0; nq = 1; }
        pin_out(s, p, ls74_ff[i][4], DRV_BIT(q));
        pin_out(s, p, ls74_ff[i][5], DRV_BIT(nq));
    }
}
static void ls74_commit(net_sim_t *s, sim_part_t *p) {
    ls74_state_t *st = p->state;
    bool changed = false;
    for (int i = 0; i < 2; i++) {
        int nclr = pin_in(s, p, ls74_ff[i][0]);
        int d    = pin_in(s, p, ls74_ff[i][1]);
        int clk  = pin_in(s, p, ls74_ff[i][2]);
        int npr  = pin_in(s, p, ls74_ff[i][3]);
        uint8_t q = st->q[i], nq = st->nq[i];
        if (!npr && !nclr) { q = 1; nq = 1; }
        else if (!npr)     { q = 1; nq = 0; }
        else if (!nclr)    { q = 0; nq = 1; }
        else if (!st->clk_prev[i] && clk) {
            q = (uint8_t)d;
            nq = (uint8_t)!d;
        }
        st->clk_prev[i] = (uint8_t)clk;
        if (q != st->q[i] || nq != st->nq[i]) {
            st->q[i] = q;
            st->nq[i] = nq;
            changed = true;
        }
    }
    if (changed) net_sim_mark_dirty(s, (int)(p - s->parts));
}
static void ls74_reset(net_sim_t *s, sim_part_t *p) {
    (void)s;
    ls74_state_t *st = p->state;
    st->q[0] = 0; st->nq[0] = 1; st->clk_prev[0] = 0;
    st->q[1] = 0; st->nq[1] = 1; st->clk_prev[1] = 0;
}
const ic_type_t IC_74LS74 = {
    "74LS74",
    "/1CLR:T 1D:t 1CK:t /1PR:T 1Q:O /1Q:O GND:P /2Q:O 2Q:O /2PR:T 2CK:t 2D:t /2CLR:T VCC:P",
    ls74_eval, ls74_commit, ls74_reset, sizeof(ls74_state_t), TECH_TTL
};

/* 74LS244: octal tri-state non-inverting buffer (Z303/Z304 on CPU Card, Z502 on RAM Cards).
 * Section 1 (/1G = pin 1):  1A1..4 = {2, 4, 6, 8}   -> 1Y1..4 = {18, 16, 14, 12}
 * Section 2 (/2G = pin 19): 2A1..4 = {11, 13, 15, 17} -> 2Y1..4 = {9, 7, 5, 3} */
static const int ls244_1a[4] = { 2, 4, 6, 8 },     ls244_1y[4] = { 18, 16, 14, 12 };
static const int ls244_2a[4] = { 11, 13, 15, 17 }, ls244_2y[4] = { 9, 7, 5, 3 };
typedef struct { int32_t c1, c2; } ls244_state_t;

static void ls244_eval(net_sim_t *s, sim_part_t *p) {
    ls244_state_t *st = p->state;
    bool en1 = !pin_in(s, p, 1);
    bool en2 = !pin_in(s, p, 19);
    unsigned v1 = en1 ? ic_read_bus(s, p, ls244_1a, 4) : 0;
    unsigned v2 = en2 ? ic_read_bus(s, p, ls244_2a, 4) : 0;
    ic_drive_bus_cached(s, p, ls244_1y, 4, v1, en1, &st->c1);
    ic_drive_bus_cached(s, p, ls244_2y, 4, v2, en2, &st->c2);
}
const ic_type_t IC_74LS244 = {
    "74LS244",
    "/1G:T 1A1:T 2Y4:O 1A2:T 2Y3:O 1A3:T 2Y2:O 1A4:T 2Y1:O GND:P "
    "2A1:T 1Y4:O 2A2:T 1Y3:O 2A3:T 1Y2:O 2A4:T 1Y1:O /2G:T VCC:P",
    ls244_eval, 0, 0, sizeof(ls244_state_t), TECH_TTL
};

/* 74LS243: quad bidirectional bus transceiver (Z105, Z106 on Motherboard).
 * Pin 1 = /GAB (low enables A -> B), Pin 13 = GBA (high enables B -> A).
 * A1..A4 = pins {3, 4, 5, 6}, B1..B4 = pins {11, 10, 9, 8}.
 * Note: we inspect the external drive on the source side (excluding our own
 * transceiver pin) so switching directions never latches onto stale self-drive. */
static const int ls243_a[4] = { 3, 4, 5, 6 };
static const int ls243_b[4] = { 11, 10, 9, 8 };
typedef struct { uint8_t was_active; } ls243_state_t;

static int read_external_ttl(net_sim_t *s, int pin) {
    if (pin < 0) return 1;
    const sim_pin_t *p = &s->pins[pin];
    if (p->fault == PF_OPEN || p->root < 0) return 1;
    drive_t ext = net_sim_drive_except(s, pin, pin);
    if ((ext >> 1) == S_Z) return 1;    /* TTL input on undriven bus reads high */
    return ext & 1;
}

static void ls243_eval(net_sim_t *s, sim_part_t *p) {
    ls243_state_t *st = p->state;
    bool ab = !pin_in(s, p, 1);     /* /GAB low: A -> B */
    bool ba = pin_in(s, p, 13);     /* GBA high: B -> A */
    if (!ab && !ba) {
        if (!st->was_active) return;
        st->was_active = 0;
        for (int i = 0; i < 4; i++) {
            net_sim_drive(s, part_pin(p, ls243_b[i]), DRV_Z);
            net_sim_drive(s, part_pin(p, ls243_a[i]), DRV_Z);
        }
        return;
    }
    st->was_active = 1;
    for (int i = 0; i < 4; i++) {
        int pa = part_pin(p, ls243_a[i]);
        int pb = part_pin(p, ls243_b[i]);
        net_sim_drive(s, pb, ab ? DRV_BIT(read_external_ttl(s, pa)) : DRV_Z);
        net_sim_drive(s, pa, ba ? DRV_BIT(read_external_ttl(s, pb)) : DRV_Z);
    }
}
const ic_type_t IC_74LS243 = {
    "74LS243",
    "/GAB:T NC:O A1:S A2:S A3:S A4:S GND:P B4:S B3:S B2:S B1:S NC:O GBA:T VCC:P",
    ls243_eval, 0, 0, sizeof(ls243_state_t), TECH_TTL
};

/* ------------------------------------------------------------------------ */
/* CMOS Chips: CD4050B & CD4051B                                             */
/* ------------------------------------------------------------------------ */

/* CD4050B: hex non-inverting CMOS buffer (A103 on Motherboard).
 * Pin 1 = VDD, Pin 8 = VSS, 13/16 = NC.
 * Gates (in -> out): (3->2), (5->4), (7->6), (9->10), (11->12), (14->15). */
static const int cd4050_gates[6][2] = {
    {3, 2}, {5, 4}, {7, 6}, {9, 10}, {11, 12}, {14, 15}
};
static void cd4050_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 6; i++)
        pin_out(s, p, cd4050_gates[i][1], DRV_BIT(pin_in(s, p, cd4050_gates[i][0])));
}
const ic_type_t IC_CD4050 = {
    "CD4050",
    "VDD:P 1Y:O 1A:M 2Y:O 2A:M 3Y:O 3A:M VSS:P 4A:M 4Y:O 5A:M 5Y:O NC:O 6A:M 6Y:O NC:O",
    cd4050_eval, 0, 0, 0, TECH_CMOS
};

/* CD4051B: single 8-channel bidirectional CMOS analog multiplexer (Z103, Z104).
 * Select: A(11), B(10), C(9); Inhibit: INH(6). Common: X(3).
 * Channels X0..X7: pins { 13, 14, 15, 12, 1, 5, 2, 4 }.
 * When INH=0, channel[ABC] and common X pass drives bidirectionally. */
static const int cd4051_ch[8] = { 13, 14, 15, 12, 1, 5, 2, 4 };
static void cd4051_eval(net_sim_t *s, sim_part_t *p) {
    bool en = !pin_in(s, p, 6);
    int sel = pin_in(s, p, 11) | (pin_in(s, p, 10) << 1) | (pin_in(s, p, 9) << 2);
    int px = part_pin(p, 3);
    drive_t to_x = DRV_Z;
    for (int c = 0; c < 8; c++) {
        int pc = part_pin(p, cd4051_ch[c]);
        if (en && c == sel && px >= 0 && pc >= 0) {
            drive_t from_x = net_sim_drive_except(s, px, px);
            drive_t from_c = net_sim_drive_except(s, pc, pc);
            /* Series ~200-ohm CMOS transmission gate: weaken SUPPLY/STRONG to S_RES
             * so a key switch cannot short rails across two muxes if faulted, while
             * still easily overcoming the 47K R127 pull-up on /KR1. */
            int sx = from_x >> 1, sc = from_c >> 1;
            drive_t dx = sx >= S_STRONG ? DRIVE(S_RES, from_x & 1) : from_x;
            drive_t dc = sc >= S_STRONG ? DRIVE(S_RES, from_c & 1) : from_c;
            net_sim_drive(s, pc, dx);
            to_x = dc;
        } else {
            net_sim_drive(s, pc, DRV_Z);
        }
    }
    net_sim_drive(s, px, to_x);
}
const ic_type_t IC_CD4051 = {
    "CD4051",
    "X4:S X6:S X:S X7:S X5:S INH:M VEE:P VSS:P C:M B:M A:M X3:S X0:S X1:S X2:S VDD:P",
    cd4051_eval, 0, 0, 0, TECH_CMOS
};

/* ------------------------------------------------------------------------ */
/* Memories: 4116 DRAM (16K x 1) and Personality Mask ROMs                   */
/* ------------------------------------------------------------------------ */

static const int dram4116_addr[7] = { 5, 7, 6, 12, 11, 10, 13 };

static void dram4116_eval(net_sim_t *s, sim_part_t *p) {
    dram4116_state_t *st = p->state;
    pin_out(s, p, 14, st->out_en ? DRV_BIT(st->out_bit) : DRV_Z);
}

/* Note on Atari 800 4116 write timing:
 * The Atari 800 uses LATE WRITE (R/W_LATE via Z102 OR /WRITIME): /RAS falls in
 * PHI1, /CAS falls at the start of PHI2, and /WRITE (pin 3) pulses LOW ~100ns
 * into PHI2 while /CAS is ALREADY LOW.
 * Supporting both early-write (/WE low at /CAS falling edge) AND late-write
 * (/WE low while /RAS=0 and /CAS=0) models the real 4116 datasheet behavior. */
static void dram4116_commit(net_sim_t *s, sim_part_t *p) {
    dram4116_state_t *st = p->state;
    int ras = pin_in(s, p, 4);
    /* Fast path: on the two unselected 16K RAM cards (16 of the 24 DRAM chips),
     * /RAS stays HIGH continuously; skip reading /CAS, /WE, and 7 address pins. */
    if (ras && st->ras_prev && !st->out_en) {
        st->cas_prev = 1;
        p->bank_idle = 1;
        return;
    }
    int cas = pin_in(s, p, 15), we = pin_in(s, p, 3);
    uint8_t prev_en = st->out_en, prev_bit = st->out_bit;

    if (st->ras_prev && !ras)
        st->row = (uint8_t)ic_read_bus(s, p, dram4116_addr, 7);

    if (st->cas_prev && !cas && !ras) {
        st->col = (uint8_t)ic_read_bus(s, p, dram4116_addr, 7);
        int cell = ((int)st->row << 7) | st->col;
        if (!we) {
            st->cells[cell] = (uint8_t)pin_in(s, p, 2);
            st->out_en = 0;
        } else {
            st->out_en = 1;
            st->out_bit = st->cells[cell];
        }
    } else if (!ras && !cas && !we) {
        /* Late write (read-modify-write / delayed /WRITE while /CAS is low). */
        int cell = ((int)st->row << 7) | st->col;
        st->cells[cell] = (uint8_t)pin_in(s, p, 2);
        st->out_en = 0;
    }

    if (cas) st->out_en = 0;
    st->ras_prev = (uint8_t)ras;
    st->cas_prev = (uint8_t)cas;
    p->bank_idle = (uint8_t)(ras && !st->out_en);
    if (st->out_en != prev_en || st->out_bit != prev_bit)
        net_sim_mark_dirty(s, (int)(p - s->parts));
}

static void dram4116_reset(net_sim_t *s, sim_part_t *p) {
    (void)s;
    dram4116_state_t *st = p->state;
    for (int i = 0; i < 16384; i++)
        st->cells[i] = (i & 64) ? 1 : 0;
    st->ras_prev = st->cas_prev = 1;
    st->out_en = 0;
    p->ras_pin_first = part_pin(p, 4);
    p->bank_idle = 1;
}

const ic_type_t IC_4116 = {
    "4116",
    "VBB:P DIN:m /WE:m /RAS:m A0:m A2:m A1:m VDD:P VCC:P A5:m A4:m A3:m A6:m DOUT:O /CAS:m VSS:P",
    dram4116_eval, dram4116_commit, dram4116_reset, sizeof(dram4116_state_t), TECH_NMOS
};

/* Personality Card 24-pin Mask ROMs:
 *   A401 (CO14599, 4K ROM F, $F000-$FFFF): /CS1(20)=0, CS2(21)=1
 *   A403 (CO12499, 4K ROM E, $E000-$EFFF): /CS1(20)=0, /CS2(21)=0
 *   A402 (CO12399, 2K Math,  $D800-$DFFF): /CS1(20)=0, CS2(21)=1, CS3(18)=1 */
static const int rom24_addr[12] = { 8, 7, 6, 5, 4, 3, 2, 1, 23, 22, 19, 18 };
static const int rom24_data[8]  = { 9, 10, 11, 13, 14, 15, 16, 17 };

static void rom4k_hi_eval(net_sim_t *s, sim_part_t *p) {
    rom_chip_state_t *st = p->state;
    bool sel = !pin_in(s, p, 20) && pin_in(s, p, 21);
    unsigned addr = sel ? ic_read_bus(s, p, rom24_addr, 12) : 0;
    ic_drive_bus_cached(s, p, rom24_data, 8, st->data ? st->data[addr] : 0xFF, sel, &st->out_cache);
}

static void rom4k_lo_eval(net_sim_t *s, sim_part_t *p) {
    rom_chip_state_t *st = p->state;
    bool sel = !pin_in(s, p, 20) && !pin_in(s, p, 21);
    unsigned addr = sel ? ic_read_bus(s, p, rom24_addr, 12) : 0;
    ic_drive_bus_cached(s, p, rom24_data, 8, st->data ? st->data[addr] : 0xFF, sel, &st->out_cache);
}

static void rom2k_hi_eval(net_sim_t *s, sim_part_t *p) {
    rom_chip_state_t *st = p->state;
    bool sel = !pin_in(s, p, 20) && pin_in(s, p, 21) && pin_in(s, p, 18);
    unsigned addr = sel ? ic_read_bus(s, p, rom24_addr, 11) : 0;
    ic_drive_bus_cached(s, p, rom24_data, 8, st->data ? st->data[addr] : 0xFF, sel, &st->out_cache);
}

const ic_type_t IC_ROM_4K_HI = {
    "2332 ROM",
    "A7:m A6:m A5:m A4:m A3:m A2:m A1:m A0:m D0:O D1:O D2:O VSS:P D3:O D4:O D5:O D6:O "
    "D7:O A11:m A10:m /CS1:M CS2:M A9:m A8:m VCC:P",
    rom4k_hi_eval, 0, 0, sizeof(rom_chip_state_t), TECH_NMOS
};

const ic_type_t IC_ROM_4K_LO = {
    "2332 ROM",
    "A7:m A6:m A5:m A4:m A3:m A2:m A1:m A0:m D0:O D1:O D2:O VSS:P D3:O D4:O D5:O D6:O "
    "D7:O A11:m A10:m /CS1:M /CS2:M A9:m A8:m VCC:P",
    rom4k_lo_eval, 0, 0, sizeof(rom_chip_state_t), TECH_NMOS
};

const ic_type_t IC_ROM_2K_HI = {
    "2316 ROM",
    "A7:m A6:m A5:m A4:m A3:m A2:m A1:m A0:m D0:O D1:O D2:O VSS:P D3:O D4:O D5:O D6:O "
    "D7:O CS3:M A10:m /CS1:M CS2:M A9:m A8:m VCC:P",
    rom2k_hi_eval, 0, 0, sizeof(rom_chip_state_t), TECH_NMOS
};

/* ------------------------------------------------------------------------ */
/* Power Supply Regulators, Dual Op-Amp Buffer A104, and RF Modulator A203   */
/* ------------------------------------------------------------------------ */

/* 3-pin Linear Voltage Regulators on Power Board CA014804 (Figure 2-8):
 *   A202 (7805  +5V regulator):  1=IN(AC_RAW), 2=GND, 3=OUT(+5V)
 *   A201 (78M12 +12V regulator): 1=IN(AC_RAW), 2=GND, 3=OUT(+12V)
 *   CR201 (-5V Zener bias reg):  1=IN(AC_RAW), 2=GND, 3=OUT(-5V)
 * Note: GND (pin 2) is checked explicitly in reg_eval so lifting GND or IN,
 * pulling the regulator, or opening S201/S202 shuts off that regulated rail. */
static void reg_eval(net_sim_t *s, sim_part_t *p) {
    int p_in  = part_pin(p, 1);
    int p_gnd = part_pin(p, 2);
    bool in_ok  = p_in  >= 0 && s->pins[p_in].fault  != PF_OPEN && net_sim_read(s, p_in) == 1;
    bool gnd_ok = p_gnd >= 0 && s->pins[p_gnd].fault != PF_OPEN && net_sim_read(s, p_gnd) == 0;
    pin_out(s, p, 3, (in_ok && gnd_ok) ? DRV_HI : DRV_Z);
}

const ic_type_t IC_REG_7805 = {
    "7805", "IN:M GND:M OUT:O",
    reg_eval, 0, 0, 0, TECH_NMOS
};
const ic_type_t IC_REG_78M12 = {
    "78M12", "IN:M GND:M OUT:O",
    reg_eval, 0, 0, 0, TECH_NMOS
};
/* The 1050's Q8, a 7812 in TO-220 (1.5 A; Sams names an L7812CV): 1=IN (the doubler), 2=GND,
 * 3=OUT (+12V). At net level the same as the 7805: the output is held while IN is up and GND is
 * down. The analog behaviour (dropout, ripple, current limit) is chips/reg78xx.c. */
const ic_type_t IC_REG_7812 = {
    "7812", "IN:M GND:M OUT:O",
    reg_eval, 0, 0, 0, TECH_NMOS
};
const ic_type_t IC_REG_NEG5 = {
    "-5V_REG", "IN:M GND:M OUT:O",
    reg_eval, 0, 0, 0, TECH_NMOS
};

/* CA1458 / LM358 Dual Op-Amp on Motherboard CA014829 (A104, Figure 2-6B):
 *   Section 1 (pins 2=/IN1, 3=+IN1 -> 1=OUT1): Audio summer/buffer (POKEY AUD -> COMP_AUDIO -> J115.2 -> J205.3)
 *   Section 2 (pins 6=/IN2, 5=+IN2 -> 7=OUT2): NTSC Chroma buffer (GTIA COL -> COMP_CHROMA -> J115.3 -> J205.5)
 *   Pin 8 = +12V (V+), Pin 4 = GND (V-). Losing +12V or pulling A104 kills monitor audio & color. */
static void ca1458_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 1, DRV_BIT(pin_in(s, p, 3)));
    pin_out(s, p, 7, DRV_BIT(pin_in(s, p, 5)));
}

const ic_type_t IC_CA1458 = {
    "CA1458",
    "OUT1:O 1IN-:m 1IN+:M GND:P 2IN+:M 2IN-:m OUT2:O V+:P",
    ca1458_eval, 0, 0, 0, TECH_NMOS
};

/* UM1285-8 ASTEC RF Modulator on Power Board CA014804 (A203, Figure 2-8):
 *   1=GND, 2=AUDIO, 3=+5V, 4=MOD_VIDEO, 5=RF_OUT (to J203 via S203 CH2/CH3).
 *   Modulates composite video + audio onto VHF Channel 2/3 carrier (~61.25 MHz;
 *   sampled at the 4x half-oscillator grid with live carrier phase gated by video/sync
 *   envelope so J203 RF TV Out pulses visibly on the logic probe and oscilloscope.). */
static void rf_mod_eval(net_sim_t *s, sim_part_t *p) {
    int vid = pin_in(s, p, 4);
    int aud = pin_in(s, p, 2);
    int carrier = (int)((s->cycle ^ (uint64_t)aud) & 1u);
    pin_out(s, p, 5, DRV_BIT(vid ? carrier : 1));
}

const ic_type_t IC_RF_MOD = {
    "RF_MOD",
    "GND:P AUD:M VCC:P VID:M RF:O",
    rf_mod_eval, 0, 0, 0, TECH_NMOS
};

/* Q102/Q103 + R116..R120 Composite Video & Luma Summer on Motherboard CA014829 (Figure 2-6B):
 *   1=VID_SYNC, 2=VID_LUM0, 3=VID_LUM1, 4=VID_LUM2, 5=VID_LUM3, 6=+5V, 7=VID_COMP.
 *   Sync tip pulls VID_COMP low (0); during active scan, non-black luminance / text pixels
 *   drive VID_COMP high (1), while black blanking/background drives 0. */
static void vid_mix_eval(net_sim_t *s, sim_part_t *p) {
    int sync = pin_in(s, p, 1);
    int lum_any = pin_in(s, p, 2) | pin_in(s, p, 3) | pin_in(s, p, 4) | pin_in(s, p, 5);
    pin_out(s, p, 7, DRV_BIT(sync && lum_any));
}

const ic_type_t IC_VID_MIX = {
    "VID_MIX",
    "SYNC:M LUM0:M LUM1:M LUM2:M LUM3:M VCC:P OUT:O",
    vid_mix_eval, 0, 0, 0, TECH_NMOS
};

/* ------------------------------------------------------------------------ */
/* Passive Elements (Pull-ups, Pull-downs, Delay Networks, Power-on Reset)   */
/* ------------------------------------------------------------------------ */

#define POR_HOLD_CYCLES 20000   /* ~11 ms at 1.79 MHz */

static void passive_eval(net_sim_t *s, sim_part_t *p) {
    passive_state_t *st = p->state;
    switch (st->kind) {
    case PASSIVE_PULLUP:
    case PASSIVE_PULLDOWN: {
        int lvl = (st->kind == PASSIVE_PULLUP) ? 1 : 0;
        /* Check that the supply/ground end (pin_b) is actually energized. */
        bool rail_alive = true;
        if (st->pin_b >= 0) {
            const sim_pin_t *pb = &s->pins[st->pin_b];
            if (pb->fault == PF_OPEN || pb->root < 0) {
                rail_alive = false;
            } else {
                const sim_net_t *rn = &s->nets[pb->root];
                if (st->kind == PASSIVE_PULLUP)
                    rail_alive = (rn->strength >= S_STRONG && rn->level == 1);
                else
                    rail_alive = (rn->strength >= S_STRONG && rn->level == 0);
            }
        }
        drive_t d = (p->rfault == RF_OPEN || !rail_alive) ? DRV_Z :
                    p->rfault == RF_SHORT ? DRIVE(S_SUPPLY, lvl) : DRIVE(S_PULL, lvl);
        net_sim_drive(s, st->pin_a, d);
        break;
    }
    case PASSIVE_DELAY:
        if (p->rfault == RF_OPEN)
            net_sim_drive(s, st->pin_b, DRV_Z);
        else if (p->rfault == RF_SHORT)
            net_sim_drive(s, st->pin_b, DRV_BIT(net_sim_read(s, st->pin_a)));
        else
            net_sim_drive(s, st->pin_b, DRV_BIT(st->delayed));
        break;
    case PASSIVE_POR:
        if (p->rfault == RF_OPEN)
            net_sim_drive(s, st->pin_a, DRV_LO);    /* C198 never charges if R155/R156 open. */
        else if (p->rfault == RF_SHORT)
            net_sim_drive(s, st->pin_a, DRIVE(S_SUPPLY, 1));
        else
            net_sim_drive(s, st->pin_a, s->cycle < st->por_until ? DRV_LO : DRV_PULLUP);
        break;
    default:
        break;
    }
}

static void passive_commit(net_sim_t *s, sim_part_t *p) {
    passive_state_t *st = p->state;
    if (st->kind == PASSIVE_DELAY) {
        uint8_t v = (uint8_t)net_sim_read(s, st->pin_a);
        if (v != st->delayed) {
            st->delayed = v;
            net_sim_mark_dirty(s, (int)(p - s->parts));
        }
    } else if (st->kind == PASSIVE_POR) {
        if (s->cycle == st->por_until || s->cycle == st->por_until + 1)
            net_sim_mark_dirty(s, (int)(p - s->parts));
    }
}

static void passive_reset(net_sim_t *s, sim_part_t *p) {
    passive_state_t *st = p->state;
    st->delayed = 1;
    st->por_until = s->cycle + POR_HOLD_CYCLES;
}

void passive_configure(net_sim_t *s, int part_idx, int kind, int pin_a, int pin_b) {
    if (part_idx < 0) return;
    sim_part_t *p = &s->parts[part_idx];
    passive_state_t *st = calloc(1, sizeof(passive_state_t));
    st->kind = kind;
    st->pin_a = pin_a;
    st->pin_b = pin_b;
    st->delayed = 1;
    st->por_until = POR_HOLD_CYCLES;
    p->state = st;
    p->state_size = sizeof *st;
    p->eval = passive_eval;
    if (kind == PASSIVE_DELAY) {
        s->pins[pin_a].flags = (p->rfault == RF_SHORT ? PIN_SENSE : 0) | PIN_IN;
        s->pins[pin_b].flags = PIN_OUT;
        p->commit = passive_commit;
        p->reset = passive_reset;
    } else if (kind == PASSIVE_POR) {
        s->pins[pin_a].flags = PIN_OUT;
        p->commit = passive_commit;
        p->reset = passive_reset;
    } else if (kind == PASSIVE_PULLUP || kind == PASSIVE_PULLDOWN) {
        s->pins[pin_a].flags = PIN_OUT;
        if (pin_b >= 0) s->pins[pin_b].flags = PIN_SENSE | PIN_IN;
    }
}


/* ------------------------------------------------------------------------ */
/* CMOS 4000-series glue and discrete transistors (Atari 810 boards)         */
/* ------------------------------------------------------------------------ */

/* CD4011: quad 2-input NAND (A 1,2->3  B 5,6->4  C 8,9->10  D 12,13->11). */
static const int cd_quad[4][3] = { {1, 2, 3}, {5, 6, 4}, {8, 9, 10}, {12, 13, 11} };
static void cd4011_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 4; i++)
        pin_out(s, p, cd_quad[i][2], DRV_BIT(!(pin_in(s, p, cd_quad[i][0]) && pin_in(s, p, cd_quad[i][1]))));
}
const ic_type_t IC_CD4011 = {
    "CD4011",
    "A1:M A2:M AY:O BY:O B1:M B2:M VSS:P C1:M C2:M CY:O DY:O D1:M D2:M VDD:P",
    cd4011_eval, 0, 0, 0, TECH_CMOS
};

/* CD4077: quad 2-input exclusive-NOR, same pinout as the CD4011. */
static void cd4077_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 4; i++)
        pin_out(s, p, cd_quad[i][2], DRV_BIT(pin_in(s, p, cd_quad[i][0]) == pin_in(s, p, cd_quad[i][1])));
}
const ic_type_t IC_CD4077 = {
    "CD4077",
    "A1:M A2:M AY:O BY:O B1:M B2:M VSS:P C1:M C2:M CY:O DY:O D1:M D2:M VDD:P",
    cd4077_eval, 0, 0, 0, TECH_CMOS
};

/* CD4069: hex inverter (1->2 3->4 5->6 9->8 11->10 13->12). */
static const int cd4069_io[6][2] = { {1, 2}, {3, 4}, {5, 6}, {9, 8}, {11, 10}, {13, 12} };
static void cd4069_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 6; i++)
        pin_out(s, p, cd4069_io[i][1], DRV_BIT(!pin_in(s, p, cd4069_io[i][0])));
}
const ic_type_t IC_CD4069 = {
    "CD4069",
    "1A:M 1Y:O 2A:M 2Y:O 3A:M 3Y:O VSS:P 4Y:O 4A:M 5Y:O 5A:M 6Y:O 6A:M VDD:P",
    cd4069_eval, 0, 0, 0, TECH_CMOS
};

/* CD4013: dual D flip-flop, rising-edge clocked, active-high SET and RESET.
 * FF1: Q 1, /Q 2, CLK 3, RESET 4, D 5, SET 6.  FF2: SET 8, D 9, RESET 10, CLK 11, /Q 12, Q 13.
 * The edge is caught in eval (CLK is a sensed input), so the flip-flop runs on its own clock. */
typedef struct { uint8_t q[2], clk_prev[2]; } cd4013_state_t;
static const int cd4013_ff[2][6] = { {1, 2, 3, 4, 5, 6}, {13, 12, 11, 10, 9, 8} };   /* Q /Q CLK R D S */
static void cd4013_eval(net_sim_t *s, sim_part_t *p) {
    cd4013_state_t *st = p->state;
    for (int i = 0; i < 2; i++) {
        const int *f = cd4013_ff[i];
        int clk = pin_in(s, p, f[2]), r = pin_in(s, p, f[3]), set = pin_in(s, p, f[5]);
        uint8_t q = st->q[i], nq;
        if (!st->clk_prev[i] && clk) q = (uint8_t)pin_in(s, p, f[4]);
        st->clk_prev[i] = (uint8_t)clk;
        if (r && set) { q = 1; nq = 1; }
        else if (r)   { q = 0; nq = 1; }
        else if (set) { q = 1; nq = 0; }
        else          { nq = (uint8_t)!q; }
        st->q[i] = q;
        pin_out(s, p, f[0], DRV_BIT(q));
        pin_out(s, p, f[1], DRV_BIT(nq));
    }
}
static void cd4013_reset(net_sim_t *s, sim_part_t *p) {
    (void)s;
    memset(p->state, 0, sizeof(cd4013_state_t));
}
const ic_type_t IC_CD4013 = {
    "CD4013",
    "Q1:O /Q1:O CLK1:M R1:M D1:M S1:M VSS:P S2:M D2:M R2:M CLK2:M /Q2:O Q2:O VDD:P",
    cd4013_eval, 0, cd4013_reset, sizeof(cd4013_state_t), TECH_CMOS
};

/* Level a transistor base actually sees: 1 or 0 only when something drives the net (a
 * floating base leaves the transistor off). */
int base_drive(net_sim_t *s, sim_part_t *p, int number, int need_strength) {
    int pi = part_pin(p, number);
    if (pi < 0 || s->pins[pi].fault == PF_OPEN || s->pins[pi].root < 0) return -1;
    const sim_net_t *n = &s->nets[s->pins[pi].root];
    if (n->strength < need_strength) return -1;
    return n->level;
}

/* NPN switch with its emitter at ground: the collector sinks while the base is driven high. */
static void npn_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 3, base_drive(s, p, 2, S_PULL) == 1 ? DRV_LO : DRV_Z);
}
const ic_type_t IC_NPN = { "NPN", "GND:P B:M C:O", npn_eval, 0, 0, 0, TECH_CMOS };

/* PNP switch with its emitter at the supply: the collector sources while the base is pulled
 * hard low (its base load resistor holds it off otherwise). */
static void pnp_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 3, base_drive(s, p, 2, S_STRONG) == 0 ? DRV_HI : DRV_Z);
}
const ic_type_t IC_PNP = { "PNP", "VCC:P B:M C:O", pnp_eval, 0, 0, 0, TECH_CMOS };

/* MOSFET switches on the FujiNet board: Q3 (N channel, source at ground) sinks while its gate
 * is driven high; Q2 (P channel, source at VCC) sources while its gate is pulled hard low. */
static void nfet_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 3, base_drive(s, p, 1, S_PULL) == 1 ? DRV_LO : DRV_Z);
}
const ic_type_t IC_NFET = { "NFET", "G:M GND:P D:O", nfet_eval, 0, 0, 0, TECH_CMOS };
static void pfet_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 3, base_drive(s, p, 1, S_STRONG) == 0 ? DRV_HI : DRV_Z);
}
const ic_type_t IC_PFET = { "PFET", "G:M VCC:P D:O", pfet_eval, 0, 0, 0, TECH_CMOS };

/* XC6220 3.3 V LDO (SOT-25): 1=IN 2=GND 3=CE 4=NC 5=OUT. */
static void xc6220_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 5, pin_in(s, p, 3) == 1 ? DRV_HI : DRV_Z);
}
const ic_type_t IC_XC6220 = { "XC6220", "VIN:P GND:P CE:M NC:m OUT:O", xc6220_eval, 0, 0, 0, TECH_CMOS };

/* CA3086: five NPN transistors, emitters at ground in the 810.
 *   Q1 C1 B2 E3   Q2 B4 C5 E3   Q3 B6 E7 C8   Q4 B9 E10 C11   Q5 B12 E13 C14 */
static const int ca3086_bc[5][2] = { {2, 1}, {4, 5}, {6, 8}, {9, 11}, {12, 14} };
static void ca3086_eval(net_sim_t *s, sim_part_t *p) {
    for (int i = 0; i < 5; i++)
        pin_out(s, p, ca3086_bc[i][1], base_drive(s, p, ca3086_bc[i][0], S_PULL) == 1 ? DRV_LO : DRV_Z);
}
const ic_type_t IC_CA3086 = {
    "CA3086",
    "C1:O B1:M GND:P B2:M C2:O B3:M GND:P C3:O B4:M GND:P C4:O B5:M GND:P C5:O",
    ca3086_eval, 0, 0, 0, TECH_CMOS
};
