/* atari130xe.c - the Atari 130XE main board on the bench (C070067, NTSC build).
 *
 * Compiled as part of atari800.c, after atari800xl.c: the 130XE runs as an XL (a->xl) with a->xe
 * set, and shares the XL's bus cycle, chip callbacks and taps. This file holds what its board
 * does differently:
 *   - U6 FREDDIE (C061991) replaces the XL's address muxes, delay line, /RAS-/CAS gate and latch.
 *   - U34 and U35 bank the second 64K into $4000-$7FFF from PORTB bits 2-5, for the CPU and
 *     ANTIC separately. Two builds, the computer's parameter "emmu": "pal" (default), U34 a
 *     PAL16L8 with U35 (74LS95) latching HALT; "custom", U34 Atari's own C025953, which latches
 *     HALT itself, and U35 not fitted (XE Field Service Manual, Figure 2-1: "U35 is an alternate
 *     for the custom array and must be used in combination with PAL16L8 or GAL16V8").
 *   - U9-U16 hold the main 64K on /CASlow, U26-U33 the extended 64K on /CAShigh.
 *   - U19 (NE555) is the power-on and RESET-key reset: C200 couples the R39/R40 node into its
 *     trigger and threshold, so a reset comes at power-on and when the RESET key is released.
 * The board is bd_atari130xe (hardware/atari130xe/atari130xe.kicad_pcb). */

/* ------------------------------------------------------------------------ */
/* U6 FREDDIE (C061991)                                                      */
/* ------------------------------------------------------------------------ */

/* Atari spec C061922: /RAS falls about 210 ns after PHI2 falls, the address switches from row
 * to column after it, and /CAS falls 300-370 ns after PHI2 falls on a read and 425 ns on a
 * write; R/W and /CASINH are latched for the cycle. The bus cycle steps four times per machine
 * cycle (139.7 ns a step), so FREDDIE keeps the same step history of /PHI2 that the 800XL's
 * delay line does and makes the same strobes from it:
 *   step 0  /RAS high, row     step 2  /RAS low, column, /CAS low on a read
 *   step 1  /RAS low,  row     step 3  /RAS low, column, /CAS low on a read or write
 * Row address RA0-RA7 = A0-A7; column RA0 = A14, RA1-RA6 = A8-A13, RA7 = A15 (pins 23 and 24
 * take FA14 and FA15 from the EMMU on this board). /EXTSEL (pin 3) holds /CAS high at once;
 * /CASINH (pin 4) is latched with R/W. OSC (pin 37) is the 3.58 MHz color clock to GTIA. */
typedef struct { uint8_t hist, lrw, lsel, clkin; } freddie_state_t;
static const int fr_row[8] = { 8, 9, 10, 11, 12, 13, 14, 15 };
static const int fr_col[8] = { 23, 16, 17, 18, 19, 21, 22, 24 };
static const int fr_ra[8]  = { 32, 31, 30, 29, 28, 27, 26, 25 };

static void freddie_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    freddie_state_t *st = p->state;
    int d0 = !pin_in(s, p, 5);
    int d1 = st->hist & 1, d2 = (st->hist >> 1) & 1, d3 = (st->hist >> 2) & 1;
    if (!d2) {                                   /* latches transparent until the column phase */
        st->lrw = (uint8_t)pin_in(s, p, 38);
        st->lsel = (uint8_t)pin_in(s, p, 4);
    }
    if (!pin_in(s, p, 39)) st->lrw = 1;          /* /RESET: the write latch reads */
    bool sel = st->lsel && pin_in(s, p, 3);
    bool ras_lo = d1 || !d0;
    bool cas_lo = sel && ((d2 && st->lrw) || (!d0 && d3));
    pin_out(s, p, 33, DRV_BIT(!ras_lo));
    pin_out(s, p, 35, DRV_BIT(!cas_lo));
    pin_out(s, p, 34, DRV_BIT(st->lrw));
    for (int i = 0; i < 8; i++) pin_out(s, p, fr_ra[i], DRV_BIT(pin_in(s, p, d2 ? fr_col[i] : fr_row[i])));
    /* The color clock is the 14 MHz of Q4/Q5 and the crystal YA1 divided by four. With the crystal
     * out it runs only while something else clocks pin 2. */
    int clk = pin_in(s, p, 2);
    if (clk != st->clkin) { st->clkin = (uint8_t)clk; a->xe_clkin_at = s->cycle; }
    bool xtal = a->p_xe_ya1 < 0 || !s->parts[a->p_xe_ya1].removed;
    if (xtal || s->cycle - a->xe_clkin_at < 2) pin_out(s, p, 37, DRV_BIT(a->osc_level));
}
static void freddie_commit(net_sim_t *s, sim_part_t *p) {
    freddie_state_t *st = p->state;
    uint8_t h = (uint8_t)(((st->hist << 1) | (uint8_t)!pin_in(s, p, 5)) & 0x0F);
    if (h != st->hist) {
        st->hist = h;
        net_sim_mark_dirty(s, (int)(p - s->parts));
    }
}
static void freddie_reset(net_sim_t *s, sim_part_t *p) {
    (void)s;
    freddie_state_t *st = p->state;
    st->hist = 0x0F;
    st->lrw = 1;
    st->lsel = 0;
}
static const ic_type_t IC_FREDDIE = {
    "C061991 FREDDIE",
    "XTAL:O CLKIN:T /EXTSEL:T /CASINH:T PHI2:T /LE:O /OE:O A0:T A1:T A2:T A3:T A4:T A5:T A6:T A7:T "
    "A8:T A9:T A10:T A11:T GND:P A12:T A13:T A14:T A15:T RA7:O RA6:O RA5:O RA4:O RA3:O RA2:O RA1:O "
    "RA0:O /RAS:O /WRT:O /CAS:O /16KCAS:O OSC:O R/W:T /RESET:T VDD:P",
    freddie_eval, freddie_commit, freddie_reset, sizeof(freddie_state_t), TECH_NMOS
};

/* ------------------------------------------------------------------------ */
/* U34 EMMU (PAL16L8) and U35 74LS95                                          */
/* ------------------------------------------------------------------------ */

/* The 130XE's extended memory decode, as the C025953 replacement for this footprint does it
 * (Christopher Lang, 2002): an access to $4000-$7FFF goes to the extended bank unless it is the
 * CPU with PORTB bit 4 (CBE) high or ANTIC with PORTB bit 5 (VBE) high. MHALT (U35's latched
 * HALT) tells ANTIC's cycles from the CPU's. In the bank, PORTB bits 2-3 replace A14-A15 as
 * FA14-FA15 and /CAS goes to /CASBNK instead of /CASMAN; both pass /CAS only while PHI2 is high.
 * Pins: A14 1, A15 2, PB2 3, PB3 4, PB4 5, /CAS 6, (7-9 grounded), GND 10, MHALT 11, NC 12,
 * HALT 13, /CASBNK 14, /CASMAN 15, FA14 16, FA15 17, PB5 18, PHI2 19, VCC 20. */
static bool xe_bank_access(uint16_t ad, uint8_t portb, bool antic) {
    if ((ad & 0xC000u) != 0x4000u) return false;
    return antic ? !(portb & 0x20) : !(portb & 0x10);
}

static void emmu_eval(net_sim_t *s, sim_part_t *p) {
    uint16_t ad = (uint16_t)((pin_in(s, p, 1) << 14) | (pin_in(s, p, 2) << 15));
    uint8_t pb = (uint8_t)((pin_in(s, p, 3) << 2) | (pin_in(s, p, 4) << 3) | (pin_in(s, p, 5) << 4) |
                           (pin_in(s, p, 18) << 5));
    bool bank = xe_bank_access(ad, pb, !pin_in(s, p, 11));
    int cas = pin_in(s, p, 6), phi2 = pin_in(s, p, 19);
    pin_out(s, p, 16, DRV_BIT(bank ? (pb >> 2) & 1 : (ad >> 14) & 1));
    pin_out(s, p, 17, DRV_BIT(bank ? (pb >> 3) & 1 : (ad >> 15) & 1));
    pin_out(s, p, 15, DRV_BIT(!bank && phi2 ? cas : 1));
    pin_out(s, p, 14, DRV_BIT(bank && phi2 ? cas : 1));
}
static const ic_type_t IC_EMMU = {
    "EMMU (PAL16L8)",
    "A14:T A15:T PB2:T PB3:T PB4:T /CAS:T I7:T I8:T I9:T GND:P "
    "MHALT:T NC:T HALT:T /CASBNK:O /CASMAN:O FA14:O FA15:O PB5:T PHI2:T VCC:P",
    emmu_eval, 0, 0, 0, TECH_TTL
};

/* U34 as Atari's own C025953: the same decode, with HALT latched inside on the falling edge of PHI2
 * (pin 19) instead of read from U35 on pin 11. The drawing names pin 11 MHALT, but on a stock
 * board nothing drives it (U35 is not fitted), so the chip cannot depend on it: the model leaves
 * it unread. What else the custom chip does on pin 11, if anything, is not documented here. */
typedef struct { uint8_t mhalt, phi2; } emmuc_state_t;
static void emmuc_eval(net_sim_t *s, sim_part_t *p) {
    emmuc_state_t *st = p->state;
    uint16_t ad = (uint16_t)((pin_in(s, p, 1) << 14) | (pin_in(s, p, 2) << 15));
    uint8_t pb = (uint8_t)((pin_in(s, p, 3) << 2) | (pin_in(s, p, 4) << 3) | (pin_in(s, p, 5) << 4) |
                           (pin_in(s, p, 18) << 5));
    bool bank = xe_bank_access(ad, pb, !st->mhalt);
    int cas = pin_in(s, p, 6), phi2 = pin_in(s, p, 19);
    pin_out(s, p, 16, DRV_BIT(bank ? (pb >> 2) & 1 : (ad >> 14) & 1));
    pin_out(s, p, 17, DRV_BIT(bank ? (pb >> 3) & 1 : (ad >> 15) & 1));
    pin_out(s, p, 15, DRV_BIT(!bank && phi2 ? cas : 1));
    pin_out(s, p, 14, DRV_BIT(bank && phi2 ? cas : 1));
}
static void emmuc_commit(net_sim_t *s, sim_part_t *p) {
    emmuc_state_t *st = p->state;
    int phi2 = pin_in(s, p, 19);
    if (st->phi2 && !phi2) {
        uint8_t h = (uint8_t)pin_in(s, p, 13);
        if (h != st->mhalt) {
            st->mhalt = h;
            net_sim_mark_dirty(s, (int)(p - s->parts));
        }
    }
    st->phi2 = (uint8_t)phi2;
}
static void emmuc_reset(net_sim_t *s, sim_part_t *p) {
    (void)s;
    emmuc_state_t *st = p->state;
    st->mhalt = st->phi2 = 1;
}
static const ic_type_t IC_EMMU_C025953 = {
    "EMMU (C025953)",
    "A14:T A15:T PB2:T PB3:T PB4:T /CAS:T I7:T I8:T I9:T GND:P "
    "P11:T NC:T HALT:T /CASBNK:O /CASMAN:O FA14:O FA15:O PB5:T PHI2:T VCC:P",
    emmuc_eval, emmuc_commit, emmuc_reset, sizeof(emmuc_state_t), TECH_TTL
};

/* 74LS95 4-bit shift register: with MODE (6) low, a falling edge on CLK1 (9) shifts SER (1)
 * into QA (13) and QA-QC onward; with MODE high, a falling edge on CLK2 (8) loads A-D (2-5).
 * U35 shifts ANTIC's HALT on the falling edge of PHI2, so QA (MHALT) is HALT for the cycle. */
typedef struct { uint8_t q, clk1, clk2; } ls95_state_t;
static void ls95_eval(net_sim_t *s, sim_part_t *p) {
    ls95_state_t *st = p->state;
    pin_out(s, p, 13, DRV_BIT(st->q & 1));
    pin_out(s, p, 12, DRV_BIT((st->q >> 1) & 1));
    pin_out(s, p, 11, DRV_BIT((st->q >> 2) & 1));
    pin_out(s, p, 10, DRV_BIT((st->q >> 3) & 1));
}
static void ls95_commit(net_sim_t *s, sim_part_t *p) {
    ls95_state_t *st = p->state;
    int c1 = pin_in(s, p, 9), c2 = pin_in(s, p, 8);
    uint8_t q = st->q;
    if (!pin_in(s, p, 6)) {
        if (st->clk1 && !c1) q = (uint8_t)(((q << 1) | (uint8_t)pin_in(s, p, 1)) & 0x0F);
    } else if (st->clk2 && !c2) {
        q = (uint8_t)(pin_in(s, p, 2) | (pin_in(s, p, 3) << 1) | (pin_in(s, p, 4) << 2) | (pin_in(s, p, 5) << 3));
    }
    st->clk1 = (uint8_t)c1;
    st->clk2 = (uint8_t)c2;
    if (q != st->q) {
        st->q = q;
        net_sim_mark_dirty(s, (int)(p - s->parts));
    }
}
static void ls95_reset(net_sim_t *s, sim_part_t *p) {
    (void)s;
    ls95_state_t *st = p->state;
    st->q = 0x0F;
    st->clk1 = st->clk2 = 1;
}
static const ic_type_t IC_74LS95 = {
    "74LS95",
    "SER:T A:T B:T C:T D:T MODE:T GND:P CLK2:T CLK1:T QD:O QC:O QB:O QA:O VCC:P",
    ls95_eval, ls95_commit, ls95_reset, sizeof(ls95_state_t), TECH_TTL
};

/* ------------------------------------------------------------------------ */
/* U19 NE555: the reset                                                      */
/* ------------------------------------------------------------------------ */

/* Its output (pin 3) is /RST for SALLY, ANTIC, the PIA and FREDDIE. xe_rst_step works out the
 * level from the C200/R200 node; the part only drives it while it has power. */
static void xe555_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    pin_out(s, p, 3, pin_in(s, p, 8) ? DRV_BIT(a->xl_rc_hi) : DRV_Z);
}
static const ic_type_t IC_NE555 = {
    "NE555", "GND:P TRIG:m OUT:O /RESET:T CV:m THR:m DIS:m VCC:P", xe555_eval, 0, 0, 0, TECH_TTL
};

/* C200 (100 nF) sits between the R39/R40 node (R39 56K to +5A; R40 100 ohm and L4 to the RESET
 * key) and the 555's TRIG/THR node, which R200 (470K) holds to ground. With vc the voltage on
 * C200 and i its current, KCL gives i = (A - B vc) with D = 1 + R200/R39 + R200/Rkey,
 * A = (5/R39)/D, B = (1/R39 + 1/Rkey)/D, and the node is i * R200. The 555 output goes low
 * above 2/3 of the supply and high below 1/3 (the trigger wins). At power-on the node jumps to
 * about 4.5 V and decays for about 50 ms; pressing RESET pulls the node below ground (no
 * reset), and releasing it lifts the node again (a reset), as on the real board. */
static void xe_rst_step(atari800_t *a, double dt) {
    net_sim_t *s = &a->sim;
    double r39 = xl_res_ohms(s, a->p_r39, 56e3), r200 = xl_res_ohms(s, a->p_xe_r200, 470e3);
    double rkey = INFINITY;
    if (a->console_sw[CON_SW_RESET] && a->p_l14 >= 0 && !isinf(xl_res_ohms(s, a->p_l14, 0.001)))
        rkey = xl_res_ohms(s, a->p_r40, 100.0);
    if (isinf(r200)) r200 = 1e12;
    double g39 = isinf(r39) ? 0 : 1 / r39, gk = isinf(rkey) ? 0 : 1 / rkey;
    double D = 1 + r200 * (g39 + gk), A = 5.0 * g39 / D, B = (g39 + gk) / D;
    int cf = xl_an_fault(s, a->p_xe_c200);
    double vc = a->xl_rc_v, i;
    if (cf == AN_OPEN || cf == AN_REMOVED) {
        i = 0;                                      /* nothing couples into the node */
    } else if (cf == AN_SHORT) {
        double gt = g39 + gk + 1 / r200;            /* one node: R39, the key and R200 */
        i = gt > 0 ? (5.0 * g39 / gt) / r200 : 0;
        vc = 0;
    } else {
        if (B > 0) {
            double target = A / B;
            vc = target + (vc - target) * exp(-dt * B / 100e-9);
        }
        i = A - B * vc;
    }
    a->xl_rc_v = vc;
    double vb = i * r200;
    a->xe_top_v = vb;
    int hi = a->xl_rc_hi;
    if (vb < 5.0 / 3.0) hi = 1;
    else if (vb > 10.0 / 3.0) hi = 0;
    if (hi != a->xl_rc_hi) {
        a->xl_rc_hi = (uint8_t)hi;
        int u19 = net_sim_find_part(s, "U19");
        if (u19 >= 0) net_sim_mark_dirty(s, u19);
    }
}

/* ------------------------------------------------------------------------ */
/* Transistors with KiCad's TO-92 pad order (1 E, 2 B, 3 C)                   */
/* ------------------------------------------------------------------------ */

/* Q3: the video emitter follower, as on the XL (see xl_vfollow_eval). */
static void xe_vfollow_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    bool fed = a->p_xl_u20 >= 0 && !s->parts[a->p_xl_u20].dead;
    int pb = part_pin(p, 2), pc = part_pin(p, 3);
    bool base_ok = pb >= 0 && s->pins[pb].fault != PF_OPEN;
    bool supply = pc >= 0 && s->pins[pc].fault != PF_OPEN && net_sim_read(s, pc) == 1;
    pin_out(s, p, 1, (fed && base_ok && supply) ? DRV_HI : DRV_Z);
}
static const ic_type_t IC_XE_VFOLLOW = { "NPN (video)", "E:O B:M C:M", xe_vfollow_eval, 0, 0, 0, TECH_CMOS };

/* Q7 (MPSA55, emitter on +5A): the SIO motor switch from PIA CA2 through R91. */
static void xe_pnp_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 3, base_drive(s, p, 2, S_STRONG) == 0 ? DRV_HI : DRV_Z);
}
static const ic_type_t IC_XE_PNP = { "PNP", "VCC:P B:M C:O", xe_pnp_eval, 0, 0, 0, TECH_CMOS };

/* ------------------------------------------------------------------------ */
/* Part and connector descriptions                                           */
/* ------------------------------------------------------------------------ */

static const part_meta_t xe_board_parts[] = {
    { "U8",  &IC_SALLY,         "6502C",  ROLE_CPU,    "SALLY 1.79MHz\nCO14806",       "6502C (SALLY) microprocessor with /HALT for ANTIC DMA" },
    { "U7",  &IC_ANTIC,         "ANTIC",  ROLE_CUSTOM, "C021698\n$D400-$D4FF",         "ANTIC display list DMA & NMI/refresh processor" },
    { "U17", &IC_GTIA,          "GTIA",   ROLE_CUSTOM, "C014889\n$D000-$D0FF",         "GTIA color/luminance, player-missile & console switches" },
    { "U22", &IC_POKEY,         "POKEY",  ROLE_CUSTOM, "C012294\n$D200-$D2FF",         "POKEY 4-ch audio, timers, keyboard scan, pots & SIO UART" },
    { "U23", &IC_PIA6520,       "PIA",    ROLE_CPU,    "6520A PIA\n$D300-$D3FF",       "PIA: joystick ports, PORTB memory control (OS, BASIC, self test, RAM banks), SIO lines" },
    { "U3",  &IC_MMU_C061618,   "MMU",    ROLE_GLUE,   "C061618\nmemory map",          "Memory management PAL: OS, BASIC, cartridge, I/O and RAM selects" },
    { "U6",  &IC_FREDDIE,       "FREDDIE",ROLE_CLOCK,  "C061991\nDRAM control",        "FREDDIE: DRAM row/column address, /RAS, /CAS and /WRT timing, and the 3.58 MHz color clock" },
    { "U34", &IC_EMMU,          "EMMU",   ROLE_GLUE,   "PAL16L8\n$4000-$7FFF banks",   "Extended memory: maps one of four 16K banks into $4000-$7FFF for the CPU (PB4) or ANTIC (PB5)" },
    { "U35", &IC_74LS95,        "MHALT",  ROLE_GLUE,   "74LS95\nlatched HALT",         "Shift register latching ANTIC's HALT on PHI2 so the EMMU knows ANTIC's cycles" },
    { "U19", &IC_NE555,         "RESET",  ROLE_CLOCK,  "NE555\nreset one-shot",        "555 one-shot: /RST at power-on and when the RESET key is released (C200, R200)" },
    { "U5",  &IC_ROM_16K,       "OS",     ROLE_ROM,    "16K OS ROM\n$C000-$FFFF",      "Operating system ROM (AltirraOS XL), self test at $5000" },
    { "U4",  &IC_ROM_8K,        "BASIC",  ROLE_ROM,    "8K BASIC\n$A000-$BFFF",        "BASIC ROM (Altirra BASIC), on while PORTB bit 1 is low" },
    { "U9",  &IC_4164, "RAM D0", ROLE_RAM, "4164 bit 0\nmain 64K", "64K x 1 DRAM, main bank, data bit 0" },
    { "U10", &IC_4164, "RAM D1", ROLE_RAM, "4164 bit 1\nmain 64K", "64K x 1 DRAM, main bank, data bit 1" },
    { "U11", &IC_4164, "RAM D2", ROLE_RAM, "4164 bit 2\nmain 64K", "64K x 1 DRAM, main bank, data bit 2" },
    { "U12", &IC_4164, "RAM D3", ROLE_RAM, "4164 bit 3\nmain 64K", "64K x 1 DRAM, main bank, data bit 3" },
    { "U13", &IC_4164, "RAM D4", ROLE_RAM, "4164 bit 4\nmain 64K", "64K x 1 DRAM, main bank, data bit 4" },
    { "U14", &IC_4164, "RAM D5", ROLE_RAM, "4164 bit 5\nmain 64K", "64K x 1 DRAM, main bank, data bit 5" },
    { "U15", &IC_4164, "RAM D6", ROLE_RAM, "4164 bit 6\nmain 64K", "64K x 1 DRAM, main bank, data bit 6" },
    { "U16", &IC_4164, "RAM D7", ROLE_RAM, "4164 bit 7\nmain 64K", "64K x 1 DRAM, main bank, data bit 7" },
    { "U26", &IC_4164, "XRAM D0", ROLE_RAM, "4164 bit 0\nextended 64K", "64K x 1 DRAM, extended bank, data bit 0" },
    { "U27", &IC_4164, "XRAM D1", ROLE_RAM, "4164 bit 1\nextended 64K", "64K x 1 DRAM, extended bank, data bit 1" },
    { "U28", &IC_4164, "XRAM D2", ROLE_RAM, "4164 bit 2\nextended 64K", "64K x 1 DRAM, extended bank, data bit 2" },
    { "U29", &IC_4164, "XRAM D3", ROLE_RAM, "4164 bit 3\nextended 64K", "64K x 1 DRAM, extended bank, data bit 3" },
    { "U30", &IC_4164, "XRAM D4", ROLE_RAM, "4164 bit 4\nextended 64K", "64K x 1 DRAM, extended bank, data bit 4" },
    { "U31", &IC_4164, "XRAM D5", ROLE_RAM, "4164 bit 5\nextended 64K", "64K x 1 DRAM, extended bank, data bit 5" },
    { "U32", &IC_4164, "XRAM D6", ROLE_RAM, "4164 bit 6\nextended 64K", "64K x 1 DRAM, extended bank, data bit 6" },
    { "U33", &IC_4164, "XRAM D7", ROLE_RAM, "4164 bit 7\nextended 64K", "64K x 1 DRAM, extended bank, data bit 7" },
    { "U18", &IC_74LS08,        "AND",    ROLE_GLUE,   "74LS08\nPHI0 PHI2 /LP",        "Quad AND: CPU PHI0, buffered PHI2, light pen, GTIA select" },
    { "U2",  &IC_74LS138,       "IODEC",  ROLE_GLUE,   "74LS138\n$D000-$D7FF",         "I/O decoder: GTIA, POKEY, PIA, cartridge control, D1XX" },
    { "U20", &IC_CD4050,        "BUF",    ROLE_GLUE,   "CD4050\nLUM & SYNC",           "Hex buffer: luminance and composite sync into the video amplifier" },
    { "U24", &IC_CD4051,        "KB_LO",  ROLE_GLUE,   "CD4051\nK0-K2 -> KR1",         "Keyboard mux on K0-K2, common is POKEY /KR1" },
    { "U25", &IC_CD4051,        "KB_HI",  ROLE_GLUE,   "CD4051\nK3-K5",                "Keyboard mux on K3-K5, common to ground through R90" },
    { "Q3",  &IC_XE_VFOLLOW,    "VIDEO",  ROLE_GLUE,   "NPN\nvideo out",              "Emitter follower driving luminance and composite video" },
    { "U1",  &IC_XL_LM358,      "AUDIO",  ROLE_GLUE,   "LM358\naudio mixer",         "Dual op-amp mixing POKEY, the keyclick and SIO audio into the RF and monitor audio" },
    { "Q7",  &IC_XE_PNP,        "MOTOR",  ROLE_GLUE,   "MPSA55\nSIO motor",            "PNP switch: SIO motor control from PIA CA2" },
};
#define N_XE_PARTS ((int)(sizeof(xe_board_parts) / sizeof(xe_board_parts[0])))

static const conn_meta_t xe_board_conns[] = {
    { "J1", "SIO PERIPHERAL",
      "1=CLOCK_IN 2=CLOCK_OUT 3=DATA_IN 4=GND 5=DATA_OUT 6=GND 7=COMMAND 8=MOTOR "
      "9=PROCEED 10=+5V/READY 11=AUDIO_IN 12=NC 13=INTERRUPT" },
    { "J2", "MONITOR DIN-5", "1=COMP_LUM 2=GND 3=AUDIO 4=COMP_VIDEO 5=CHROMA" },
    { "JA4", "CARTRIDGE",
      "1=/S4 A=RD4 2=A3 B=GND 3=A2 C=A4 4=A1 D=A5 5=A0 E=A6 6=D4 F=A7 7=D5 H=A8 "
      "8=D2 J=A9 9=D1 K=A12 10=D0 L=D3 11=D6 M=D7 12=/S5 N=A11 13=+5V P=A10 "
      "14=RD5 R=R/W 15=/CCTL S=PHI2" },
    { "JB4", "CARTRIDGE EXPANSION (ECI)",
      "1=/EXTSEL 2=/RST 3=/D1XX 4=/MPD 5=AUDIO 6=/REF 7=+5V A=NC B=/IRQ C=/HALT D=A13 E=A14 F=A15 H=GND" },
    { "J5", "CONTROLLER PORT 2", "1=UP 2=DOWN 3=LEFT 4=RIGHT 5=POT_B 6=TRIGGER 7=+5V 8=GND 9=POT_A" },
    { "J6", "CONTROLLER PORT 1", "1=UP 2=DOWN 3=LEFT 4=RIGHT 5=POT_B 6=TRIGGER 7=+5V 8=GND 9=POT_A" },
    { "J7", "POWER IN (+5V)", "1=+5V 4=+5V 6=+5V 2=SHIELD 3=GND 5=GND 7=GND" },
    { "J8", "KEYBOARD",
      "1=+5V 2=LED 3=GND 4=K0-2_X6 5=K3-5_X3 6=K3-5_X5 7=K3-5_X7 8=K0-2_X2 9=K0-2_X7 10=K0-2_X5 "
      "11=K0-2_X1 12=K3-5_X6 13=K3-5_X1 14=K3-5_X4 15=K3-5_X2 16=K0-2_X3 17=K0-2_X0 18=K3-5_X0 "
      "19=K0-2_X4 20=/KR2 21=START 22=SELECT 23=OPTION 24=RESET" },
};
#define N_XE_CONNS ((int)(sizeof(xe_board_conns) / sizeof(xe_board_conns[0])))

/* Keyboard: J8 pin of each CD4051 channel, through the 270-ohm resistors R138-R153. */
static const uint8_t xe_j8_lo[8] = { 17, 11, 8, 16, 19, 10, 4, 9 };     /* U24, K0-K2 */
static const uint8_t xe_j8_hi[8] = { 18, 13, 15, 5, 14, 6, 12, 7 };     /* U25, K3-K5 */
#define XE_J8_KR2   20
#define XE_J8_GND   3
static const int xe_con_pin[CON_SW_COUNT] = { 24, 21, 22, 23 };       /* RESET START SELECT OPTION */

/* Resistors joined as wires while intact: the SIO and PIA control lines (100 ohm), the
 * joystick and console lines (220), the keyboard (270), the /CAS lines (33), the paddles
 * (1K8), the motor transistor's base (2K7), the monitor audio feed (5K1), the video
 * stage's collector feed (51) and its luminance (R204, 47) and chroma (R205, 150) outputs to
 * the monitor jack. The video ladder and the analog stages are not joined. */
static bool xe_series_resistor(const char *ref) {
    static const char *const list[] = {
        "R8", "R40", "R76", "R77", "R78", "R79", "R91", "R110", "R111", "R116",
        "R117", "R118", "R119", "R204", "R205",
    };
    for (size_t i = 0; i < sizeof(list) / sizeof(list[0]); i++)
        if (!strcmp(ref, list[i])) return true;
    if (ref[0] != 'R' || !isdigit((unsigned char)ref[1])) return false;
    int n = atoi(ref + 1);
    return n >= 120 && n <= 153;
}

/* ------------------------------------------------------------------------ */
/* DRAM cells                                                                */
/* ------------------------------------------------------------------------ */

/* FREDDIE's row is A0-A7 and its column is A14, A8-A13, A15 (RA0-RA7, no inversion). The
 * extended bank sees FA14-FA15 = PORTB bits 2-3 in the A14-A15 places, so bank n of it holds
 * the cells of addresses (n << 14) | (addr & $3FFF). */
static int xe_dram_cell(uint16_t ad) {
    unsigned col = ((ad >> 14) & 1u) | (((ad >> 8) & 0x3Fu) << 1) | ((ad >> 15) << 7);
    return (int)(((ad & 0xFFu) << 8) | col);
}

static uint8_t xe_dram_peek(const atari800_t *a, int bank, uint16_t ad) {
    int cell = xe_dram_cell(ad);
    uint8_t v = 0;
    for (int bit = 0; bit < 8; bit++) {
        int pi = a->p_xe_ram[bank * 8 + bit];
        if (pi < 0 || a->sim.parts[pi].removed) continue;     /* a pulled chip holds no bit here */
        const dram4164_state_t *st = a->sim.parts[pi].state;
        if (st && st->cells[cell]) v |= (uint8_t)(1u << bit);
    }
    return v;
}

static void xe_dram_poke(atari800_t *a, int bank, uint16_t ad, uint8_t val) {
    int cell = xe_dram_cell(ad);
    for (int bit = 0; bit < 8; bit++) {
        int pi = a->p_xe_ram[bank * 8 + bit];
        if (pi < 0 || a->sim.parts[pi].removed) continue;     /* a pulled chip takes nothing */
        dram4164_state_t *st = a->sim.parts[pi].state;
        if (st) st->cells[cell] = (val >> bit) & 1;
    }
}

/* The extended bank as one 64K image: bank n at n * $4000. */
static void xe_ext_load(atari800_t *a) {
    if (!a->xe_ext) a->xe_ext = calloc(0x10000, 1);
    for (uint32_t ad = 0; ad < 0x10000u; ad++) a->xe_ext[ad] = xe_dram_peek(a, 1, (uint16_t)ad);
}
static void xe_ext_store(atari800_t *a) {
    if (!a->xe_ext) return;
    for (uint32_t ad = 0; ad < 0x10000u; ad++) xe_dram_poke(a, 1, (uint16_t)ad, a->xe_ext[ad]);
}

atari800_t *atari800_create_xe(bool with_basic) {
    return xl_create_board(with_basic, true);
}

static const part_meta_t *xe_find_meta(const char *ref) {
    for (int i = 0; i < N_XE_PARTS; i++)
        if (!strcmp(xe_board_parts[i].ref, ref)) return &xe_board_parts[i];
    return NULL;
}

static const conn_meta_t *xe_conns(int *n) {
    *n = N_XE_CONNS;
    return xe_board_conns;
}

/* Keys and console switches on the 130XE's J8: a key closes a K0-K2 line to a K3-K5 line;
 * SHIFT, CTRL and BREAK close /KR2 (pin 20) to their K3-K5 line; START, SELECT, OPTION and
 * RESET close their pins to ground (pin 3). */
static void xe_input_joins(atari800_t *a) {
    net_sim_t *s = &a->sim;
    for (int k = 1; k < AKEY_COUNT; k++) {
        if (!a->keys[k]) continue;
        int mod_row = -1, code = xl_key_code(k, &mod_row);
        int na, nb;
        if (code >= 0) {
            na = xl_j8_net(a, xe_j8_lo[(~code) & 7]);
            nb = xl_j8_net(a, xe_j8_hi[(~code >> 3) & 7]);
        } else if (code == -1) {
            na = xl_j8_net(a, XE_J8_KR2);
            nb = xl_j8_net(a, xe_j8_hi[(~mod_row) & 7]);
        } else continue;
        if (na >= 0 && nb >= 0) net_sim_join(s, na, nb);
    }
    for (int sw = 0; sw < CON_SW_COUNT; sw++) {
        if (!a->console_sw[sw]) continue;
        int na = xl_j8_net(a, xe_con_pin[sw]), ng = xl_j8_net(a, XE_J8_GND);
        if (na >= 0 && ng >= 0) net_sim_join(s, na, ng);
    }
}

static const part_meta_t *xe_parts(int *n) {
    *n = N_XE_PARTS;
    return xe_board_parts;
}
