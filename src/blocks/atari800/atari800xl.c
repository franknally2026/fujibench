/* atari800xl.c - the Atari 800XL main board on the bench (schematic C061852, NTSC build).
 *
 * This file is compiled as part of atari800.c (it is included at the end of it), so it shares
 * the LSI chip callbacks, the bus-cycle helpers and the scope/video/audio taps with the 800.
 *
 * The board is bd_atari800xl: the C061852 netlist on the copper of the 800XL PCB remake.
 * Everything here works from that board's own parts and nets:
 *   - U8 6502C (SALLY) with its own /HALT input: ANTIC stops the CPU on pin 35, and the CPU
 *     makes the system PHI2 on pin 39 from ANTIC's PHI0 (through U18).
 *   - U3 MMU, U5 16K OS ROM, U4 8K BASIC ROM, U9-U16 4164 DRAMs behind the U26/U27 address
 *     muxes, with /RAS, /CAS and the mux select made by U19, U29 (delay line), U30 and U28.
 *   - Q8/Q9/Y1 colorburst oscillator: solved as a circuit by analog.c whenever a fault on one
 *     of its parts changes, and its result drives OSC (GTIA pin 28).
 *   - R39/C49 power-on reset: the RC charge into U19 is integrated cycle by cycle.
 *   - Keyboard: U24/U25 CD4051 multiplexers to J8 through the RN1-RN4 resistors, as the
 *     copper wires them; a key closes two J8 lines.
 * What is not simulated as a circuit yet: the LM358 audio stage, the Q2-Q5 video amplifier and
 * the Q1 color-adjust stage. Their outputs are taken from the chip pins that feed them (POKEY
 * AUD, GTIA S3, U20 luminance/sync buffers, GTIA COLOR), as the 800 bench does. */

#include "analog.h"

/* Replace a built-in ROM image with the file named by environment variable `var`, if it is
 * exactly `size` bytes; otherwise say so and keep the built-in one. */
static void xl_rom_from_file(const char *var, uint8_t *dst, size_t size) {
    const char *path = getenv(var);
    if (!path) return;
    FILE *f = fopen(path, "rb");
    uint8_t img[0x4001];
    size_t n = f ? fread(img, 1, size + 1 <= sizeof(img) ? size + 1 : sizeof(img), f) : 0;
    if (f) fclose(f);
    if (n == size) memcpy(dst, img, n);
    else fprintf(stderr, "%s: %s is not a %zu byte image; using the built-in one\n", var, path, size);
}

/* The 130XE (atari130xe.c, compiled after this file) runs through this file's bus cycle. */
static atari800_t *xl_create_board(bool with_basic, bool xe);
static void xs_setup(atari800_t *a);
static void xs_wake(atari800_t *a);
static void xs_leads_settle(atari800_t *a);
static void xs_time(atari800_t *a, bool phi2);
static bool xe_series_resistor(const char *ref);
static void xe_rst_step(atari800_t *a, double dt);
static void xe_input_joins(atari800_t *a);
static uint8_t xe_dram_peek(const atari800_t *a, int bank, uint16_t ad);
static void xe_dram_poke(atari800_t *a, int bank, uint16_t ad, uint8_t val);
static const part_meta_t *xe_find_meta(const char *ref);
static const conn_meta_t *xe_conns(int *n);
static const part_meta_t *xe_parts(int *n);

/* ------------------------------------------------------------------------ */
/* U8 6502C (SALLY)                                                          */
/* ------------------------------------------------------------------------ */

/* SALLY is an NMOS 6502 with the 800's halt logic built in: /HALT (pin 35) is taken in at the end
 * of a cycle, and for the whole of the next one the address bus and data bus are released, R/W
 * reads high and the core does not advance. ANTIC pulls the pin low during PHI2 of the cycle
 * before the one it takes.
 * PHI2 out (pin 39) and PHI1 out (pin 3) follow the PHI0 input (pin 37). */
static void sally_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    bool run = a->xl_halt_latch != 0;
    int phi0 = pin_in(s, p, 37);
    uint64_t pins = cpu_bus_hold(a, a->cpu_pins, phi0 != 0, &run);
    bool write = (pins & M6502_RW) == 0;
    pin_out(s, p, 39, DRV_BIT(phi0));
    pin_out(s, p, 3, DRV_BIT(!phi0));
    pin_out(s, p, 7, DRV_BIT((pins & M6502_SYNC) != 0));
    pin_out(s, p, 36, DRV_BIT(!run || !write));
    ic_drive_bus_cached(s, p, cpu6502_addr_pins, 16, M6502_GET_ADDR(pins), run, &a->cache_cpu_addr);
    ic_drive_bus_cached(s, p, cpu6502_data_pins, 8, M6502_GET_DATA(pins), run && phi0 && write,
                        &a->cache_cpu_data);
}

static const ic_type_t IC_SALLY = {
    "6502C SALLY",
    "VSS:P RDY:m PHI1O:O /IRQ:m NC:O /NMI:m SYNC:O VCC:P "
    "A0:O A1:O A2:O A3:O A4:O A5:O A6:O A7:O A8:O A9:O A10:O A11:O VSS:P A12:O A13:O A14:O A15:O "
    "D7:B D6:B D5:B D4:B D3:B D2:B D1:B D0:B NC:O /HALT:M R/W:O PHI0:M VSS:P PHI2O:O /RES:m",
    sally_eval, 0, 0, 0, TECH_NMOS
};

/* ------------------------------------------------------------------------ */
/* Q8 / Q9 / Y1 oscillator                                                   */
/* ------------------------------------------------------------------------ */

/* The parts of the oscillator, with the nets the schematic gives them. */
static const char *const xl_osc_parts[] = { "Q8", "Q9", "Y1", "R109", "R110", "R111", "R112", "R113", "R114", "C109" };
#define XL_OSC_NPARTS ((int)(sizeof(xl_osc_parts) / sizeof(xl_osc_parts[0])))

/* Q8's collector is OSC: it carries the oscillator's output, or its DC level when it does not
 * oscillate. Pads B, C, E. */
static void xl_osc_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    int lvl = a->xl_osc_runs ? a->osc_level : a->xl_osc_dc_level;
    pin_out(s, p, 2, lvl < 0 ? DRV_Z : DRV_BIT(lvl));
}
static const ic_type_t IC_XL_OSC = { "2N3906 (OSC)", "B:m C:O E:m", xl_osc_eval, 0, 0, 0, TECH_CMOS };

static int xl_an_fault(const net_sim_t *s, int part) {
    if (part < 0) return AN_REMOVED;
    const sim_part_t *p = &s->parts[part];
    if (p->removed || p->dead) return AN_REMOVED;
    for (int k = 0; k < p->npins; k++)
        if (s->pins[p->first_pin + k].fault == PF_OPEN) return AN_OPEN;
    if (p->rfault == RF_OPEN) return AN_OPEN;
    if (p->rfault == RF_SHORT) return AN_SHORT;
    return AN_OK;
}

/* Solve the oscillator (operating point, then 300 us of transient from a small kick) and decide
 * what OSC does: a full logic swing at GTIA's input, or a steady level. The crystal's motional
 * parameters are a typical 3.579545 MHz HC-49 (Rm 40 ohm, C0 4.5 pF, Cm 15 fF); its Q is
 * lowered 100x for the solve so it reaches its steady swing inside the window (startup time is
 * the only thing that changes). GTIA's OSC input is taken as 5 pF. */
static void xl_osc_solve(atari800_t *a) {
    net_sim_t *s = &a->sim;
    static an_ckt_t c;
    an_init(&c);
    int v5 = an_node(&c, "+5A"), e = an_node(&c, "E"), osc = an_node(&c, "OSC"), b8 = an_node(&c, "B8"),
        b9 = an_node(&c, "B9"), c9 = an_node(&c, "C9");
    an_add(&c, AN_V, "V5A", v5, 0, 0, 5.0);
    an_add(&c, AN_R, "R111", v5, e, 0, 27);
    an_add(&c, AN_PNP, "Q8", osc, b8, e, 0);
    an_add(&c, AN_PNP, "Q9", c9, b9, e, 0);
    an_add(&c, AN_R, "R109", b9, b8, 0, 100);
    an_add(&c, AN_R, "R113", v5, b9, 0, 470);
    an_add(&c, AN_R, "R114", b9, 0, 0, 1500);
    an_add(&c, AN_C, "C109", b9, 0, 0, 0.1e-6);
    int y = an_add(&c, AN_XTAL, "Y1", b8, c9, 0, 3.579545e6);
    c.e[y].p[0] = 40; c.e[y].p[1] = 4.5e-12; c.e[y].p[2] = 15e-15 * 100;
    an_add(&c, AN_R, "R112", c9, 0, 0, 100);
    an_add(&c, AN_R, "R110", osc, 0, 0, 220);
    an_add(&c, AN_C, "CIN", osc, 0, 0, 5e-12);
    for (int i = 0; i < XL_OSC_NPARTS; i++) {
        an_elem_t *el = an_find(&c, xl_osc_parts[i]);
        if (el) el->fault = xl_an_fault(s, a->p_xl_osc_part[i]);
    }
    a->xl_osc_runs = false;
    a->xl_osc_dc_level = 0;
    a->xl_osc_v = 0;
    if (!an_dc(&c)) { a->xl_osc_dc_level = -1; return; }
    double vdc = an_v(&c, osc);
    if (c.e[y].fault == AN_OK) c.e[y].q[1] += 1e-3;
    double dt = 1 / 3.579545e6 / 64, tend = 300e-6, lo = 9, hi = -9;
    if (!an_tran_begin(&c, dt)) { a->xl_osc_dc_level = vdc > 1.4; a->xl_osc_v = vdc; return; }
    int n = (int)(tend / dt);
    for (int i = 0; i < n; i++) {
        if (!an_tran_step(&c)) break;
        if (c.t > tend * 0.8) {
            double v = an_v(&c, osc);
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
    }
    a->xl_osc_lo = lo;
    a->xl_osc_hi = hi;
    /* GTIA's OSC input: NMOS, low below 0.8 V and high above 2.0 V. */
    a->xl_osc_runs = lo < 0.8 && hi > 2.0;
    double mid = (lo <= hi) ? (lo + hi) / 2 : vdc;
    a->xl_osc_v = mid;
    a->xl_osc_dc_level = mid > 1.4;
}

/* Re-solve only when something on the oscillator changed. */
static void xl_osc_update(atari800_t *a) {
    uint32_t sig = 2166136261u;
    for (int i = 0; i < XL_OSC_NPARTS; i++)
        sig = (sig ^ (uint32_t)(xl_an_fault(&a->sim, a->p_xl_osc_part[i]) + 7)) * 16777619u;
    if (sig == a->xl_osc_sig) return;
    a->xl_osc_sig = sig;
    xl_osc_solve(a);
    if (a->p_q8 >= 0) net_sim_mark_dirty(&a->sim, a->p_q8);
}

/* ------------------------------------------------------------------------ */
/* R39 / C49 power-on reset into U19 (74LS14)                                */
/* ------------------------------------------------------------------------ */

/* C49 holds the node U19 pin 11 reads: it charges through R39 (56K from +5A), and the RESET key
 * discharges it through L14 and R40 (100 ohm). The node is driven onto the net at a resistor's
 * strength, so the chip's own input decides the level; the Schmitt thresholds of the LS14
 * (1.6 V rising, 0.8 V falling) are applied here because the plain inverter model has none. */
static void xl_rc_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    pin_out(s, p, 1, DRIVE(S_RES, a->xl_rc_hi));
}
static const ic_type_t IC_XL_RC = { "C49 (reset RC)", "N:O GND:P", xl_rc_eval, 0, 0, 0, TECH_CMOS };

static double xl_res_ohms(const net_sim_t *s, int part, double ohms) {
    if (part < 0) return INFINITY;
    const sim_part_t *p = &s->parts[part];
    if (p->removed || p->rfault == RF_OPEN) return INFINITY;
    for (int k = 0; k < p->npins; k++)
        if (s->pins[p->first_pin + k].fault == PF_OPEN) return INFINITY;
    return p->rfault == RF_SHORT ? 0.001 : ohms;
}

static void xl_rc_step(atari800_t *a, double dt) {
    net_sim_t *s = &a->sim;
    double rc_up = xl_res_ohms(s, a->p_r39, 56e3);
    double r_key = a->console_sw[CON_SW_RESET] ? xl_res_ohms(s, a->p_r40, 100.0) : INFINITY;
    if (a->console_sw[CON_SW_RESET] && (a->p_l14 < 0 || xl_res_ohms(s, a->p_l14, 0.001) == INFINITY))
        r_key = INFINITY;
    int cf = xl_an_fault(s, a->p_c49);
    double v = a->xl_rc_v;
    double g = (isinf(rc_up) ? 0 : 1 / rc_up) + (isinf(r_key) ? 0 : 1 / r_key);
    double target = g > 0 ? (isinf(rc_up) ? 0 : 5.0 / rc_up) / g : v;
    if (cf == AN_SHORT) v = 0;
    else if (cf != AN_OK) v = target;                  /* no capacitor: the node follows at once */
    else if (g > 0) v = target + (v - target) * exp(-dt * g / 47e-6);
    a->xl_rc_v = v;
    int hi = a->xl_rc_hi ? (v > 0.8) : (v > 1.6);
    if (hi != a->xl_rc_hi) {
        a->xl_rc_hi = (uint8_t)hi;
        if (a->p_c49 >= 0) net_sim_mark_dirty(s, a->p_c49);
    }
}

/* ------------------------------------------------------------------------ */
/* Other transistor switches                                                 */
/* ------------------------------------------------------------------------ */

/* Q7 (MPSA55, pads B C E, emitter on +5A): sources +5 V to the SIO motor line while PIA CA2
 * pulls its base low through R91. */
static void xl_pnp_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 2, base_drive(s, p, 1, S_STRONG) == 0 ? DRV_HI : DRV_Z);
}
static const ic_type_t IC_XL_PNP = { "PNP", "B:M C:O VCC:P", xl_pnp_eval, 0, 0, 0, TECH_CMOS };

/* Q3 (NPN, pads B C E): the emitter follower that drives the luminance and composite outputs
 * (R55/L9 to J2 pin 1, R56/L7 to J2 pin 4, R54/L6 to the RF modulator). Its base is the U20
 * resistor ladder; the level on those outputs is formed by the video sampler from U20's
 * LUM0-3 and SYNC pins. Here the transistor drives its emitter while its collector has supply
 * through R116 and the ladder is fed by a powered U20. The base sits on the R46/R52 bias
 * divider, which has no logic level of its own. */
static void xl_vfollow_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    bool fed = a->p_xl_u20 >= 0 && !s->parts[a->p_xl_u20].dead;
    int pb = part_pin(p, 1);
    bool base_ok = pb >= 0 && s->pins[pb].fault != PF_OPEN;
    int pc = part_pin(p, 2);
    bool supply = pc >= 0 && s->pins[pc].fault != PF_OPEN && net_sim_read(s, pc) == 1;
    pin_out(s, p, 3, (fed && base_ok && supply) ? DRV_HI : DRV_Z);
}
static const ic_type_t IC_XL_VFOLLOW = { "NPN (video)", "B:M C:M E:O", xl_vfollow_eval, 0, 0, 0, TECH_CMOS };

/* U1 LM358: drives its outputs while powered. What it puts out is worked out by xl_audio_sample
 * from the mixer's parts (gains from R1/R4 and R6/R7, R6/R5; coupling through C17, C20, C23). */
static void xl_lm358_eval(net_sim_t *s, sim_part_t *p) {
    pin_out(s, p, 1, DRV_HI);
    pin_out(s, p, 7, DRV_HI);
}
static const ic_type_t IC_XL_LM358 = {
    "LM358", "1OUT:O 1IN-:m 1IN+:m GND:P 2IN+:m 2IN-:m 2OUT:O VCC:P", xl_lm358_eval, 0, 0, 0, TECH_CMOS
};

/* ------------------------------------------------------------------------ */
/* Part and connector descriptions                                           */
/* ------------------------------------------------------------------------ */

static const part_meta_t xl_board_parts[] = {
    { "U8",  &IC_SALLY,         "6502C",  ROLE_CPU,    "SALLY 1.79MHz\nC014806",       "6502C (SALLY) microprocessor with /HALT for ANTIC DMA" },
    { "U7",  &IC_ANTIC,         "ANTIC",  ROLE_CUSTOM, "C012296\n$D400-$D4FF",         "ANTIC display list DMA & NMI/refresh processor" },
    { "U17", &IC_GTIA,          "GTIA",   ROLE_CUSTOM, "C014805\n$D000-$D0FF",         "GTIA color/luminance, player-missile & console switches" },
    { "U22", &IC_POKEY,         "POKEY",  ROLE_CUSTOM, "C012294\n$D200-$D2FF",         "POKEY 4-ch audio, timers, keyboard scan, pots & SIO UART" },
    { "U23", &IC_PIA6520,       "PIA",    ROLE_CPU,    "6520A PIA\n$D300-$D3FF",       "PIA: joystick ports, PORTB memory control (OS, BASIC, self test), SIO lines" },
    { "U3",  &IC_MMU_C061618,   "MMU",    ROLE_GLUE,   "C061618\nmemory map",          "Memory management PAL: OS, BASIC, cartridge, I/O and RAM selects" },
    { "U5",  &IC_ROM_16K,       "OS",     ROLE_ROM,    "16K OS ROM\n$C000-$FFFF",      "Operating system ROM (AltirraOS XL 3.44), self test at $5000" },
    { "U4",  &IC_ROM_8K,        "BASIC",  ROLE_ROM,    "8K BASIC\n$A000-$BFFF",        "BASIC ROM (Altirra BASIC), on while PORTB bit 1 is low" },
    { "U9",  &IC_4164, "RAM D0", ROLE_RAM, "4164 bit 0\n$0000-$FFFF", "64K x 1 DRAM, data bit 0" },
    { "U10", &IC_4164, "RAM D1", ROLE_RAM, "4164 bit 1\n$0000-$FFFF", "64K x 1 DRAM, data bit 1" },
    { "U11", &IC_4164, "RAM D2", ROLE_RAM, "4164 bit 2\n$0000-$FFFF", "64K x 1 DRAM, data bit 2" },
    { "U12", &IC_4164, "RAM D3", ROLE_RAM, "4164 bit 3\n$0000-$FFFF", "64K x 1 DRAM, data bit 3" },
    { "U13", &IC_4164, "RAM D4", ROLE_RAM, "4164 bit 4\n$0000-$FFFF", "64K x 1 DRAM, data bit 4" },
    { "U14", &IC_4164, "RAM D5", ROLE_RAM, "4164 bit 5\n$0000-$FFFF", "64K x 1 DRAM, data bit 5" },
    { "U15", &IC_4164, "RAM D6", ROLE_RAM, "4164 bit 6\n$0000-$FFFF", "64K x 1 DRAM, data bit 6" },
    { "U16", &IC_4164, "RAM D7", ROLE_RAM, "4164 bit 7\n$0000-$FFFF", "64K x 1 DRAM, data bit 7" },
    { "U26", &IC_74LS158,       "MUX_L",  ROLE_GLUE,   "74LS158\nMA0-MA3",             "Inverting address mux: row A0-A3 / column A8-A11" },
    { "U27", &IC_74LS158,       "MUX_H",  ROLE_GLUE,   "74LS158\nMA4-MA7",             "Inverting address mux: row A4-A7 / column A12-A15" },
    { "U28", &IC_74LS375,       "LATCH",  ROLE_GLUE,   "74LS375\nLR/W RAMSEL",         "Latch: RAM R/W and RAM select for the cycle" },
    { "U29", &IC_DELAY_C060472, "DELAY",  ROLE_CLOCK,  "delay line\n25-440 ns",        "Tapped delay line timing /RAS, mux select and /CAS" },
    { "U30", &IC_74LS51,        "AOI",    ROLE_GLUE,   "74LS51\n/RAS /CAS",            "AND-OR-invert: /RAS and /CAS from the delay taps" },
    { "U19", &IC_74LS14,        "SCHMITT",ROLE_CLOCK,  "74LS14\nPHI2 & reset",         "Schmitt inverters: delay line drive and the power-on reset" },
    { "U18", &IC_74LS08,        "AND",    ROLE_GLUE,   "74LS08\nPHI0 PHI2 /LP",        "Quad AND: CPU PHI0, system PHI2, light pen, external select" },
    { "U2",  &IC_74LS138,       "IODEC",  ROLE_GLUE,   "74LS138\n$D000-$D7FF",         "I/O decoder: GTIA, POKEY, PIA, cartridge control, PBI" },
    { "U20", &IC_CD4050,        "BUF",    ROLE_GLUE,   "CD4050\nLUM & SYNC",           "Hex buffer: luminance and composite sync into the video amplifier" },
    { "U24", &IC_CD4051,        "KB_HI",  ROLE_GLUE,   "CD4051\nK3-K5",                "Keyboard mux on K3-K5, common to ground through R90" },
    { "U25", &IC_CD4051,        "KB_LO",  ROLE_GLUE,   "CD4051\nK0-K2 -> KR1",         "Keyboard mux on K0-K2, common is POKEY /KR1" },
    { "Q8",  &IC_XL_OSC,        "OSC",    ROLE_CLOCK,  "Q8/Q9/Y1\n3.579545 MHz",       "Colorburst oscillator (Q8, Q9, Y1), solved as a circuit" },
    { "Q3",  &IC_XL_VFOLLOW,    "VIDEO",  ROLE_GLUE,   "NPN\nvideo out",              "Emitter follower driving luminance and composite video to J2" },
    { "U1",  &IC_XL_LM358,      "AUDIO",  ROLE_GLUE,   "LM358\naudio mixer",         "Dual op-amp mixing POKEY, the keyclick and SIO audio into AUDIO (RF and monitor)" },
    { "Q7",  &IC_XL_PNP,        "MOTOR",  ROLE_GLUE,   "MPSA55\nSIO motor",            "PNP switch: SIO motor control from PIA CA2" },
    { "C49", &IC_XL_RC,         "RESET",  ROLE_CLOCK,  "R39/C49\npower-on reset",      "Power-on reset RC (56K, 47uF) into U19" },
};
#define N_XL_PARTS ((int)(sizeof(xl_board_parts) / sizeof(xl_board_parts[0])))

static const conn_meta_t xl_board_conns[] = {
    { "J1", "SIO PERIPHERAL",
      "1=CLOCK_IN 2=CLOCK_OUT 3=DATA_IN 4=GND 5=DATA_OUT 6=GND 7=COMMAND 8=MOTOR "
      "9=PROCEED 10=+5V/READY 11=AUDIO_IN 12=NC 13=INTERRUPT" },
    { "J2", "MONITOR DIN-5", "1=COMP_LUM 2=GND 3=AUDIO 4=COMP_VIDEO 5=NC" },
    { "J3", "RF MODULATOR", "1=VIDEO 2=+5V 3=AUDIO 4=CHANNEL_SELECT GND=GND" },
    { "J4", "CARTRIDGE",
      "1=/S4 A=RD4 2=A3 B=GND 3=A2 C=A4 4=A1 D=A5 5=A0 E=A6 6=D4 F=A7 7=D5 H=A8 "
      "8=D2 J=A9 9=D1 K=A12 10=D0 L=D3 11=D6 M=D7 12=/S5 N=A11 13=+5V P=A10 "
      "14=RD5 R=R/W 15=/CCTL S=PHI2" },
    { "J5", "CONTROLLER PORT 2", "1=UP 2=DOWN 3=LEFT 4=RIGHT 5=POT_B 6=TRIGGER 7=+5V 8=GND 9=POT_A" },
    { "J6", "CONTROLLER PORT 1", "1=UP 2=DOWN 3=LEFT 4=RIGHT 5=POT_B 6=TRIGGER 7=+5V 8=GND 9=POT_A" },
    { "J7", "POWER IN (+5V)", "1=+5V 4=+5V 6=+5V 2=SHIELD 3=GND 5=GND 7=GND" },
    { "J8", "KEYBOARD",
      "1=K3-5_X1 2=K3-5_X4 3=K3-5_X6 4=K3-5_X2 5=K3-5_X7 6=K3-5_X0 7=K3-5_X3 8=K3-5_X5 9=/KR2 "
      "10=K0-2_X4 11=K0-2_X6 12=K0-2_X2 13=K0-2_X7 14=K0-2_X5 15=K0-2_X1 16=K0-2_X0 17=K0-2_X3 "
      "18=GND 19=+5V 20=START 21=SELECT 22=OPTION 23=RESET 24=LED" },
    { "J9", "PARALLEL BUS (PBI)", "" },
};
#define N_XL_CONNS ((int)(sizeof(xl_board_conns) / sizeof(xl_board_conns[0])))

/* ------------------------------------------------------------------------ */
/* Nets, rails and joins                                                     */
/* ------------------------------------------------------------------------ */

static int xl_rail_of(const char *net) {
    if (!strcmp(net, "GND")) return RAIL_GND;
    if (!strcmp(net, "J7_1")) return RAIL_VCC;          /* the power supply's +5 V on J7 */
    if (!strcmp(net, "SW1_A")) return RAIL_VCC;         /* the same on the 130XE */
    if (!strcmp(net, "FN$USB_5V")) return RAIL_VCC;
    if (!strcmp(net, "FN$GND")) return RAIL_GND;
    return RAIL_NONE;
}

static int xl_kind_of(const char *ref) {
    if (!strcmp(ref, "NF")) return PART_OTHER;
    if (ref[0] == 'U' || ref[0] == 'Q' || ref[0] == 'Y') return PART_IC;
    if (!strcmp(ref, "C49")) return PART_IC;
    if (ref[0] == 'J') return PART_CONNECTOR;
    if (ref[0] == 'R') return PART_RESISTOR;
    if (ref[0] == 'L' || ref[0] == 'W' || !strcmp(ref, "S1")) return PART_LINK;
    return PART_OTHER;
}

/* Resistors in series with a signal: low values, or between a chip and a connector. Joined as
 * wires while intact. The others are pull-ups or pull-downs, or belong to the analog stages. */
static bool xl_series_resistor_800xl(const char *ref) {
    static const char *const list[] = {
        "R8", "R40", "R54", "R55", "R56", "R76", "R77", "R78", "R79", "R90", "R91", "R107", "R108", "R117", "R118", "R119", "R137",
    };
    for (size_t i = 0; i < sizeof(list) / sizeof(list[0]); i++)
        if (!strcmp(ref, list[i])) return true;
    if (ref[0] != 'R' || !isdigit((unsigned char)ref[1])) return false;
    int n = atoi(ref + 1);
    return (n >= 98 && n <= 105) || (n >= 120 && n <= 136) || (n >= 138 && n <= 145);
}

static bool xl_series_resistor(const atari800_t *a, const char *ref) {
    return a->xe ? xe_series_resistor(ref) : xl_series_resistor_800xl(ref);
}

static bool xl_pins_ok(const net_sim_t *s, const sim_part_t *p, int a_, int b_) {
    return s->pins[p->first_pin + a_].fault != PF_OPEN && s->pins[p->first_pin + b_].fault != PF_OPEN &&
           s->pins[p->first_pin + a_].net >= 0 && s->pins[p->first_pin + b_].net >= 0;
}

/* J8 pin a CD4051 channel reaches through the resistor packs (from the copper). */
static const uint8_t xl_j8_u24[8] = { 6, 1, 4, 7, 2, 8, 3, 5 };          /* K3-K5 channel -> J8 pin */
static const uint8_t xl_j8_u25[8] = { 16, 15, 12, 17, 10, 14, 11, 13 };  /* K0-K2 channel -> J8 pin */

static int xl_j8_net(const atari800_t *a, int j8pin) {
    if (a->p_xl_j8 < 0) return -1;
    char pad[4];
    snprintf(pad, sizeof(pad), "%d", j8pin);
    int pi = atari800_pad_pin(a, a->p_xl_j8, pad);
    if (pi < 0 || a->sim.pins[pi].fault == PF_OPEN) return -1;
    return a->sim.pins[pi].net;
}

/* The scan code a key answers to (KBCODE bits 0-5), or -1 for SHIFT/CTRL/BREAK. */
static int xl_key_code(int akey, int *mod_row) {
    int r = key_matrix[akey][0], c = key_matrix[akey][1];
    int R = -1, C = -1;
    for (int i = 0; i < 8; i++) {
        if (kscan_row[i] == r) R = i;
        if (c < 8 && kscan_col[i] == c) C = i;
    }
    if (R < 0) return -2;
    if (c == 8) { *mod_row = R; return -1; }
    return C < 0 ? -2 : R * 8 + C;
}

static void xl_join_part(net_sim_t *s, const sim_part_t *p, int a_, int b_) {
    if (p->removed || p->rfault == RF_OPEN || !xl_pins_ok(s, p, a_, b_)) return;
    net_sim_join(s, s->pins[p->first_pin + a_].net, s->pins[p->first_pin + b_].net);
}

static void xl_rebuild_joins(atari800_t *a) {
    net_sim_t *s = &a->sim;

    /* Links: inductors and beads, the power switch, the jumpers, series resistors. */
    for (int i = 0; i < s->nparts; i++) {
        const sim_part_t *p = &s->parts[i];
        if (!strncmp(p->ref, "VB_", 3)) continue;
        if (a->xe && !strcmp(p->ref, "W2")) continue;   /* PAL color jumper: open on NTSC boards */
        if (!strcmp(p->ref, "S1") || !strcmp(p->ref, "SW1")) {
            /* Power switch, ON: the common pin 1 (J7 +5 V) closes to pin 2 (+5V). */
            int pa = atari800_pad_pin(a, i, "1") - p->first_pin, pb = atari800_pad_pin(a, i, "2") - p->first_pin;
            if (pa >= 0 && pb >= 0) xl_join_part(s, p, pa, pb);
        } else if (p->kind == PART_LINK && p->npins == 2) xl_join_part(s, p, 0, 1);
        else if (p->kind == PART_RESISTOR && p->npins == 2 && xl_series_resistor(a, p->ref)) xl_join_part(s, p, 0, 1);
        else if (!strncmp(p->ref, "RN", 2) && p->npins == 8)
            for (int k = 0; k < 8; k += 2) {
                /* pads are ordered by number: pins 1-2, 3-4, 5-6, 7-8 are the four resistors */
                if (!p->removed) {
                    int pa = atari800_pad_pin(a, i, (char[]){ (char)('1' + k), 0 });
                    int pb = atari800_pad_pin(a, i, (char[]){ (char)('2' + k), 0 });
                    if (pa >= 0 && pb >= 0 && s->pins[pa].fault != PF_OPEN && s->pins[pb].fault != PF_OPEN &&
                        p->rfault != RF_OPEN)
                        net_sim_join(s, s->pins[pa].net, s->pins[pb].net);
                }
            }
    }

    sio_jack_joins(a);

    if (a->xe) {
        xe_input_joins(a);
        goto joysticks;
    }

    /* Keyboard: a key closes a K0-K2 line to a K3-K5 line on J8. SHIFT, CTRL and BREAK close
     * /KR2 (J8 pin 9) to the K3-K5 line POKEY scans them on. */
    for (int k = 1; k < AKEY_COUNT; k++) {
        if (!a->keys[k]) continue;
        int mod_row = -1, code = xl_key_code(k, &mod_row);
        int na, nb;
        if (code >= 0) {
            na = xl_j8_net(a, xl_j8_u25[(~code) & 7]);
            nb = xl_j8_net(a, xl_j8_u24[(~code >> 3) & 7]);
        } else if (code == -1) {
            na = xl_j8_net(a, 9);
            nb = xl_j8_net(a, xl_j8_u24[(~mod_row) & 7]);
        } else continue;
        if (na >= 0 && nb >= 0) net_sim_join(s, na, nb);
    }

    /* START, SELECT, OPTION close J8 pins 20, 21, 22 to ground (pin 18). RESET is the RC. */
    static const int con_pin[CON_SW_COUNT] = { 0, 20, 21, 22 };
    for (int sw = CON_SW_START; sw < CON_SW_COUNT; sw++) {
        if (!a->console_sw[sw]) continue;
        int na = xl_j8_net(a, con_pin[sw]), ng = xl_j8_net(a, 18);
        if (na >= 0 && ng >= 0) net_sim_join(s, na, ng);
    }
    if (a->console_sw[CON_SW_RESET]) {
        int na = xl_j8_net(a, 23), ng = xl_j8_net(a, 18);
        if (na >= 0 && ng >= 0) net_sim_join(s, na, ng);
    }

joysticks:
    /* Joysticks: port 1 is J6 (PA0-PA3, TRIG0), port 2 is J5 (PA4-PA7, TRIG1). */
    const int joy_part[2] = { a->p_xl_j6, a->p_xl_j5 };
    for (int pt = 0; pt < 2; pt++) {
        if (!a->joy[pt] || joy_part[pt] < 0) continue;
        int p0 = s->parts[joy_part[pt]].first_pin;
        if (s->pins[p0 + 7].fault == PF_OPEN) continue;
        for (int c = 0; c < 5; c++) {
            if (!(a->joy[pt] & (1u << c))) continue;
            int pin = c < 4 ? c : 5;
            if (s->pins[p0 + pin].fault == PF_OPEN) continue;
            net_sim_join(s, s->pins[p0 + pin].net, s->pins[p0 + 7].net);
        }
    }
#ifdef HAVE_VBXE
    if (a->xe) vbxe_board_joins(a);
#endif
}

static void xl_setup_passives(atari800_t *a) {
    net_sim_t *s = &a->sim;
    for (int i = 0; i < s->nparts; i++) {
        sim_part_t *p = &s->parts[i];
        if (p->kind != PART_RESISTOR || p->npins != 2 || xl_series_resistor(a, p->ref)) continue;
        int p1 = p->first_pin, p2 = p->first_pin + 1;
        const char *n1 = s->pins[p1].net >= 0 ? s->nets[s->pins[p1].net].name : "";
        const char *n2 = s->pins[p2].net >= 0 ? s->nets[s->pins[p2].net].name : "";
        bool v1 = !strncmp(n1, "+5", 2), v2 = !strncmp(n2, "+5", 2);
        bool g1 = !strcmp(n1, "GND"), g2 = !strcmp(n2, "GND");
        if (v1 && !v2 && !g2)      passive_configure(s, i, PASSIVE_PULLUP, p2, p1);
        else if (v2 && !v1 && !g1) passive_configure(s, i, PASSIVE_PULLUP, p1, p2);
        else if (g1 && !v2)        passive_configure(s, i, PASSIVE_PULLDOWN, p2, p1);
        else if (g2 && !v1)        passive_configure(s, i, PASSIVE_PULLDOWN, p1, p2);
    }
}

/* ------------------------------------------------------------------------ */
/* DRAM cells                                                                */
/* ------------------------------------------------------------------------ */

/* U26/U27 are inverting 74LS158s: with the select low (row) MAk = /Ak, with it high (column)
 * MAk = /A(k+8). The 4164's address pins A0-A7 are MA0-MA7. */
static int xl_dram_cell(uint16_t addr) {
    unsigned row = (~addr) & 0xFFu, col = (~addr >> 8) & 0xFFu;
    return (int)((row << 8) | col);
}

static uint8_t xl_dram_peek(const atari800_t *a, uint16_t addr) {
    if (a->xe) return xe_dram_peek(a, 0, addr);
    int cell = xl_dram_cell(addr);
    uint8_t v = 0;
    for (int bit = 0; bit < 8; bit++) {
        int pi = a->p_xl_ram[bit];
        if (pi < 0 || a->sim.parts[pi].removed) continue;     /* a pulled chip holds no bit here */
        const dram4164_state_t *st = a->sim.parts[pi].state;
        if (st && st->cells[cell]) v |= (uint8_t)(1u << bit);
    }
    return v;
}

static void xl_dram_poke(atari800_t *a, uint16_t addr, uint8_t val) {
    if (a->xe) { xe_dram_poke(a, 0, addr, val); return; }
    int cell = xl_dram_cell(addr);
    for (int bit = 0; bit < 8; bit++) {
        int pi = a->p_xl_ram[bit];
        if (pi < 0 || a->sim.parts[pi].removed) continue;     /* a pulled chip takes nothing */
        dram4164_state_t *st = a->sim.parts[pi].state;
        if (st) st->cells[cell] = (val >> bit) & 1;
    }
}

/* ------------------------------------------------------------------------ */
/* One bus cycle                                                             */
/* ------------------------------------------------------------------------ */

static void xl_run_pin(atari800_t *a, int cycles) {
    net_sim_t *s = &a->sim;
    const double dt = 1.0 / ATARI_CPU_HZ;

    for (int cyc = 0; cyc < cycles; cyc++) {
        sim_part_t *p_an  = &s->parts[a->p_antic];
        sim_part_t *p_gt  = &s->parts[a->p_gtia];
        sim_part_t *p_pk  = &s->parts[a->p_pokey];
        sim_part_t *p_pia = &s->parts[a->p_pia];
        sim_part_t *p_cpu = &s->parts[a->p_cpu];

        if (a->xe) xe_rst_step(a, dt);
        else       xl_rc_step(a, dt);

        /* The CPU advances by the cycle it was allowed to run last time. */
        if (a->xl_halted) a->seen_phi0 = 0;
        step_cpu_core(a);

        if (a->antic.out_en) { a->antic.out_en = false; net_sim_mark_dirty(s, a->p_antic); }
        if (a->pia.out_en)   { a->pia.out_en   = false; net_sim_mark_dirty(s, a->p_pia); }

        if (!p_an->dead && pin_in(s, p_an, 36)) {
            antic_begin_cycle(&a->antic, pin_in(s, p_an, 6), pin_in(s, p_an, 4));
            net_sim_mark_dirty(s, a->p_antic);
        }
        /* /HALT has been on the wire since PHI2 of the last cycle (antic_announce_halt); SALLY
         * takes it in here, as that PHI2 ends. */
        if (!p_an->dead && pin_in(s, p_an, 36) && a->halt_told != (uint8_t)a->antic.halt_active)
            a->halt_late++;
        a->xl_halt_latch = (uint8_t)(p_cpu->dead || pin_in(s, p_cpu, 35));
        net_sim_mark_dirty(s, a->p_cpu);

        /* ---- STEP 0: PHI1 first half ---- */
        step_osc_half(a, 1, 0, a->antic.an_phi1);
        net_sim_mark_dirty(s, a->p_xl_mux[0]);
        net_sim_mark_dirty(s, a->p_xl_mux[1]);
        for (int ri = 0; ri < 2; ri++) {
            int rp = a->p_xl_rom[ri];
            if (rp < 0 || s->parts[rp].dead) continue;
            rom_chip_state_t *rst = s->parts[rp].state;
            if (!pin_in(s, &s->parts[rp], 20) || (rst && rst->out_cache != -1))
                net_sim_mark_dirty(s, rp);
        }
        xs_wake(a);         /* sockets: a plug sees the new cycle's address */
        xs_time(a, false);
        net_sim_settle(s);
        xs_leads_settle(a);
        uint16_t cols0 = 0;
        if (!p_gt->dead) {
            uint8_t an_in = (uint8_t)(pin_in(s, p_gt, 18) | (pin_in(s, p_gt, 19) << 1) | (pin_in(s, p_gt, 20) << 2));
            cols0 = gtia_cycle(&a->gtia, an_in, a->antic.scan_y, a->antic.cycle_x * 2);
            net_sim_mark_dirty(s, a->p_gtia);
            net_sim_settle(s);
        }
        render_physical_video_clock(a, cols0, a->antic.scan_y, a->antic.cycle_x * 2);
        sample_step(a);

        /* ---- STEP 1: PHI1 second half ---- */
        step_osc_half(a, 0, 0, a->antic.an_phi1);
        sample_step(a);

        /* ---- STEP 2: PHI2 first half ---- */
        step_osc_half(a, 1, 1, a->antic.an_phi2);
        a->xl_halted = !p_cpu->dead && !a->xl_halt_latch;

        if (!p_an->dead && pin_in(s, p_an, 29) && pin_in(s, p_an, 14) && !a->antic.halt_active) {
            uint16_t bus_a = (uint16_t)ic_read_bus(s, p_an, antic_addr_pins, 16);
            if ((bus_a & 0xFF00u) == 0xD400u) {
                a->antic.out_en = true;
                a->antic.out_data = antic_read(&a->antic, (uint8_t)bus_a);
                net_sim_mark_dirty(s, a->p_antic);
            }
        }
        if (!p_pia->dead) {
            if (!pin_in(s, p_pia, 34)) {
                pia6520_reset(&a->pia);
                net_sim_mark_dirty(s, a->p_pia);
            } else {
                int ctl = pia_ctl_pins(&a->pia);
                pia6520_edges(&a->pia, pin_in(s, p_pia, 40), pin_in(s, p_pia, 39),
                              pin_in(s, p_pia, 18), pin_in(s, p_pia, 19));
                if (pia_ctl_pins(&a->pia) != ctl) net_sim_mark_dirty(s, a->p_pia);
                bool pia_sel = !pin_in(s, p_pia, 23) && pin_in(s, p_pia, 22) &&
                               pin_in(s, p_pia, 24) && pin_in(s, p_pia, 25);
                if (pia_sel && pin_in(s, p_pia, 21)) {
                    uint8_t rs = (uint8_t)ic_read_bus(s, p_pia, pia_rs_pins, 2);
                    uint8_t pa = (uint8_t)ic_read_bus(s, p_pia, pia_pa_pins, 8);
                    uint8_t pb = (uint8_t)ic_read_bus(s, p_pia, pia_pb_pins, 8);
                    a->pia.out_en = true;
                    a->pia.out_data = pia6520_read(&a->pia, rs, pa, pb);
                    net_sim_mark_dirty(s, a->p_pia);
                }
            }
        }
        xs_wake(a);
        xs_time(a, true);
        net_sim_settle(s);
        xs_leads_settle(a);

        uint16_t cols1 = 0;
        bool gt_halt = false;       /* GTIA's /HALT for this cycle, before ANTIC puts out the next */
        if (!p_gt->dead) {
            gt_halt = !pin_in(s, p_gt, 26);
            uint8_t an_in = (uint8_t)(pin_in(s, p_gt, 18) | (pin_in(s, p_gt, 19) << 1) | (pin_in(s, p_gt, 20) << 2));
            cols1 = gtia_cycle(&a->gtia, an_in, a->antic.scan_y, a->antic.cycle_x * 2 + 1);
            if (a->gtia.gractl & 0x04)
                for (int t = 0; t < 4; t++)
                    if (!pin_in(s, p_gt, 8 + t)) a->gtia.trig_latch[t] = 0;
            net_sim_mark_dirty(s, a->p_gtia);
            net_sim_settle(s);
        }
        render_physical_video_clock(a, cols1, a->antic.scan_y, a->antic.cycle_x * 2 + 1);
        sample_step(a);

        /* ---- STEP 3: PHI2 second half ---- */
        /* /HALT for the next cycle changes in the second half of PHI2, after the color clock's
         * rising edge in the middle of the cycle. */
        antic_announce_halt(a, p_an);
        step_osc_half(a, 0, 1, a->antic.an_phi2);

        if (!p_an->dead && pin_in(s, p_an, 29) && !pin_in(s, p_an, 14)) {
            uint16_t bus_a = (uint16_t)ic_read_bus(s, p_an, antic_addr_pins, 16);
            if ((bus_a & 0xFF00u) == 0xD400u) {
                antic_write(&a->antic, (uint8_t)bus_a, (uint8_t)ic_read_bus(s, p_an, antic_data_pins, 8));
                net_sim_mark_dirty(s, a->p_antic);
            }
        }
        if (!p_gt->dead && !pin_in(s, p_gt, 32) && !pin_in(s, p_gt, 33) && pin_in(s, p_gt, 30)) {
            gtia_write(&a->gtia, (uint8_t)ic_read_bus(s, p_gt, gtia_addr_pins, 5),
                       (uint8_t)ic_read_bus(s, p_gt, gtia_data_pins, 8));
            net_sim_mark_dirty(s, a->p_gtia);
        }
        if (!p_pk->dead && pin_in(s, p_pk, 7)) {
            if (!pin_in(s, p_pk, 30) && pin_in(s, p_pk, 31) && !pin_in(s, p_pk, 32))
                pokey_write(&a->pokey, (uint8_t)ic_read_bus(s, p_pk, pokey_addr_pins, 4),
                            (uint8_t)ic_read_bus(s, p_pk, pokey_data_pins, 8));
            pokey_phi2_tick(&a->pokey, pin_in(s, p_pk, 25), pin_in(s, p_pk, 16), pin_in(s, p_pk, 24));
            net_sim_mark_dirty(s, a->p_pokey);
        }
        if (!p_pia->dead && pin_in(s, p_pia, 34)) {
            bool pia_sel = !pin_in(s, p_pia, 23) && pin_in(s, p_pia, 22) &&
                           pin_in(s, p_pia, 24) && pin_in(s, p_pia, 25);
            if (pia_sel && !pin_in(s, p_pia, 21)) {
                pia6520_write(&a->pia, (uint8_t)ic_read_bus(s, p_pia, pia_rs_pins, 2),
                              (uint8_t)ic_read_bus(s, p_pia, pia_data_pins, 8));
                net_sim_mark_dirty(s, a->p_pia);
            }
        }


        sio_port_pin_step(a);       /* the block cabled to the SIO jack */

        if (!p_an->dead && (a->antic.halt_active || a->antic.virt_active))
            antic_complete_dma(&a->antic, (uint8_t)ic_read_bus(s, p_an, antic_data_pins, 8));
        if (!p_gt->dead) gtia_bus_cycle(&a->gtia, gt_halt, (uint8_t)ic_read_bus(s, p_gt, gtia_data_pins, 8));
        if (!p_cpu->dead && !a->xl_halted && pin_in(s, p_cpu, 37) && (a->cpu_pins & M6502_RW))
            M6502_SET_DATA(a->cpu_pins, (uint8_t)ic_read_bus(s, p_cpu, cpu6502_data_pins, 8));

        sample_step(a);

        if (logic_recording(&a->la)) {
            la_bus_t b;
            b.addr = (uint16_t)ic_read_bus(s, p_an, antic_addr_pins, 16);
            b.data = (uint8_t)ic_read_bus(s, p_an, antic_data_pins, 8);
            bool dma = a->antic.halt_active;
            /* SYNC from the CPU's own pin state: the board leaves SALLY's pin 7 unconnected, so
             * the pad has no net to read it back from */
            b.flags = (uint8_t)((dma ? LB_READ | LB_DMA : (pin_in(s, p_cpu, 36) ? LB_READ : 0) |
                                                         ((a->cpu_pins & M6502_SYNC) ? LB_SYNC : 0)) |
                                (!pin_in(s, p_cpu, 4) ? LB_IRQ : 0) | (!pin_in(s, p_cpu, 6) ? LB_NMI : 0) |
                                (a->antic.scan_y >= 248 ? LB_VBL : 0) | (a->antic.wsync_halt ? LB_WSYNC : 0));
            logic_fast_t fs = { 0 };
            logic_sample(a, b, &fs, false);
        }

        antic_trace_cycle(a);
        if (!p_an->dead && pin_in(s, p_an, 36) && antic_end_cycle(&a->antic))
            antic_trace_frame_end();
        a->sync_watchdog++;
        sample_audio_cycle(a);
        s->cycle++;
    }
}

/* ------------------------------------------------------------------------ */
/* Creation                                                                  */
/* ------------------------------------------------------------------------ */

atari800_t *atari800_create_xl(bool with_basic) {
    return xl_create_board(with_basic, false);
}

static atari800_t *xl_create_board(bool with_basic, bool xe) {
    atari800_t *a = calloc(1, sizeof(*a));
    a->xl = true;
    a->xe = xe;
    a->screen = calloc(GTIA_SCREEN_W * GTIA_SCREEN_H, sizeof(uint32_t));
    a->vtap = calloc(VTAP_SIZE, sizeof(uint32_t));
    a->fast_enabled = true;
    a->scope_pin = -1;
    a->xl_osc_sig = 0;

    net_sim_desc_t desc = { .rail_of = xl_rail_of, .kind_of = xl_kind_of, .cycles_per_us = ATARI_CPU_HZ / 1e6 };
    net_sim_init(&a->sim, bench_load(a, xe ? &bd_atari130xe : &bd_atari800xl), &desc);
    net_sim_t *s = &a->sim;
    for (int i = 0; i < s->nparts; i++) s->parts[i].user = a;

    a->st_hi    = calloc((size_t)s->nnets, sizeof(uint32_t));
    a->st_lo    = calloc((size_t)s->nnets, sizeof(uint32_t));
    a->st_float = calloc((size_t)s->nnets, sizeof(uint32_t));
    a->st_fight = calloc((size_t)s->nnets, sizeof(uint32_t));
    a->pst_hi   = calloc((size_t)s->npins, sizeof(uint32_t));
    a->pst_lo   = calloc((size_t)s->npins, sizeof(uint32_t));
    a->pst_off  = calloc((size_t)s->npins, sizeof(uint32_t));
    a->pst_weak = calloc((size_t)s->npins, sizeof(uint32_t));

    /* The 800's own part indices do not exist on this board. */
    a->p_rom_f = a->p_rom_e = a->p_rom_math = -1;
    a->p_x101 = a->p_a103 = a->p_a104 = a->p_q102 = -1;
    a->p_a201 = a->p_a202 = a->p_cr201 = a->p_a203 = -1;
    a->p_left_cart = a->p_right_cart = -1;
    for (int i = 0; i < 4; i++) a->p_lc_rom[i] = -1;
    a->p_lc_rd5 = a->p_lc_rd4 = a->p_lc_edge = -1;
    for (int sl = 0; sl < 3; sl++) {
        a->p_ram_z501[sl] = -1;
        a->p_ram_mux[sl][0] = a->p_ram_mux[sl][1] = -1;
        for (int b = 0; b < 8; b++) a->p_ram[sl][b] = -1;
    }

    int nmetas = N_XL_PARTS;
    const part_meta_t *metas = xe ? xe_parts(&nmetas) : xl_board_parts;
    for (int i = 0; i < nmetas; i++) {
        int idx = net_sim_find_part(s, metas[i].ref);
        if (idx >= 0 && metas[i].type) ic_bind_type(s, idx, metas[i].type);
    }
    a->p_cpu   = net_sim_find_part(s, "U8");
    a->p_antic = net_sim_find_part(s, "U7");
    a->p_gtia  = net_sim_find_part(s, "U17");
    a->p_pokey = net_sim_find_part(s, "U22");
    a->p_pia   = net_sim_find_part(s, "U23");
    a->p_q8    = net_sim_find_part(s, "Q8");
    a->p_c49   = net_sim_find_part(s, "C49");
    a->p_r39   = net_sim_find_part(s, "R39");
    a->p_r40   = net_sim_find_part(s, "R40");
    a->p_l14   = net_sim_find_part(s, xe ? "L4" : "L14");     /* the RESET key's inductor */
    /* The cartridge slot (J4; JA4 on the 130XE). A cartridge holds RD5 high, and RD4 too when it
     * is 16K; the MMU then answers $A000-$BFFF with /S5 and $8000-$9FFF with /S4. */
    a->p_left_cart = net_sim_find_part(s, xe ? "JA4" : "J4");
    slot_setup(a, a->p_left_cart, "CARTRIDGE", NULL, CARTP_S4, CARTP_S5, CARTP_RD4, CARTP_RD5);
    a->p_xl_j8 = net_sim_find_part(s, "J8");
    a->p_xl_j5 = net_sim_find_part(s, "J5");
    a->p_xl_j6 = net_sim_find_part(s, "J6");
    /* The parts the bus cycle re-evaluates at the start of every cycle: the XL's address muxes,
     * or the 130XE's FREDDIE and EMMU. */
    a->p_xl_mux[0] = net_sim_find_part(s, xe ? "U6" : "U26");
    a->p_xl_mux[1] = net_sim_find_part(s, xe ? "U34" : "U27");
    a->p_xl_rom[0] = net_sim_find_part(s, "U5");
    a->p_xl_rom[1] = net_sim_find_part(s, "U4");
    for (int b = 0; b < 8; b++) {
        char ref[8];
        snprintf(ref, sizeof(ref), "U%d", 9 + b);
        a->p_xl_ram[b] = net_sim_find_part(s, ref);
    }
    for (int i = 0; i < XL_OSC_NPARTS; i++) a->p_xl_osc_part[i] = xe ? -1 : net_sim_find_part(s, xl_osc_parts[i]);
    if (xe) {
        for (int b = 0; b < 8; b++) {
            char ref[8];
            snprintf(ref, sizeof(ref), "U%d", 9 + b);
            a->p_xe_ram[b] = net_sim_find_part(s, ref);
            snprintf(ref, sizeof(ref), "U%d", 26 + b);
            a->p_xe_ram[8 + b] = net_sim_find_part(s, ref);
        }
        a->p_xe_freddie = net_sim_find_part(s, "U6");
        a->p_xe_ya1 = net_sim_find_part(s, "YA1");
        a->p_pal_y2 = net_sim_find_part(s, "Y2");
        a->p_xe_emmu    = net_sim_find_part(s, "U34");
        a->p_xe_u35     = net_sim_find_part(s, "U35");
        a->p_xe_c200    = net_sim_find_part(s, "C200");
        a->p_xe_r200    = net_sim_find_part(s, "R200");
        a->p_c49 = a->p_q8 = -1;
        a->xl_osc_runs = true;     /* FREDDIE's oscillator: Q4/Q5 and YA1 are not solved */
    }

    memcpy(a->xl_os_rom, rom_altirraos_xl, sizeof(a->xl_os_rom));
    memcpy(a->xl_basic_rom, rom_altirra_basic, sizeof(a->xl_basic_rom));
    /* A800HW_XL_OS_ROM / A800HW_XL_BASIC_ROM=file: a 16K OS or 8K BASIC image for U5 in place of
     * the built-in ones, as A800HW_OS_ROM is for the 800. They are only ever read from the file. */
    xl_rom_from_file("A800HW_XL_OS_ROM", a->xl_os_rom, sizeof(a->xl_os_rom));
    xl_rom_from_file("A800HW_XL_BASIC_ROM", a->xl_basic_rom, sizeof(a->xl_basic_rom));
    ((rom_chip_state_t *)s->parts[a->p_xl_rom[0]].state)->data = a->xl_os_rom;
    ((rom_chip_state_t *)s->parts[a->p_xl_rom[1]].state)->data = a->xl_basic_rom;
    (void)with_basic;   /* BASIC is built in; OPTION at power-on turns it off, as on the real XL */

    /* Video and audio taps: U20 buffers GTIA's luminance and sync into the video amplifier. */
    a->p_xl_u20 = net_sim_find_part(s, "U20");
    sim_part_t *u20 = &s->parts[a->p_xl_u20];
    /* Luminance bit n is the U20 output fed from the GTIA pin the chip model drives with bit n
     * (22, 23, 24, 31, as in the XL Service Manual's GTIA pin table). The XL schematic labels
     * those nets LUM1, LUM2, LUM3, LUM0 and weights its ladder that way; the two Atari documents
     * disagree, see the board notes. */
    a->pin_vid_lum[0] = part_pin(u20, 12);   /* GTIA 22 -> U20 11 -> 12 */
    a->pin_vid_lum[1] = part_pin(u20, 4);    /* GTIA 23 -> U20 5 -> 4 */
    a->pin_vid_lum[2] = part_pin(u20, 2);    /* GTIA 24 -> U20 3 -> 2 */
    a->pin_vid_lum[3] = part_pin(u20, 6);    /* GTIA 31 -> U20 7 -> 6 */
    a->pin_vid_sync   = part_pin(u20, 15);
    a->pin_vid_comp   = -1;
    a->pin_vid_col    = part_pin(&s->parts[a->p_gtia], 21);
    a->pin_consol_spk = part_pin(&s->parts[a->p_gtia], 15);
    a->pin_pokey_aud  = part_pin(&s->parts[a->p_pokey], 37);
    int j2 = net_sim_find_part(s, "J2");
    a->pin_mon_lum = atari800_pad_pin(a, j2, "1");
    a->pin_mon_gnd = atari800_pad_pin(a, j2, "2");
    a->pin_mon_aud = atari800_pad_pin(a, j2, "3");
    a->pin_mon_vid = atari800_pad_pin(a, j2, "4");
    /* J2 pin 5 is not connected on the 800XL: chroma is mixed into composite (J2 pin 4) by
     * Q2/Q4/Q5, which are not simulated as a circuit; the monitor takes it from GTIA COLOR. */
    a->pin_mon_chr = part_pin(&s->parts[a->p_gtia], 21);
    a->p_xl_r38 = net_sim_find_part(s, "R38");
    static const char *const aud[9] = { "U1", "R1", "R4", "R6", "R7", "R5", "C17", "C20", "C23" };
    for (int i = 0; i < 9; i++) a->p_xl_aud[i] = net_sim_find_part(s, aud[i]);
    if (xe) {
        /* The 130XE's RF modulator A1 sits on the board: audio in 1, video in 2, +5 V (L13) 4. */
        int a1 = net_sim_find_part(s, "A1");
        a->pin_xl_aud_rf = atari800_pad_pin(a, a1, "1");
        a->pin_rf_out = atari800_pad_pin(a, a1, "2");
        a->pin_xl_rf_pwr = atari800_pad_pin(a, a1, "4");
        a->pin_xl_rf_gnd = atari800_pad_pin(a, a1, "6");
    } else {
        a->pin_xl_aud_rf = atari800_pad_pin(a, net_sim_find_part(s, "J3"), "3");
        /* The RF modulator can plugs into J3: video in on pin 1, its +5 V on pin 2, ground. */
        int j3 = net_sim_find_part(s, "J3");
        a->pin_rf_out = atari800_pad_pin(a, j3, "1");
        a->pin_xl_rf_pwr = atari800_pad_pin(a, j3, "2");
        a->pin_xl_rf_gnd = atari800_pad_pin(a, j3, "GND");
    }

    sio_jack_bind(a, "J1");
    sio_port_setup(a, a->p_sio_jack);
    video_ports_setup(a);
    xs_setup(a);
#ifdef HAVE_VBXE
    if (xe) vbxe_board_bind(a);
#endif

    xl_setup_passives(a);
    setup_connector_funcs(a);

    char bname[16];
    for (int i = 0; i < 16; i++) {
        snprintf(bname, sizeof(bname), "A%d", i);
        net_sim_set_bus_bit(s, net_sim_find_net(s, bname), i);
    }
    for (int i = 0; i < 8; i++) {
        snprintf(bname, sizeof(bname), "D%d", i);
        net_sim_set_bus_bit(s, net_sim_find_net(s, bname), 16 + i);
        snprintf(bname, sizeof(bname), xe ? "RA%d" : "MD%d", i);
        if (!xe) net_sim_set_bus_bit(s, net_sim_find_net(s, bname), 24 + i);
        else     net_sim_set_bus_bit(s, net_sim_find_net(s, bname), 32 + i);
        snprintf(bname, sizeof(bname), "MA%d", i);
        if (!xe) net_sim_set_bus_bit(s, net_sim_find_net(s, bname), 32 + i);
    }

    a->net_gnd = net_sim_find_net(s, "GND");
    a->net_vcc = net_sim_find_net(s, "+5A");
    a->net_kr2 = net_sim_find_net(s, "KR2");
    for (int i = 0; i < 8; i++) a->net_kbr[i] = a->net_kbc[i] = -1;
    for (int i = 0; i < CON_SW_COUNT; i++) a->net_con[i] = -1;

    if (a->p_antic >= 0) a->scope_pin = part_pin(&s->parts[a->p_antic], 13);

    atari800_power_on(a);
    return a;
}

static const part_meta_t *xl_find_meta(const atari800_t *a, const char *ref) {
    if (a->xe) return xe_find_meta(ref);
    for (int i = 0; i < N_XL_PARTS; i++)
        if (!strcmp(xl_board_parts[i].ref, ref)) return &xl_board_parts[i];
    return NULL;
}

static const conn_meta_t *xl_conns(const atari800_t *a, int *n) {
    if (a->xe) return xe_conns(n);
    *n = N_XL_CONNS;
    return xl_board_conns;
}

/* The modulator puts out a carrier only while J3 gives it +5 V and ground and its video input
 * (J3 pin 1, from Q3 through R54 and L6) is driven. */
static bool xl_jack_level(const net_sim_t *s, int pin, int level) {
    if (pin < 0 || s->pins[pin].fault != PF_OK || s->pins[pin].root < 0) return false;
    const sim_net_t *n = &s->nets[s->pins[pin].root];
    if (level == 0 && n->rail == RAIL_GND) return true;
    if (level == 1 && n->rail == RAIL_VCC) return true;
    return n->strength >= S_STRONG && (level < 0 || n->level == level);
}

static bool xl_rf_ok(const atari800_t *a) {
    const net_sim_t *s = &a->sim;
    return xl_jack_level(s, a->pin_xl_rf_pwr, 1) && xl_jack_level(s, a->pin_xl_rf_gnd, 0) &&
           xl_jack_level(s, a->pin_rf_out, -1);
}

/* ------------------------------------------------------------------------ */
/* Audio: the U1 mixer                                                       */
/* ------------------------------------------------------------------------ */

static float xl_hp_coef(double r, double c) {
    if (isinf(r) || r <= 0) return 0.0f;
    double rc = r * c, dt = 1.0 / ATARI_CPU_HZ;
    return (float)(rc / (rc + dt));
}

/* Gains and coupling from the mixer's parts as they are now (once per run call). */
static void xl_audio_update(atari800_t *a) {
    const net_sim_t *s = &a->sim;
    const int *p = a->p_xl_aud;
    const double r1_nom = a->xe ? 22e3 : 2.2e3;     /* R1 is 22K on the 130XE */
    bool u1 = p[0] >= 0 && !s->parts[p[0]].dead;
    double r1 = xl_res_ohms(s, p[1], r1_nom), r4 = xl_res_ohms(s, p[2], 56e3), r6 = xl_res_ohms(s, p[3], 68e3),
           r7 = xl_res_ohms(s, p[4], 2e3), r5 = xl_res_ohms(s, p[5], 470e3);
    int c17 = xl_an_fault(s, p[6]), c20 = xl_an_fault(s, p[7]), c23 = xl_an_fault(s, p[8]);
    const double gp_nom = (r1_nom / 56e3) * (68e3 / 2e3), gc_nom = 68e3 / 470e3;
    a->xl_aud_ok = u1 && !isinf(r6);            /* no feedback: the stage sits at a rail */
    double gp = (isinf(r1) || isinf(r4) || isinf(r7) || c17 == AN_OPEN || c17 == AN_REMOVED ||
                 c20 == AN_OPEN || c20 == AN_REMOVED) ? 0 : (r1 / r4) * (r6 / r7);
    double gc = (isinf(r5) || c23 == AN_OPEN || c23 == AN_REMOVED) ? 0 : r6 / r5;
    a->xl_aud_gp = (float)(gp / gp_nom);
    a->xl_aud_gc = (float)(gc / gc_nom);
    a->xl_aud_k1 = c17 == AN_SHORT ? 1.0f : xl_hp_coef(r4, 0.047e-6);
    a->xl_aud_k2 = c20 == AN_SHORT ? 1.0f : xl_hp_coef(r7, 4.7e-6);
    a->xl_aud_kc = c23 == AN_SHORT ? 1.0f : xl_hp_coef(r5, 0.047e-6);
}

static bool xl_audio_out(const atari800_t *a) {
    const net_sim_t *s = &a->sim;
    bool mon = a->pin_mon_aud >= 0 && s->pins[a->pin_mon_aud].fault == PF_OK && s->pins[a->pin_mon_aud].root >= 0 &&
               s->nets[s->pins[a->pin_mon_aud].root].strength >= S_STRONG;
    bool rf = xl_rf_ok(a) && a->pin_xl_aud_rf >= 0 && s->pins[a->pin_xl_aud_rf].fault == PF_OK;
    return mon || rf;
}

/* One cycle of AUDIO: POKEY's AUD and GTIA's keyclick (S3) through the coupling capacitors and
 * the two op-amp stages. Same loudness as the 800 bench when every part is good. */
static float xl_audio_sample(atari800_t *a) {
    net_sim_t *s = &a->sim;
    float xp = 0.0f, xc = 0.0f;
    if (!s->parts[a->p_pokey].dead && a->pin_pokey_aud >= 0 && s->pins[a->pin_pokey_aud].fault == PF_OK)
        xp = (float)pokey_audio_level(&a->pokey) * (0.55f / 60.0f);
    if (a->pin_consol_spk >= 0 && s->pins[a->pin_consol_spk].fault == PF_OK)
        xc = net_sim_read(s, a->pin_consol_spk) ? 0.18f : 0.0f;
    float y1 = a->xl_aud_k1 * (a->xl_aud_y1 + xp - a->xl_aud_x1);
    a->xl_aud_x1 = xp; a->xl_aud_y1 = y1;
    float y2 = a->xl_aud_k2 * (a->xl_aud_y2 + y1 - a->xl_aud_x2);
    a->xl_aud_x2 = y1; a->xl_aud_y2 = y2;
    float yc = a->xl_aud_kc * (a->xl_aud_yc + xc - a->xl_aud_xc);
    a->xl_aud_xc = xc; a->xl_aud_yc = yc;
    if (!a->xl_aud_ok || !xl_audio_out(a)) return 0.0f;
    return y2 * a->xl_aud_gp + yc * a->xl_aud_gc;
}

/* The fast path's audio: the same coupling filters, every part good. */
static float xl_audio_mix(atari800_t *a, float xp, float xc) {
    float y1 = a->xl_aud_k1 * (a->xl_aud_y1 + xp - a->xl_aud_x1);
    a->xl_aud_x1 = xp; a->xl_aud_y1 = y1;
    float y2 = a->xl_aud_k2 * (a->xl_aud_y2 + y1 - a->xl_aud_x2);
    a->xl_aud_x2 = y1; a->xl_aud_y2 = y2;
    float yc = a->xl_aud_kc * (a->xl_aud_yc + xc - a->xl_aud_xc);
    a->xl_aud_xc = xc; a->xl_aud_yc = yc;
    return y2 + yc;
}
