/* mcs48_test.c - the MCS-48 core (src/chips/mcs48.c) against Intel's manuals: every op code's
 * encoding, bytes and cycles from the 1980 MCS-48 User's Manual's summary (UM 4-5) and its
 * per-instruction pages (UM 4-9 to 4-36), each instruction's result and flags, DA A, the stack,
 * PSW and RETR, register banks and the program memory banks across 2K, the in-page rules of
 * DJNZ, the conditional jumps, MOVP, MOVP3 and JMPP, the timer's /32 prescaler and overflow,
 * the event counter on T1's falling edges, the interrupts (latency, priority, lockout and
 * RETR), the quasi-bidirectional ports, BUS, the 8243 strobe, CLK on T0, reset and single step,
 * and the bus cycles of an external fetch and of MOVX against the A.C. characteristics of the
 * 1985 Intel Microcontroller Handbook (HB 15-13), in units of the oscillator period t.
 *
 * External memories here are the test's own: an address latch following BUS while ALE is high,
 * a 4K program memory read with /PSEN at the latch and P20-P23, a 256 byte data memory under
 * /RD and /WR. The block test (i8040_test.c) does it with the 74LS373 block at pin level.
 *
 * No referee: every expected value here is the manuals'. */
#include <stdio.h>
#include <string.h>

#include "chips/mcs48.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
#define CHECKV(a, b) do { checks++; long _a = (long)(a), _b = (long)(b); \
    if (_a != _b) { printf("FAIL %s:%d %s = %ld (0x%lX), expected %ld (0x%lX)\n", __FILE__, __LINE__, #a, _a, _a, _b, _b); fails++; } } while (0)

/* ------------------------------------------------------------------ the chip and its board */

static mcs48_t m;
static mcs48_type_t part = MCS48_8050;
static uint8_t rom[4096];                   /* internal ROM contents for the 8048/8049/8050 */
static uint8_t xmem[4096];                  /* external program memory */
static uint8_t xram[256];                   /* external data memory */
static uint8_t latch, ext_p1 = 0xFF, ext_p2 = 0xFF, ext_bus = 0xFF;
static bool wr_was_low, ins_mode;
static uint8_t wr_data;

/* One record per oscillator half period, for the timing checks. */
#define TRACE_MAX 4000
static mcs48_pins_t tr[TRACE_MAX];
static int ntr;
static bool tracing;

/* The board for one half period: the latch, the memories, the port pins (a 0 in the chip's
 * latch is a hard 0; a 1 is the weak pull-up, which the outside may pull down). */
static void board(const mcs48_pins_t *o) {
    if (o->ale && o->db_out) latch = o->db;
    uint16_t addr = (uint16_t)(latch | (o->p2 & 0x0F) << 8);
    if (!o->psen) m.in_db = xmem[addr & 0xFFF];
    else if (!o->rd) m.in_db = ins_mode ? ext_bus : xram[latch];
    else m.in_db = o->db_out ? o->db : ext_bus;
    if (!o->wr) { wr_was_low = true; wr_data = o->db; }
    else if (wr_was_low) { wr_was_low = false; xram[latch] = wr_data; }
    m.in_p1 = (uint8_t)(o->p1 & (ext_p1 | o->p1_strong));
    uint8_t p2 = (uint8_t)(o->p2 & (ext_p2 | o->p2_strong));
    m.in_p2 = (uint8_t)((p2 & ~o->p2_off) | (ext_p2 & o->p2_off));
    if (tracing && ntr < TRACE_MAX) tr[ntr++] = *o;
}

static void state(void) {
    mcs48_pins_t o;
    for (int h = 0; h < 6; h++) { mcs48_pins(&m, h, &o); board(&o); }
    mcs48_state(&m);
}

static void cycle(void) { for (int i = 0; i < 5; i++) state(); }

/* Runs to the start of the next instruction; returns the machine cycles it took. */
static int insn(void) {
    uint64_t c = m.cycles;
    for (int n = 0; n < 50; n++) { state(); if (mcs48_at_insn_start(&m)) break; }
    return (int)(m.cycles - c);
}

/* Runs until an instruction starts at `to`; returns the cycles. */
static int run_to(uint16_t to) {
    uint64_t c = m.cycles;
    for (int n = 0; n < 200000; n++) {
        if (mcs48_at_insn_start(&m) && m.pc == to) break;
        state();
    }
    return (int)(m.cycles - c);
}

/* A program at 0 in the internal ROM (or external memory with `ext`), run out of reset. */
static void boot_part(mcs48_type_t t, const uint8_t *code, size_t n, bool ext) {
    part = t;
    memset(rom, 0, sizeof rom);
    memset(xmem, 0, sizeof xmem);
    memcpy(ext ? xmem : rom, code, n);
    mcs48_init(&m, t);
    if (m.rom_size) mcs48_load_rom(&m, rom, (size_t)m.rom_size);
    m.in_ea = ext && m.rom_size;
    m.in_t1 = true;
    m.in_reset_low = true;
    ext_p1 = ext_p2 = ext_bus = 0xFF;
    for (int i = 0; i < 5; i++) cycle();
    m.in_reset_low = false;
    for (int n = 0; n < 20 && !mcs48_at_insn_start(&m); n++) state();
}
static void boot(const uint8_t *code, size_t n) { boot_part(MCS48_8050, code, n, false); }

/* ------------------------------------------------------------------ the instruction set */

/* UM 4-5 (bytes, cycles) with the encodings of UM 4-9 to 4-36: `n` op codes from `op`, `step`
 * apart (the register, port, bit or address field). */
static const struct { uint8_t op, n, step, bytes, cycles; const char *name; } MANUAL[] = {
    { 0x68, 8, 1, 1, 1, "ADD A,Rr" },   { 0x60, 2, 1, 1, 1, "ADD A,@Rr" },  { 0x03, 1, 1, 2, 2, "ADD A,#data" },
    { 0x78, 8, 1, 1, 1, "ADDC A,Rr" },  { 0x70, 2, 1, 1, 1, "ADDC A,@Rr" }, { 0x13, 1, 1, 2, 2, "ADDC A,#data" },
    { 0x58, 8, 1, 1, 1, "ANL A,Rr" },   { 0x50, 2, 1, 1, 1, "ANL A,@Rr" },  { 0x53, 1, 1, 2, 2, "ANL A,#data" },
    { 0x48, 8, 1, 1, 1, "ORL A,Rr" },   { 0x40, 2, 1, 1, 1, "ORL A,@Rr" },  { 0x43, 1, 1, 2, 2, "ORL A,#data" },
    { 0xD8, 8, 1, 1, 1, "XRL A,Rr" },   { 0xD0, 2, 1, 1, 1, "XRL A,@Rr" },  { 0xD3, 1, 1, 2, 2, "XRL A,#data" },
    { 0x17, 1, 1, 1, 1, "INC A" },      { 0x07, 1, 1, 1, 1, "DEC A" },      { 0x27, 1, 1, 1, 1, "CLR A" },
    { 0x37, 1, 1, 1, 1, "CPL A" },      { 0x57, 1, 1, 1, 1, "DA A" },       { 0x47, 1, 1, 1, 1, "SWAP A" },
    { 0xE7, 1, 1, 1, 1, "RL A" },       { 0xF7, 1, 1, 1, 1, "RLC A" },      { 0x77, 1, 1, 1, 1, "RR A" },
    { 0x67, 1, 1, 1, 1, "RRC A" },
    { 0x09, 2, 1, 1, 2, "IN A,Pp" },    { 0x39, 2, 1, 1, 2, "OUTL Pp,A" },  { 0x99, 2, 1, 2, 2, "ANL Pp,#data" },
    { 0x89, 2, 1, 2, 2, "ORL Pp,#data" }, { 0x08, 1, 1, 1, 2, "INS A,BUS" }, { 0x02, 1, 1, 1, 2, "OUTL BUS,A" },
    { 0x98, 1, 1, 2, 2, "ANL BUS,#data" }, { 0x88, 1, 1, 2, 2, "ORL BUS,#data" },
    { 0x0C, 4, 1, 1, 2, "MOVD A,Pp" },  { 0x3C, 4, 1, 1, 2, "MOVD Pp,A" },  { 0x9C, 4, 1, 1, 2, "ANLD Pp,A" },
    { 0x8C, 4, 1, 1, 2, "ORLD Pp,A" },
    { 0x18, 8, 1, 1, 1, "INC Rr" },     { 0x10, 2, 1, 1, 1, "INC @Rr" },    { 0xC8, 8, 1, 1, 1, "DEC Rr" },
    { 0x04, 8, 0x20, 2, 2, "JMP addr" }, { 0xB3, 1, 1, 1, 2, "JMPP @A" },   { 0xE8, 8, 1, 2, 2, "DJNZ Rr,addr" },
    { 0xF6, 1, 1, 2, 2, "JC" },  { 0xE6, 1, 1, 2, 2, "JNC" }, { 0xC6, 1, 1, 2, 2, "JZ" },   { 0x96, 1, 1, 2, 2, "JNZ" },
    { 0x36, 1, 1, 2, 2, "JT0" }, { 0x26, 1, 1, 2, 2, "JNT0" }, { 0x56, 1, 1, 2, 2, "JT1" }, { 0x46, 1, 1, 2, 2, "JNT1" },
    { 0xB6, 1, 1, 2, 2, "JF0" }, { 0x76, 1, 1, 2, 2, "JF1" }, { 0x16, 1, 1, 2, 2, "JTF" },  { 0x86, 1, 1, 2, 2, "JNI" },
    { 0x12, 8, 0x20, 2, 2, "JBb" },
    { 0x14, 8, 0x20, 2, 2, "CALL addr" }, { 0x83, 1, 1, 1, 2, "RET" },  { 0x93, 1, 1, 1, 2, "RETR" },
    { 0x97, 1, 1, 1, 1, "CLR C" },  { 0xA7, 1, 1, 1, 1, "CPL C" },  { 0x85, 1, 1, 1, 1, "CLR F0" },
    { 0x95, 1, 1, 1, 1, "CPL F0" }, { 0xA5, 1, 1, 1, 1, "CLR F1" }, { 0xB5, 1, 1, 1, 1, "CPL F1" },
    { 0xF8, 8, 1, 1, 1, "MOV A,Rr" },   { 0xF0, 2, 1, 1, 1, "MOV A,@Rr" },  { 0x23, 1, 1, 2, 2, "MOV A,#data" },
    { 0xA8, 8, 1, 1, 1, "MOV Rr,A" },   { 0xA0, 2, 1, 1, 1, "MOV @Rr,A" },  { 0xB8, 8, 1, 2, 2, "MOV Rr,#data" },
    { 0xB0, 2, 1, 2, 2, "MOV @Rr,#data" }, { 0xC7, 1, 1, 1, 1, "MOV A,PSW" }, { 0xD7, 1, 1, 1, 1, "MOV PSW,A" },
    { 0x28, 8, 1, 1, 1, "XCH A,Rr" },   { 0x20, 2, 1, 1, 1, "XCH A,@Rr" },  { 0x30, 2, 1, 1, 1, "XCHD A,@Rr" },
    { 0x80, 2, 1, 1, 2, "MOVX A,@Rr" }, { 0x90, 2, 1, 1, 2, "MOVX @Rr,A" }, { 0xA3, 1, 1, 1, 2, "MOVP A,@A" },
    { 0xE3, 1, 1, 1, 2, "MOVP3 A,@A" },
    { 0x42, 1, 1, 1, 1, "MOV A,T" },  { 0x62, 1, 1, 1, 1, "MOV T,A" },  { 0x55, 1, 1, 1, 1, "STRT T" },
    { 0x45, 1, 1, 1, 1, "STRT CNT" }, { 0x65, 1, 1, 1, 1, "STOP TCNT" }, { 0x25, 1, 1, 1, 1, "EN TCNTI" },
    { 0x35, 1, 1, 1, 1, "DIS TCNTI" },
    { 0x05, 1, 1, 1, 1, "EN I" },     { 0x15, 1, 1, 1, 1, "DIS I" },    { 0xC5, 1, 1, 1, 1, "SEL RB0" },
    { 0xD5, 1, 1, 1, 1, "SEL RB1" },  { 0xE5, 1, 1, 1, 1, "SEL MB0" },  { 0xF5, 1, 1, 1, 1, "SEL MB1" },
    { 0x75, 1, 1, 1, 1, "ENT0 CLK" }, { 0x00, 1, 1, 1, 1, "NOP" },
};

static void encodings(void) {
    bool listed[256] = { false };
    int nlisted = 0;
    for (size_t i = 0; i < sizeof MANUAL / sizeof MANUAL[0]; i++) {
        for (int k = 0; k < MANUAL[i].n; k++) {
            uint8_t op = (uint8_t)(MANUAL[i].op + k * MANUAL[i].step);
            CHECK(!listed[op]);
            listed[op] = true;
            nlisted++;
            if (mcs48_op_bytes(op) != MANUAL[i].bytes || mcs48_op_cycles(op) != MANUAL[i].cycles)
                printf("  %02X %s: %d bytes %d cycles, the manual says %d, %d\n", op, MANUAL[i].name,
                       mcs48_op_bytes(op), mcs48_op_cycles(op), MANUAL[i].bytes, MANUAL[i].cycles);
            CHECKV(mcs48_op_bytes(op), MANUAL[i].bytes);
            CHECKV(mcs48_op_cycles(op), MANUAL[i].cycles);
            CHECK(mcs48_op_defined(op));
        }
    }
    CHECKV(nlisted, 230);                       /* 256 less the 26 the manuals do not list */
    for (int op = 0; op < 256; op++) if (!listed[op]) CHECK(!mcs48_op_defined((uint8_t)op));

    /* each op code run: its cycles, and how far the PC moves for those that do not jump */
    for (size_t i = 0; i < sizeof MANUAL / sizeof MANUAL[0]; i++) {
        for (int k = 0; k < MANUAL[i].n; k++) {
            uint8_t op = (uint8_t)(MANUAL[i].op + k * MANUAL[i].step);
            uint8_t code[4] = { op, 0x02, 0x00, 0x00 };
            boot(code, sizeof code);
            m.a = 0;                                  /* JMPP @A reads 0 (the op code itself) */
            int c = insn();
            if (c != MANUAL[i].cycles) printf("  %02X %s ran %d cycles, the manual says %d\n", op, MANUAL[i].name, c, MANUAL[i].cycles);
            CHECKV(c, MANUAL[i].cycles);
            bool jumps = (op & 0x1F) == 0x04 || (op & 0x1F) == 0x14 || op == 0x83 || op == 0x93 || op == 0xB3 ||
                         (op & 0x0F) == 0x06 || (op & 0x1F) == 0x12 || (op & 0xF8) == 0xE8;
            if (!jumps) CHECKV(m.pc, MANUAL[i].bytes);
        }
    }
    /* the undefined op codes: one cycle each, nothing changed but the PC */
    static const uint8_t undef[] = { 0x01, 0x06, 0x0B, 0x22, 0x33, 0x38, 0x3B, 0x63, 0x66, 0x73, 0x82, 0x87, 0x8B,
                                     0x9B, 0xA2, 0xA6, 0xB7, 0xC0, 0xC1, 0xC2, 0xC3, 0xD6, 0xE0, 0xE1, 0xE2, 0xF3 };
    CHECKV(sizeof undef, 26);
    for (size_t i = 0; i < sizeof undef; i++) {
        boot(&undef[i], 1);
        m.a = 0x5A;
        CHECKV(insn(), 1);
        CHECKV(m.pc, 1);
        CHECKV(m.a, 0x5A);
        CHECKV(m.undefined, 1);
    }
}

/* Results and flags. Before: A, PSW (CY AC F0; bank 0, SP 0), the instruction's Rr (fam 8) or
 * @R0/@R1 = RAM $20/$21 (fam 2) holding `mem`. After: A, PSW's top four bits, and Rr / the RAM. */
typedef struct {
    const char *name;
    uint8_t op, d, fam;
    uint8_t a, psw, v;
    uint8_t ea, epsw, ev;
} alu_t;

static const alu_t ALU[] = {
    /* UM 4-9: "Carry is affected"; AC from bit 3 (UM 2-6) */
    { "ADD A,Rr",   0x68, 0, 8, 0x3A, 0x00, 0x5C, 0x96, MCS48_AC, 0x5C },
    { "ADD A,Rr c", 0x68, 0, 8, 0xF0, 0x00, 0x20, 0x10, MCS48_CY, 0x20 },
    { "ADD A,@Rr",  0x60, 0, 2, 0x0F, MCS48_CY, 0x01, 0x10, MCS48_AC, 0x01 },
    { "ADD A,#",    0x03, 0x80, 1, 0x80, MCS48_AC, 0, 0x00, MCS48_CY, 0 },
    /* UM 4-9, 4-10: ADDC adds the carry into bit 0 first */
    { "ADDC A,Rr",  0x78, 0, 8, 0x0F, MCS48_CY, 0x00, 0x10, MCS48_AC, 0x00 },
    { "ADDC A,@Rr", 0x70, 0, 2, 0xFF, MCS48_CY, 0x00, 0x00, MCS48_CY | MCS48_AC, 0x00 },
    { "ADDC A,#",   0x13, 0x01, 1, 0x01, 0x00, 0, 0x02, 0x00, 0 },
    /* logic: flags left alone */
    { "ANL A,Rr",   0x58, 0, 8, 0xF3, MCS48_CY | MCS48_F0, 0x3C, 0x30, MCS48_CY | MCS48_F0, 0x3C },
    { "ANL A,@Rr",  0x50, 0, 2, 0xAA, MCS48_AC, 0x0F, 0x0A, MCS48_AC, 0x0F },
    { "ANL A,#",    0x53, 0xAF, 1, 0xFF, 0, 0, 0xAF, 0, 0 },
    { "ORL A,Rr",   0x48, 0, 8, 0xF0, MCS48_CY, 0x0F, 0xFF, MCS48_CY, 0x0F },
    { "ORL A,@Rr",  0x40, 0, 2, 0x01, 0, 0x80, 0x81, 0, 0x80 },
    { "ORL A,#",    0x43, 0x58, 1, 0x20, 0, 0, 0x78, 0, 0 },
    { "XRL A,Rr",   0xD8, 0, 8, 0xFF, MCS48_CY, 0x0F, 0xF0, MCS48_CY, 0x0F },
    { "XRL A,@Rr",  0xD0, 0, 2, 0x55, 0, 0xFF, 0xAA, 0, 0xFF },
    { "XRL A,#",    0xD3, 0x0A, 1, 0x0F, 0, 0, 0x05, 0, 0 },
    /* accumulator */
    { "INC A",      0x17, 0, 1, 0xFF, 0, 0, 0x00, 0, 0 },          /* no carry */
    { "DEC A",      0x07, 0, 1, 0x00, 0, 0, 0xFF, 0, 0 },
    { "CLR A",      0x27, 0, 1, 0x5A, MCS48_CY, 0, 0x00, MCS48_CY, 0 },
    { "CPL A",      0x37, 0, 1, 0x6A, 0, 0, 0x95, 0, 0 },           /* UM 4-13 example */
    { "DA A",       0x57, 0, 1, 0x9B, 0, 0, 0x01, MCS48_CY, 0 },    /* UM 4-14 example */
    { "SWAP A",     0x47, 0, 1, 0x12, 0, 0, 0x21, 0, 0 },
    { "RL A",       0xE7, 0, 1, 0xB1, 0, 0, 0x63, 0, 0 },           /* UM 4-30 example */
    { "RLC A",      0xF7, 0, 1, 0xB1, 0, 0, 0x62, MCS48_CY, 0 },
    { "RLC A c",    0xF7, 0, 1, 0x40, MCS48_CY, 0, 0x81, 0, 0 },
    { "RR A",       0x77, 0, 1, 0xB1, 0, 0, 0xD8, 0, 0 },           /* UM 4-31 example */
    { "RRC A",      0x67, 0, 1, 0xB1, 0, 0, 0x58, MCS48_CY, 0 },    /* UM 4-31 example */
    { "RRC A c",    0x67, 0, 1, 0x02, MCS48_CY, 0, 0x81, 0, 0 },
    /* registers and data memory */
    { "INC Rr",     0x18, 0, 8, 0x00, 0, 0xFF, 0x00, 0, 0x00 },
    { "INC @Rr",    0x10, 0, 2, 0x00, 0, 0x41, 0x00, 0, 0x42 },
    { "DEC Rr",     0xC8, 0, 8, 0x00, MCS48_CY, 0x00, 0x00, MCS48_CY, 0xFF },
    { "MOV A,Rr",   0xF8, 0, 8, 0x00, 0, 0x99, 0x99, 0, 0x99 },
    { "MOV A,@Rr",  0xF0, 0, 2, 0x00, 0, 0x77, 0x77, 0, 0x77 },
    { "MOV A,#",    0x23, 0xA3, 1, 0x00, 0, 0, 0xA3, 0, 0 },
    { "MOV Rr,A",   0xA8, 0, 8, 0x3C, 0, 0x00, 0x3C, 0, 0x3C },
    { "MOV @Rr,A",  0xA0, 0, 2, 0x3C, 0, 0x00, 0x3C, 0, 0x3C },
    { "MOV Rr,#",   0xB8, 0xAD, 8, 0x00, 0, 0x00, 0x00, 0, 0xAD },
    { "MOV @Rr,#",  0xB0, 0xAC, 2, 0x00, 0, 0x00, 0x00, 0, 0xAC },
    { "XCH A,Rr",   0x28, 0, 8, 0x12, 0, 0x34, 0x34, 0, 0x12 },
    { "XCH A,@Rr",  0x20, 0, 2, 0x12, 0, 0x34, 0x34, 0, 0x12 },
    { "XCHD A,@Rr", 0x30, 0, 2, 0x12, 0, 0x34, 0x14, 0, 0x32 },
    /* flags and PSW */
    { "CLR C",      0x97, 0, 1, 0x00, MCS48_CY | MCS48_AC, 0, 0x00, MCS48_AC, 0 },
    { "CPL C",      0xA7, 0, 1, 0x00, 0, 0, 0x00, MCS48_CY, 0 },
    { "CLR F0",     0x85, 0, 1, 0x00, MCS48_F0 | MCS48_CY, 0, 0x00, MCS48_CY, 0 },
    { "CPL F0",     0x95, 0, 1, 0x00, 0, 0, 0x00, MCS48_F0, 0 },
    { "MOV A,PSW",  0xC7, 0, 1, 0x00, MCS48_CY | MCS48_AC, 0, 0xC8, MCS48_CY | MCS48_AC, 0 },   /* bit 3 reads 1 */
    { "MOV PSW,A",  0xD7, 0, 1, 0xE0, 0, 0, 0xE0, 0xE0, 0 },
};

static void alu(void) {
    for (size_t i = 0; i < sizeof ALU / sizeof ALU[0]; i++) {
        const alu_t *t = &ALU[i];
        for (int k = 0; k < t->fam; k++) {
            if (t->fam == 1 && k) break;
            uint8_t op = (uint8_t)(t->op + (t->fam > 1 ? k : 0));
            uint8_t code[3] = { op, t->d, 0x00 };
            boot(code, 3);
            m.a = t->a;
            m.psw = t->psw;
            uint8_t *v = t->fam == 8 ? &m.ram[k] : &m.ram[0x20 + k];
            if (t->fam == 2) m.ram[k] = (uint8_t)(0x20 + k);
            if (t->fam != 1) *v = t->v;
            int c = insn();
            char what[48];
            snprintf(what, sizeof what, "%s (%02X)", t->name, op);
            if (m.a != t->ea || (m.psw & 0xF0) != t->epsw || (t->fam != 1 && *v != t->ev))
                printf("  %s: A=%02X PSW=%02X v=%02X\n", what, m.a, m.psw, *v);
            CHECKV(m.a, t->ea);
            CHECKV(m.psw & 0xF0, t->epsw);
            if (t->fam != 1) CHECKV(*v, t->ev);
            CHECKV(c, mcs48_op_cycles(op));
            CHECKV(m.pc, mcs48_op_bytes(op));
        }
    }
    /* F1 is not in the PSW (UM 2-6): CLR F1, CPL F1, JF1 */
    static const uint8_t f1[] = { 0xB5, 0x76, 0x06, 0x00, 0x00, 0x00, 0xA5, 0x76, 0x0C };
    boot(f1, sizeof f1);
    insn(); CHECK(m.f1); CHECKV(m.psw & 0xF0, 0);
    insn(); CHECKV(m.pc, 0x06);
    insn(); CHECK(!m.f1);
    insn(); CHECKV(m.pc, 0x09);
}

/* DA A after the binary sum of two BCD numbers (UM 4-14) */
static void decimal_adjust(void) {
    static const struct { uint8_t x, y, sum; bool c; } t[] = {
        { 0x19, 0x28, 0x47, false }, { 0x38, 0x49, 0x87, false }, { 0x99, 0x01, 0x00, true },
        { 0x55, 0x45, 0x00, true },  { 0x99, 0x99, 0x98, true },  { 0x50, 0x50, 0x00, true },
        { 0x09, 0x09, 0x18, false }, { 0x45, 0x54, 0x99, false }, { 0x00, 0x00, 0x00, false },
        { 0x81, 0x19, 0x00, true },  { 0x66, 0x77, 0x43, true },
    };
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) {
        uint8_t code[] = { 0x23, t[i].x, 0x03, t[i].y, 0x57 };      /* MOV A,#x; ADD A,#y; DA A */
        boot(code, sizeof code);
        insn(); insn(); insn();
        if (m.a != t[i].sum) printf("  DA A: %02X + %02X gave %02X\n", t[i].x, t[i].y, m.a);
        CHECKV(m.a, t[i].sum);
        CHECKV((m.psw & MCS48_CY) != 0, t[i].c);
    }
    /* ADDC with BCD: 0x58 + 0x46 + carry 1 = 105 -> 05, carry */
    static const uint8_t p[] = { 0xA7, 0x23, 0x58, 0x13, 0x46, 0x57 };
    boot(p, sizeof p);
    insn(); insn(); insn(); insn();
    CHECKV(m.a, 0x05);
    CHECK(m.psw & MCS48_CY);
}

/* ------------------------------------------------------------------ program flow */

static void jumps(void) {
    /* JMP: PC0-10 from the instruction, PC11 from DBF (UM 4-19) */
    static const uint8_t j[] = { 0xA4, 0x56 };                     /* JMP 556 */
    boot(j, sizeof j);
    CHECKV(insn(), 2); CHECKV(m.pc, 0x556);
    /* every condition, taken and not (UM 4-18 to 4-22): JC/JNC/JZ/JNZ/JF0/JB3 */
    static const struct { uint8_t op; uint8_t a, psw; bool f1, t0, t1, intl, tf; bool taken; } c[] = {
        { 0xF6, 0, MCS48_CY, 0, 1, 1, 0, 0, true },  { 0xF6, 0, 0, 0, 1, 1, 0, 0, false },
        { 0xE6, 0, 0, 0, 1, 1, 0, 0, true },         { 0xE6, 0, MCS48_CY, 0, 1, 1, 0, 0, false },
        { 0xC6, 0, 0, 0, 1, 1, 0, 0, true },         { 0xC6, 1, 0, 0, 1, 1, 0, 0, false },
        { 0x96, 1, 0, 0, 1, 1, 0, 0, true },         { 0x96, 0, 0, 0, 1, 1, 0, 0, false },
        { 0x36, 0, 0, 0, 1, 1, 0, 0, true },         { 0x36, 0, 0, 0, 0, 1, 0, 0, false },
        { 0x26, 0, 0, 0, 0, 1, 0, 0, true },         { 0x26, 0, 0, 0, 1, 1, 0, 0, false },
        { 0x56, 0, 0, 0, 1, 1, 0, 0, true },         { 0x56, 0, 0, 0, 1, 0, 0, 0, false },
        { 0x46, 0, 0, 0, 1, 0, 0, 0, true },         { 0x46, 0, 0, 0, 1, 1, 0, 0, false },
        { 0xB6, 0, MCS48_F0, 0, 1, 1, 0, 0, true },  { 0xB6, 0, 0, 0, 1, 1, 0, 0, false },
        { 0x76, 0, 0, 1, 1, 1, 0, 0, true },         { 0x76, 0, 0, 0, 1, 1, 0, 0, false },
        { 0x86, 0, 0, 0, 1, 1, 1, 0, true },         { 0x86, 0, 0, 0, 1, 1, 0, 0, false },
        { 0x16, 0, 0, 0, 1, 1, 0, 1, true },         { 0x16, 0, 0, 0, 1, 1, 0, 0, false },
        { 0x72, 0x08, 0, 0, 1, 1, 0, 0, true },      { 0x72, 0xF7, 0, 0, 1, 1, 0, 0, false },
        { 0xF2, 0x80, 0, 0, 1, 1, 0, 0, true },      { 0x12, 0xFE, 0, 0, 1, 1, 0, 0, false },
    };
    for (size_t i = 0; i < sizeof c / sizeof c[0]; i++) {
        uint8_t code[] = { c[i].op, 0x40 };
        boot(code, sizeof code);
        m.a = c[i].a; m.psw = c[i].psw; m.f1 = c[i].f1; m.tf = c[i].tf;
        m.in_t0 = c[i].t0; m.in_t1 = c[i].t1; m.in_int_low = c[i].intl;
        CHECKV(insn(), 2);
        if (m.pc != (c[i].taken ? 0x40 : 0x02)) printf("  Jcc %02X: PC %03X\n", c[i].op, m.pc);
        CHECKV(m.pc, c[i].taken ? 0x40 : 0x02);
        if (c[i].op == 0x16) CHECK(!m.tf);                          /* JTF clears TF */
    }
    /* DJNZ and the conditional jumps stay in the page of their second byte (UM 4-16 note):
     * at $0FE the second byte is at $0FF (page 0); at $0FF it is at $100 (page 1). */
    static const uint8_t d0[] = { 0xB8, 0x02, 0x04, 0xFE };        /* MOV R0,#2; JMP 0FE */
    boot(d0, sizeof d0);
    rom[0x0FE] = 0xE8; rom[0x0FF] = 0x10;                             /* DJNZ R0,10 */
    rom[0x0FD] = 0x00;
    mcs48_load_rom(&m, rom, 4096);
    insn(); insn();
    CHECKV(m.pc, 0x0FE);
    insn(); CHECKV(m.pc, 0x010); CHECKV(m.ram[0], 1);
    static const uint8_t d1[] = { 0xB8, 0x02, 0x04, 0xFF };        /* MOV R0,#2; JMP 0FF */
    boot(d1, sizeof d1);
    rom[0x0FF] = 0xE8; rom[0x100] = 0x10;
    mcs48_load_rom(&m, rom, 4096);
    insn(); insn();
    insn(); CHECKV(m.pc, 0x110);
    boot(d1, sizeof d1);                                              /* R0 = 1: falls through */
    rom[0x0FF] = 0xE8; rom[0x100] = 0x10;
    mcs48_load_rom(&m, rom, 4096);
    insn(); m.ram[0] = 1; insn(); insn();
    CHECKV(m.pc, 0x101); CHECKV(m.ram[0], 0);
    /* JMPP @A: the byte at (page | A) replaces PC0-7 (UM 4-19) */
    static const uint8_t jp[] = { 0x23, 0x10, 0xB3 };
    boot(jp, sizeof jp);
    rom[0x10] = 0x77;
    mcs48_load_rom(&m, rom, 4096);
    insn(); CHECKV(insn(), 2); CHECKV(m.pc, 0x077);
    /* MOVP A,@A: from the current page, at $xFF from the next (UM 4-25); MOVP3 from page 3 */
    static const uint8_t mp[] = { 0x23, 0x80, 0x24, 0xFF };          /* MOV A,#80; JMP 1FF */
    boot(mp, sizeof mp);
    rom[0x1FF] = 0xA3; rom[0x180] = 0x11; rom[0x280] = 0x22;
    rom[0x200] = 0x23; rom[0x201] = 0x05; rom[0x202] = 0xE3; rom[0x305] = 0x33;
    mcs48_load_rom(&m, rom, 4096);
    insn(); insn();
    CHECKV(insn(), 2); CHECKV(m.a, 0x22); CHECKV(m.pc, 0x200);       /* restored, not moved */
    insn(); CHECKV(insn(), 2); CHECKV(m.a, 0x33); CHECKV(m.pc, 0x203);
}

static void stack(void) {
    /* CALL saves PC and PSW4-7 at RAM 8 + 2 * SP (UM 2-5, 2-6, 4-12); RET restores the PC only,
     * RETR the PSW's top four bits too (UM 4-29, 4-30). */
    static const uint8_t p[] = { 0xD5, 0xA7, 0x34, 0x20, 0x00, 0x00, 0x00 };
    boot(p, sizeof p);
    rom[0x120] = 0xC5; rom[0x121] = 0x97; rom[0x122] = 0x93;          /* SEL RB0; CLR C; RETR */
    mcs48_load_rom(&m, rom, 4096);
    insn(); insn();
    CHECKV(insn(), 2);                                                /* CALL 120 */
    CHECKV(m.pc, 0x120);
    CHECKV(mcs48_psw(&m) & 7, 1);
    CHECKV(m.ram[8], 0x04);                                           /* PC0-7 */
    CHECKV(m.ram[9], MCS48_CY | MCS48_BS | 0x0);                      /* PSW4-7 | PC8-11 */
    insn(); insn();
    CHECKV(m.psw & (MCS48_CY | MCS48_BS), 0);
    CHECKV(insn(), 2);                                                /* RETR */
    CHECKV(m.pc, 0x004);
    CHECKV(m.psw & (MCS48_CY | MCS48_BS), MCS48_CY | MCS48_BS);
    CHECKV(mcs48_psw(&m) & 7, 0);
    /* RET leaves PSW alone */
    static const uint8_t q[] = { 0x97, 0x34, 0x20, 0x00 };
    boot(q, sizeof q);
    rom[0x120] = 0xA7; rom[0x121] = 0x83;                             /* CPL C; RET */
    mcs48_load_rom(&m, rom, 4096);
    insn(); insn(); insn(); insn();
    CHECKV(m.pc, 0x003); CHECK(m.psw & MCS48_CY);
    /* eight levels in RAM 8-23; the ninth wraps over the first (UM 2-5) */
    static const uint8_t r[] = { 0x14, 0x02, 0x14, 0x04, 0x14, 0x06, 0x14, 0x08, 0x14, 0x0A,
                                 0x14, 0x0C, 0x14, 0x0E, 0x14, 0x10, 0x14, 0x12, 0x00 };
    boot(r, sizeof r);
    for (int i = 0; i < 9; i++) insn();
    CHECKV(m.pc, 0x012);
    CHECKV(mcs48_psw(&m) & 7, 1);
    CHECKV(m.ram[8], 0x12); CHECKV(m.ram[22], 0x10);
    /* MOV PSW,A moves the stack pointer (UM 4-23 example) */
    static const uint8_t s[] = { 0xC7, 0x17, 0xD7 };
    boot(s, sizeof s);
    insn(); insn(); insn();
    CHECKV(mcs48_psw(&m) & 7, 1);
}

static void banks(void) {
    /* register bank 1 is RAM 24-31 (UM 2-3, 4-32) */
    static const uint8_t r[] = { 0xB8, 0x11, 0xD5, 0xB8, 0x22, 0xBF, 0x33, 0xF8, 0xC5, 0xF8 };
    boot(r, sizeof r);
    insn(); insn(); insn(); insn(); insn();
    CHECKV(m.ram[0], 0x11); CHECKV(m.ram[24], 0x22); CHECKV(m.ram[31], 0x33);
    CHECKV(m.a, 0x22);
    insn(); insn(); CHECKV(m.a, 0x11);
    /* program memory banks on the 8050's 4K (UM 3-2, 4-32): SEL MB1 does nothing until a JMP;
     * then PC11 is 1; incrementing does not cross 2K; CALL into bank 1 and RET back */
    static const uint8_t b[] = { 0xF5, 0x00, 0x04, 0x10 };           /* SEL MB1; NOP; JMP 010 */
    boot(b, sizeof b);
    rom[0x810] = 0x23; rom[0x811] = 0x81;                              /* MOV A,#81 */
    rom[0x812] = 0xE5; rom[0x813] = 0xF4; rom[0x814] = 0xFE;           /* SEL MB0; CALL 7FE */
    rom[0x7FE] = 0x00; rom[0x7FF] = 0x00; rom[0x000] = 0xF5;
    rom[0x815] = 0x00;
    mcs48_load_rom(&m, rom, 4096);
    insn();
    CHECK(m.dbf); CHECKV(m.pc, 0x001);
    insn(); CHECKV(m.pc, 0x002);                                       /* still bank 0 */
    insn(); CHECKV(m.pc, 0x810);
    insn(); CHECKV(m.a, 0x81);
    insn(); insn(); CHECKV(m.pc, 0x7FE);                               /* SEL MB0 then CALL: bank 0 */
    CHECKV(m.ram[8], 0x15); CHECKV(m.ram[9] & 0x0F, 0x8);
    insn(); insn();
    CHECKV(m.pc, 0x000);                                               /* 7FF + 1 wraps to 000 */
    /* the 8049 reads bank 1 from outside (its ROM is 2K, UM 3-1) */
    static const uint8_t e[] = { 0xF5, 0x04, 0x00 };
    boot_part(MCS48_8049, e, sizeof e, false);
    xmem[0x800] = 0x23; xmem[0x801] = 0x5A;
    insn(); tracing = true; ntr = 0; insn(); insn(); tracing = false;
    CHECKV(m.a, 0x5A);
    int psen = 0;
    for (int i = 1; i < ntr; i++) if (!tr[i].psen && tr[i - 1].psen) psen++;
    CHECKV(psen, 3);                                  /* $800, $801 and $802, from outside */
}

/* ------------------------------------------------------------------ timer and counter */

static void timer(void) {
    /* STRT T: one count every 32 machine cycles (UM 4-34, HB 12-9) */
    static const uint8_t t[] = { 0x23, 0xFE, 0x62, 0x55, 0x04, 0x04, 0x00 };  /* MOV A,#FE; MOV T,A; STRT T; JMP 4 */
    boot(t, sizeof t);
    insn(); insn(); insn();
    uint64_t c0 = m.cycles;
    while (m.t == 0xFE && m.cycles - c0 < 1000) cycle();
    CHECKV(m.cycles - c0, 32);
    while (m.t == 0xFF && m.cycles - c0 < 1000) cycle();
    CHECKV(m.cycles - c0, 64);
    CHECKV(m.t, 0x00);
    CHECK(m.tf);                                                       /* overflow sets TF */
    CHECK(!m.tirq);                                                    /* disabled: no request */
    /* STOP TCNT stops it; the count stays; reset stops it and does not clear it (UM 2-8) */
    static const uint8_t s[] = { 0x55, 0x65, 0x00, 0x04, 0x03 };
    boot(s, sizeof s);
    m.t = 0x40;
    for (int i = 0; i < 200; i++) cycle();
    CHECKV(m.t, 0x40);
    /* the timer interrupt: T = FF, EN TCNTI, STRT T; the CALL to 7 comes after the overflow */
    static const uint8_t ti[] = { 0x23, 0xFF, 0x62, 0x25, 0x55, 0x04, 0x05 };
    boot(ti, sizeof ti);
    rom[7] = 0x93;
    mcs48_load_rom(&m, rom, 4096);
    insn(); insn(); insn(); insn();
    c0 = m.cycles;
    run_to(7);
    /* 32 cycles to the overflow (in S4 of the 32nd), then the CALL's two cycles; the overflow
     * comes in the last cycle of a JMP, which ends before the CALL */
    CHECKV(m.cycles - c0, 34);
    CHECK(m.in_progress); CHECK(!m.tirq); CHECK(m.tf);
    CHECKV(m.ram[8], 0x05);
    /* DIS TCNTI clears a pending request (UM 4-15): the timer overflows while an external
     * interrupt is in progress; the routine disables it before RETR; no CALL to 7 follows */
    static const uint8_t td[] = { 0x04, 0x10, 0x00, 0x04, 0x30, 0x00, 0x00, 0x04, 0x40 };
    boot(td, sizeof td);
    static const uint8_t main_[] = { 0x23, 0xFF, 0x62, 0x25, 0x55, 0x05, 0x04, 0x16 };
    static const uint8_t isr[] = { 0xBA, 0x14, 0xEA, 0x32, 0x35, 0x93 };
    memcpy(&rom[0x10], main_, sizeof main_);
    memcpy(&rom[0x30], isr, sizeof isr);
    mcs48_load_rom(&m, rom, 4096);
    m.in_int_low = true;
    run_to(0x30);
    m.in_int_low = false;
    run_to(0x34);
    CHECK(m.tirq); CHECK(m.tf); CHECK(m.in_progress);
    run_to(0x16);
    CHECK(!m.tirq); CHECK(!m.in_progress);
    for (int i = 0; i < 50; i++) { cycle(); CHECK(m.pc >= 0x16 && m.pc <= 0x18); }
}

static void counter(void) {
    /* STRT CNT: each high-to-low transition of T1 counts (UM 4-34); T1 is sampled in S4
     * (HB 12-9); it must stay low and high for a cycle each */
    static const uint8_t p[] = { 0x27, 0x62, 0x45, 0x04, 0x03 };
    boot(p, sizeof p);
    insn(); insn(); insn();
    for (int i = 0; i < 10; i++) {
        m.in_t1 = false; cycle(); cycle();
        m.in_t1 = true; cycle(); cycle();
    }
    CHECKV(m.t, 10);
    /* a pulse that is over before S4 is not seen */
    m.in_t1 = false; state(); m.in_t1 = true;
    for (int i = 0; i < 10; i++) cycle();
    CHECKV(m.t, 10);
    /* the counter interrupt: FF and one edge (UM 4-34 example) */
    static const uint8_t q[] = { 0x25, 0x23, 0xFF, 0x62, 0x45, 0x04, 0x05 };
    boot(q, sizeof q);
    for (int i = 0; i < 4; i++) insn();
    m.in_t1 = false;
    run_to(7);
    CHECK(m.tf);
    CHECKV(m.t, 0);
}

/* ------------------------------------------------------------------ interrupts */

static void interrupts(void) {
    /* EN I with /INT low: the CALL to 3 follows the next instruction boundary; PC and PSW saved,
     * further interrupts locked out until RETR (UM 2-7, 2-8, 4-30) */
    static const uint8_t p[] = { 0x05, 0x00, 0x00, 0x00, 0x00 };
    boot(p, sizeof p);
    rom[3] = 0x04; rom[4] = 0x40;                                      /* JMP 40 */
    rom[0x40] = 0x00; rom[0x41] = 0x93;                                /* NOP; RETR */
    mcs48_load_rom(&m, rom, 4096);
    m.in_int_low = true;
    uint64_t c0 = m.cycles;
    insn();                                                            /* EN I */
    CHECKV(m.pc, 3);                                                   /* the CALL went first */
    CHECKV(m.cycles - c0, 3);                                          /* EN I, then 2 for the CALL */
    CHECKV(m.ram[8], 0x01);
    CHECK(m.in_progress);
    run_to(0x41);                                                      /* locked out meanwhile */
    CHECKV(mcs48_psw(&m) & 7, 1);
    m.in_int_low = false;
    insn();                                                            /* RETR */
    CHECKV(m.pc, 0x001); CHECK(!m.in_progress);
    /* a request still there at RETR enters again at once (UM 2-8) */
    boot(p, sizeof p);
    rom[3] = 0x04; rom[4] = 0x40; rom[0x40] = 0x00; rom[0x41] = 0x93;
    mcs48_load_rom(&m, rom, 4096);
    m.in_int_low = true;
    run_to(0x41);
    c0 = m.cycles;
    run_to(3);
    CHECKV(m.cycles - c0, 4);                                          /* RETR's 2, the CALL's 2 */
    /* /INT is sampled only in the second cycle of a two-cycle instruction (HB 12-7) */
    static const uint8_t q[] = { 0x05, 0x23, 0x00, 0x23, 0x00, 0x04, 0x05 };
    boot(q, sizeof q);
    mcs48_load_rom(&m, rom, 4096);
    insn();                                                            /* EN I */
    m.in_int_low = true; cycle(); m.in_int_low = false;               /* low in cycle 1 only */
    insn(); insn();
    CHECKV(m.pc, 5);                                                   /* not taken */
    CHECK(!m.in_progress); CHECKV(mcs48_psw(&m) & 7, 0);
    /* external before timer when both are there; the timer's stays pending (UM 2-8) */
    static const uint8_t r[] = { 0x05, 0x25, 0x00, 0x00, 0x00 };
    boot(r, sizeof r);
    rom[3] = 0x93; rom[7] = 0x93;
    mcs48_load_rom(&m, rom, 4096);
    insn(); insn();
    m.tirq = true; m.in_int_low = true;
    insn();
    CHECKV(m.pc, 3);
    m.in_int_low = false;
    insn();                                                            /* RETR */
    CHECKV(m.pc, 7);                                                   /* then the timer's */
    /* in an interrupt routine JMP and CALL keep PC11 at 0 whatever DBF says (UM 3-2) */
    static const uint8_t s[] = { 0xF5, 0x05, 0x00 };
    boot(s, sizeof s);
    rom[3] = 0x04; rom[4] = 0x50; rom[0x50] = 0x00;
    mcs48_load_rom(&m, rom, 4096);
    insn();
    m.in_int_low = true;
    insn(); insn();
    CHECKV(m.pc, 0x050);
    CHECK(m.dbf);
    /* JNI reads the pin with the interrupt disabled (UM 4-20) */
    static const uint8_t j[] = { 0x86, 0x30 };
    boot(j, sizeof j);
    m.in_int_low = true;
    insn();
    CHECKV(m.pc, 0x30);
}

/* ------------------------------------------------------------------ ports, BUS, expander */

static uint8_t p1_level, p1_strong;
static void pins_now(int h, mcs48_pins_t *o) { mcs48_pins(&m, h, o); }

static void ports(void) {
    /* reset: ports all ones, weakly held (UM 2-12) */
    static const uint8_t p[] = { 0x23, 0x5A, 0x39, 0x00, 0x99, 0x0F, 0x89, 0x80, 0x09, 0x00 };
    boot(p, sizeof p);
    mcs48_pins_t o;
    pins_now(0, &o);
    CHECKV(o.p1, 0xFF); CHECKV(o.p1_strong, 0x00); CHECKV(o.p2, 0xFF); CHECKV(o.p2_strong, 0x00);
    insn();
    /* OUTL P1,A: written at the end of S5 of cycle 1 (UM 2-11), 4.5t after ALE falls (tPV);
     * the 1s get the strong pull-up for one state (UM 2-5) */
    tracing = true; ntr = 0;
    for (int s = 0; s < 5; s++) state();
    tracing = false;
    int af = -1, pv = -1;
    for (int i = 1; i < ntr; i++) if (!tr[i].ale && tr[i - 1].ale) af = i;
    CHECK(af > 0);
    pins_now(0, &o);
    pv = ntr;                                                          /* the next half period */
    CHECKV(tr[ntr - 1].p1, 0xFF);
    CHECKV(pv - af, 9);
    pins_now(0, &o);
    CHECKV(o.p1, 0x5A); CHECKV(o.p1_strong, 0xFF);
    state();
    pins_now(0, &o);
    CHECKV(o.p1_strong, 0xA5);                                        /* 0s hard, 1s weak */
    p1_level = o.p1; p1_strong = o.p1_strong;
    insn(); insn(); insn(); insn();
    /* ANL P1,#0F then ORL P1,#80 work on the latch */
    CHECKV(m.p1, 0x8A);
    /* IN A,P1 reads the pins: the outside pulls bit 3 down */
    ext_p1 = 0xF7;
    insn();
    CHECKV(m.a, 0x82);
    ext_p1 = 0xFF;
    /* BUS: OUTL BUS,A drives and pulses /WR; INS A,BUS lets go, pulses /RD, reads */
    static const uint8_t b[] = { 0x23, 0xC3, 0x02, 0x08, 0x98, 0x0F, 0x00 };
    boot(b, sizeof b);
    insn();
    tracing = true; ntr = 0;
    insn();                                                            /* OUTL BUS,A */
    tracing = false;
    int wr_low = 0, rd_low = 0;
    for (int i = 0; i < ntr; i++) { wr_low += !tr[i].wr; rd_low += !tr[i].rd; }
    CHECKV(wr_low, 15); CHECKV(rd_low, 0);                             /* tCC1 = 7.5t */
    pins_now(0, &o); CHECK(o.db_out); CHECKV(o.db, 0xC3);
    ext_bus = 0x3C; ins_mode = true;
    tracing = true; ntr = 0;
    insn();                                                            /* INS A,BUS */
    tracing = false;
    rd_low = 0;
    for (int i = 0; i < ntr; i++) rd_low += !tr[i].rd;
    CHECKV(rd_low, 15);
    CHECKV(m.a, 0x3C);
    pins_now(0, &o); CHECK(!o.db_out);
    insn();                                                            /* ANL BUS,#0F: drives again */
    pins_now(0, &o); CHECK(o.db_out); CHECKV(o.db, 0x03);
    ext_bus = 0xFF; ins_mode = false;
    /* MOVD P5,A: PROG low 10.5t, the nibble 0101 (write, port 5) then the data on P20-P23 (UM 3-6) */
    static const uint8_t d[] = { 0x23, 0x0B, 0x3D, 0x00 };
    boot(d, sizeof d);
    insn();
    tracing = true; ntr = 0;
    insn();
    tracing = false;
    int prog_fall = -1, prog_rise = -1;
    for (int i = 1; i < ntr; i++) {
        if (!tr[i].prog && tr[i - 1].prog) prog_fall = i;
        if (tr[i].prog && !tr[i - 1].prog) prog_rise = i;
    }
    CHECK(prog_fall > 0 && prog_rise > prog_fall);
    CHECKV(prog_rise - prog_fall, 21);                                 /* tPP 10.5t */
    CHECKV(tr[prog_fall].p2 & 0x0F, 0x5);                              /* address at PROG's fall */
    CHECKV(tr[prog_rise - 1].p2 & 0x0F, 0xB);                          /* data at its rise */
    CHECK(tr[prog_fall - 3].p2_strong & 0x0F);                         /* set up 1.5t before (tCP) */
    /* MOVD A,P4: P20-P23 let go for the 8243's data, read as PROG rises; A4-7 cleared */
    static const uint8_t e[] = { 0x23, 0xF0, 0x0C, 0x00 };
    boot(e, sizeof e);
    insn();
    ext_p2 = 0x96;
    insn();
    CHECKV(m.a, 0x06);
    ext_p2 = 0xFF;
}

static void clock_out(void) {
    /* ENT0 CLK: XTAL/3 on T0 (UM 4-16, 2-10), until reset */
    static const uint8_t p[] = { 0x75, 0x00, 0x00 };
    boot(p, sizeof p);
    mcs48_pins_t o;
    pins_now(0, &o); CHECK(!o.t0_out);
    insn();
    int highs = 0, rises = 0;
    bool was = false;
    for (int s = 0; s < 5; s++) {
        for (int h = 0; h < 6; h++) {
            mcs48_pins(&m, h, &o);
            CHECK(o.t0_out);
            if (o.t0) highs++;
            if (o.t0 && !was) rises++;
            was = o.t0;
        }
        mcs48_state(&m);
    }
    CHECKV(rises, 5);                                                  /* one per state: XTAL/3 */
    CHECKV(highs, 10);
    m.in_reset_low = true; cycle(); m.in_reset_low = false;
    pins_now(0, &o); CHECK(!o.t0_out);
}

static void reset_and_step(void) {
    /* reset values (UM 2-12) */
    static const uint8_t p[] = { 0xD5, 0xF5, 0x05, 0x25, 0x55, 0x75, 0xB5, 0x95, 0x23, 0x00, 0x39, 0x14, 0x20 };
    boot(p, sizeof p);
    for (int i = 0; i < 10; i++) insn();
    m.tf = true;
    m.in_reset_low = true;
    cycle();
    CHECKV(m.pc, 0); CHECKV(mcs48_psw(&m) & 0x3F, 0x08); CHECK(!m.dbf); CHECK(!m.int_en);
    CHECK(!m.tcnti_en); CHECKV(m.tmode, 0); CHECK(!m.tf); CHECK(!m.f1); CHECK(!m.clk_out);
    CHECKV(m.p1, 0xFF); CHECKV(m.p2, 0xFF);
    /* ALE runs in reset; /PSEN too with EA high (HB 12-10) */
    boot_part(MCS48_8040, p, sizeof p, true);
    m.in_reset_low = true; cycle();
    tracing = true; ntr = 0;
    for (int i = 0; i < 4; i++) cycle();
    tracing = false;
    int ale = 0, psen = 0;
    for (int i = 1; i < ntr; i++) { ale += tr[i].ale && !tr[i - 1].ale; psen += !tr[i].psen && tr[i - 1].psen; }
    CHECKV(ale, 4); CHECKV(psen, 4);
    m.in_reset_low = false;
    run_to(0);
    CHECKV(m.pc, 0);
    /* single step (UM 2-12): /SS low stops it with ALE high and the next address on BUS and
     * P20-P23; /SS high lets it fetch that instruction */
    static const uint8_t s[] = { 0x00, 0x00, 0x24, 0x56 };
    boot_part(MCS48_8040, s, sizeof s, true);
    xmem[0x156] = 0x00;
    m.in_ss_low = true;
    for (int i = 0; i < 40; i++) state();
    CHECK(m.stopped);
    mcs48_pins_t o;
    pins_now(0, &o);
    CHECK(o.ale);
    uint64_t c = m.cycles, n = m.instructions;
    for (int i = 0; i < 40; i++) state();
    CHECKV(m.cycles, c); CHECKV(m.instructions, n);                   /* held */
    uint16_t at = (uint16_t)(o.db | (o.p2 & 0x0F) << 8);
    CHECK(at == 0x001 || at == 0x002 || at == 0x156);
    m.in_ss_low = false;
    state();
    CHECK(!m.stopped);
    m.in_ss_low = true;
    for (int i = 0; i < 40; i++) state();
    pins_now(0, &o);
    uint16_t next = (uint16_t)(o.db | (o.p2 & 0x0F) << 8);
    CHECK(next != at);
    m.in_ss_low = false;
    run_to(0x156);
    CHECKV(m.pc, 0x156);
}

/* ------------------------------------------------------------------ bus cycle timing */

/* The half period at which a signal changes, from `from` on: rising or falling. */
static int edge(int from, bool (*sig)(const mcs48_pins_t *), bool rising) {
    for (int i = from > 0 ? from : 1; i < ntr; i++)
        if (sig(&tr[i]) != sig(&tr[i - 1]) && sig(&tr[i]) == rising) return i;
    return -1;
}
static bool s_ale(const mcs48_pins_t *o) { return o->ale; }
static bool s_psen(const mcs48_pins_t *o) { return o->psen; }
static bool s_rd(const mcs48_pins_t *o) { return o->rd; }
static bool s_wr(const mcs48_pins_t *o) { return o->wr; }
static bool s_bus(const mcs48_pins_t *o) { return o->db_out; }

static void bus_timing(void) {
    /* an 8040 running from outside: MOV R0,#5A; MOV A,#C3; MOVX @R0,A; INC R0; MOVX A,@R0;
     * JMP 7 */
    static const uint8_t p[] = { 0xB8, 0x5A, 0x23, 0xC3, 0x90, 0x18, 0x80, 0x04, 0x07 };
    boot_part(MCS48_8040, p, sizeof p, true);
    xram[0x5A] = 0; xram[0x5B] = 0x77;
    insn(); insn();
    tracing = true; ntr = 0;
    insn(); insn(); insn(); insn(); insn();
    tracing = false;
    CHECKV(xram[0x5A], 0xC3);                                          /* written as /WR rose */
    CHECKV(m.a, 0x77);                                                 /* read as /RD rose */
    /* the write: ALE (address), /WR, the data */
    int ale_rise = edge(0, s_ale, true);
    int ale_fall = edge(ale_rise, s_ale, false);
    int wr_fall = edge(0, s_wr, false);
    CHECK(ale_rise > 0 && ale_fall > ale_rise && wr_fall > ale_fall);
    CHECKV(ale_fall - ale_rise, 7);                                    /* tLL 3.5t */
    CHECKV(tr[ale_fall - 1].db, 0x5A);                                 /* RAM address at ALE's fall */
    CHECK(tr[ale_fall - 4].db_out && tr[ale_fall - 4].db == 0x5A);    /* tAL 2t before */
    CHECK(tr[ale_fall + 1].db_out && tr[ale_fall + 1].db == 0x5A);    /* tLA t after */
    CHECKV(wr_fall - ale_fall, 6);                                     /* tLAFC1 3t */
    CHECKV(wr_fall - edge(ale_rise, s_bus, false), 4);                 /* tAFC1 2t */
    int wr_rise = edge(wr_fall, s_wr, true);
    CHECKV(wr_rise - wr_fall, 15);                                     /* tCC1 7.5t */
    int data_on = wr_rise - 1;
    while (data_on > 0 && tr[data_on - 1].db_out && tr[data_on - 1].db == 0xC3) data_on--;
    CHECKV(wr_rise - data_on, 13);                                     /* tDW 6.5t */
    CHECK(tr[wr_rise + 1].db_out && tr[wr_rise + 1].db == 0xC3);      /* tWD t */
    CHECK(!tr[wr_rise + 2].db_out || tr[wr_rise + 2].db != 0xC3);
    int next_ale = edge(wr_rise, s_ale, true);
    CHECKV(next_ale - wr_rise, 2);                                     /* tCA1 t */
    /* the read: /RD 7.5t, the byte taken as /RD rises */
    int rd_fall = edge(wr_rise, s_rd, false), rd_rise = edge(rd_fall, s_rd, true);
    CHECKV(rd_rise - rd_fall, 15);
    /* the external fetch: /PSEN 6t, 1.5t after ALE falls, 4t before ALE rises; address
     * floating 0.5t before /PSEN; P20-P23 with PC8-11 through /PSEN */
    int a1 = edge(rd_rise, s_ale, false);
    int ps_fall = edge(a1, s_psen, false), ps_rise = edge(ps_fall, s_psen, true);
    CHECK(a1 > 0 && ps_fall > 0 && ps_rise > 0);
    CHECKV(ps_fall - a1, 3);                                           /* tLAFC2 1.5t */
    CHECKV(ps_rise - ps_fall, 12);                                     /* tCC2 6t */
    CHECKV(edge(ps_rise, s_ale, true) - ps_rise, 8);                   /* tCA2 4t */
    CHECKV(ps_fall - edge(a1 - 4, s_bus, false), 1);                   /* tAFC2 0.5t */
    CHECKV(tr[a1 - 1].db, 0x07);                                       /* the JMP's address */
    /* ALE every 15 oscillator periods */
    int r1 = edge(0, s_ale, true), r2 = edge(r1 + 1, s_ale, true), r3 = edge(r2 + 1, s_ale, true);
    CHECKV(r2 - r1, 30); CHECKV(r3 - r2, 30);
    /* P20-P23 carry PC8-11 during a fetch beyond page 0: JMP 356 from outside */
    static const uint8_t q[] = { 0x64, 0x56 };
    boot_part(MCS48_8040, q, sizeof q, true);
    xmem[0x356] = 0x64; xmem[0x357] = 0x56;
    insn();
    tracing = true; ntr = 0;
    insn(); insn();
    tracing = false;
    int f = edge(0, s_psen, false);
    CHECKV(tr[f].p2 & 0x0F, 0x3); CHECK(tr[f].p2_strong & 0x0F);
    int alr = edge(0, s_ale, true);
    CHECKV(tr[alr].p2 & 0x0F, 0xF);                                    /* the port's own at ALE's rise (UM 3-2) */
    CHECKV(tr[alr - 8].p2 & 0x0F, 0xF);                                /* from 4t before it (tPL) */
    CHECKV(tr[alr - 9].p2 & 0x0F, 0x3);                                /* the last fetch's address before */
    CHECKV(tr[alr + 1].p2 & 0x0F, 0x3);                                /* held 0.5t after (tLP), then PC8-11 */
    CHECKV(m.pc, 0x356);
}

int main(void) {
    encodings();
    alu();
    decimal_adjust();
    jumps();
    stack();
    banks();
    timer();
    counter();
    interrupts();
    ports();
    clock_out();
    reset_and_step();
    bus_timing();
    (void)p1_level; (void)p1_strong;
    printf("%s  mcs48: %d checks, %d failed\n", fails ? "FAIL" : "PASS", checks, fails);
    return fails != 0;
}
