/* mcs48.c - the Intel MCS-48 microcomputers: see mcs48.h. "UM" is Intel's MCS-48 Family User's
 * Manual (1980), "HB" the 1985 Intel Microcontroller Handbook, both with their printed page
 * numbers. */
#include "mcs48.h"

#include <string.h>

/* ------------------------------------------------------------------------------------------ */
/* The instruction set (UM 4-5 summary, 4-9 to 4-36 encodings; HB 15-9, 15-10)                */
/* ------------------------------------------------------------------------------------------ */

/* What the first cycle of an instruction does on the bus from its S3 (UM 2-11). */
enum {
    K_UNDEF,                            /* not in the manuals: one cycle, nothing */
    K_1,                                /* one cycle: the next fetch */
    K_IMM,                              /* two bytes: the second is fetched in cycle 2's S1 */
    K_IO,                               /* one byte, two cycles, no bus access: IN, OUTL P, RET(R) */
    K_INS,                              /* INS A,BUS: /RD */
    K_OUTLB,                            /* OUTL BUS,A: /WR */
    K_MOVXR, K_MOVXW,                   /* MOVX: RAM address at ALE, /RD or /WR */
    K_MOVP, K_MOVP3, K_JMPP,            /* a program memory read in cycle 2's S1 */
    K_EXP,                              /* MOVD, ANLD, ORLD: PROG */
};

static const uint8_t KIND[256] = {
/*        0        1        2        3        4        5        6        7        8        9        A        B        C        D        E        F */
/* 0 */ K_1,     K_UNDEF, K_OUTLB, K_IMM,   K_IMM,   K_1,     K_UNDEF, K_1,     K_INS,   K_IO,    K_IO,    K_UNDEF, K_EXP,   K_EXP,   K_EXP,   K_EXP,
/* 1 */ K_1,     K_1,     K_IMM,   K_IMM,   K_IMM,   K_1,     K_IMM,   K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* 2 */ K_1,     K_1,     K_UNDEF, K_IMM,   K_IMM,   K_1,     K_IMM,   K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* 3 */ K_1,     K_1,     K_IMM,   K_UNDEF, K_IMM,   K_1,     K_IMM,   K_1,     K_UNDEF, K_IO,    K_IO,    K_UNDEF, K_EXP,   K_EXP,   K_EXP,   K_EXP,
/* 4 */ K_1,     K_1,     K_1,     K_IMM,   K_IMM,   K_1,     K_IMM,   K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* 5 */ K_1,     K_1,     K_IMM,   K_IMM,   K_IMM,   K_1,     K_IMM,   K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* 6 */ K_1,     K_1,     K_1,     K_UNDEF, K_IMM,   K_1,     K_UNDEF, K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* 7 */ K_1,     K_1,     K_IMM,   K_UNDEF, K_IMM,   K_1,     K_IMM,   K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* 8 */ K_MOVXR, K_MOVXR, K_UNDEF, K_IO,    K_IMM,   K_1,     K_IMM,   K_UNDEF, K_IMM,   K_IMM,   K_IMM,   K_UNDEF, K_EXP,   K_EXP,   K_EXP,   K_EXP,
/* 9 */ K_MOVXW, K_MOVXW, K_IMM,   K_IO,    K_IMM,   K_1,     K_IMM,   K_1,     K_IMM,   K_IMM,   K_IMM,   K_UNDEF, K_EXP,   K_EXP,   K_EXP,   K_EXP,
/* A */ K_1,     K_1,     K_UNDEF, K_MOVP,  K_IMM,   K_1,     K_UNDEF, K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* B */ K_IMM,   K_IMM,   K_IMM,   K_JMPP,  K_IMM,   K_1,     K_IMM,   K_UNDEF, K_IMM,   K_IMM,   K_IMM,   K_IMM,   K_IMM,   K_IMM,   K_IMM,   K_IMM,
/* C */ K_UNDEF, K_UNDEF, K_UNDEF, K_UNDEF, K_IMM,   K_1,     K_IMM,   K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* D */ K_1,     K_1,     K_IMM,   K_IMM,   K_IMM,   K_1,     K_UNDEF, K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
/* E */ K_UNDEF, K_UNDEF, K_UNDEF, K_MOVP3, K_IMM,   K_1,     K_IMM,   K_1,     K_IMM,   K_IMM,   K_IMM,   K_IMM,   K_IMM,   K_IMM,   K_IMM,   K_IMM,
/* F */ K_1,     K_1,     K_IMM,   K_UNDEF, K_IMM,   K_1,     K_IMM,   K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,     K_1,
};

bool mcs48_op_defined(uint8_t op) { return KIND[op] != K_UNDEF; }
int  mcs48_op_cycles(uint8_t op) { return KIND[op] == K_1 || KIND[op] == K_UNDEF ? 1 : 2; }
int  mcs48_op_bytes(uint8_t op) { return KIND[op] == K_IMM ? 2 : 1; }

/* ------------------------------------------------------------------------------------------ */
/* Parts (HB 15-7)                                                                             */
/* ------------------------------------------------------------------------------------------ */

static const struct { const char *name; int rom, ram; } PART[] = {
    [MCS48_8048] = { "8048", 1024, 64 },  [MCS48_8049] = { "8049", 2048, 128 },
    [MCS48_8050] = { "8050", 4096, 256 }, [MCS48_8035] = { "8035", 0, 64 },
    [MCS48_8039] = { "8039", 0, 128 },    [MCS48_8040] = { "8040", 0, 256 },
};

const char *mcs48_type_name(mcs48_type_t type) { return PART[type].name; }
int mcs48_rom_size(mcs48_type_t type) { return PART[type].rom; }
int mcs48_ram_size(mcs48_type_t type) { return PART[type].ram; }

bool mcs48_type_from_name(const char *name, mcs48_type_t *type) {
    for (int i = 0; i < (int)(sizeof PART / sizeof PART[0]); i++) {
        size_t n = strlen(PART[i].name);
        if (strncmp(name, PART[i].name, n)) continue;
        const char *s = name + n;
        if (*s && strcmp(s, "AH") && strcmp(s, "AHL") && strcmp(s, "L")) continue;
        *type = (mcs48_type_t)i;
        return true;
    }
    return false;
}

/* ------------------------------------------------------------------------------------------ */
/* Registers, memory and the stack (UM 2-3 to 2-6)                                             */
/* ------------------------------------------------------------------------------------------ */

static uint8_t *reg(mcs48_t *m, int r) { return &m->ram[((m->psw & MCS48_BS) ? 24 : 0) + r]; }
uint8_t mcs48_reg(const mcs48_t *m, int r) { return m->ram[((m->psw & MCS48_BS) ? 24 : 0) + (r & 7)]; }
/* @R0/@R1: the RAM's address bits only ("bits 0-5", "0-6 for 8039/8049", UM 4-9). */
static uint8_t *ind(mcs48_t *m, int r) { return &m->ram[*reg(m, r) & (m->ram_size - 1)]; }
uint8_t mcs48_psw(const mcs48_t *m) { return m->psw | 0x08; }            /* bit 3 reads 1 */

/* The PC counts in its low 11 bits; PC11 changes only by JMP, CALL and the returns (UM 2-6, 3-2). */
static void pc_inc(mcs48_t *m) { m->pc = (uint16_t)((m->pc & 0x800) | ((m->pc + 1) & 0x7FF)); }

static void push(mcs48_t *m) {
    int sp = m->psw & MCS48_SP;
    m->ram[8 + 2 * sp] = (uint8_t)m->pc;
    m->ram[9 + 2 * sp] = (uint8_t)((m->psw & 0xF0) | (m->pc >> 8 & 0x0F));
    m->psw = (uint8_t)((m->psw & ~MCS48_SP) | ((sp + 1) & 7));
}

static void pop(mcs48_t *m) {
    int sp = (m->psw - 1) & 7;
    m->psw = (uint8_t)((m->psw & ~MCS48_SP) | sp);
    m->ret = (uint16_t)(m->ram[8 + 2 * sp] | (m->ram[9 + 2 * sp] & 0x0F) << 8);
    m->ret_psw = m->ram[9 + 2 * sp] & 0xF0;
}

/* PC11 for a JMP or CALL: DBF, held at 0 while an interrupt is in progress (UM 3-2). */
static uint16_t a11(const mcs48_t *m) { return (!m->in_progress && m->dbf) ? 0x800 : 0; }

/* A program memory address is outside the chip at or above the internal ROM, always on the
 * ROM-less parts, and everywhere with EA high (UM 2-14, 3-1). */
static bool external(const mcs48_t *m, uint16_t addr) {
    return m->rom_size == 0 || m->in_ea || addr >= m->rom_size;
}

static mcs48_window_t window(uint8_t kind, uint16_t addr) {
    mcs48_window_t w = { 0 };
    w.kind = kind;
    w.addr = addr;
    return w;
}

static mcs48_window_t fetch_window(mcs48_t *m, uint16_t addr) {
    mcs48_window_t w = window(MCS48_W_FETCH, addr & 0xFFF);
    w.ext = external(m, w.addr);
    if (w.ext) m->bus_out = false;              /* BUS carries the address: the latch is lost */
    return w;
}

static mcs48_window_t addr_window(mcs48_t *m) {
    mcs48_window_t w = window(MCS48_W_ADDR, m->pc);
    w.ext = external(m, m->pc);
    if (w.ext) m->bus_out = false;
    return w;
}

/* The byte a FETCH window read: the trailing edge of /PSEN (UM 3-1) or the internal ROM. */
static uint8_t fetched(const mcs48_t *m) {
    if (m->win.kind != MCS48_W_FETCH) return 0xFF;
    return m->win.ext ? m->in_db : m->rom[m->win.addr];
}

/* ------------------------------------------------------------------------------------------ */
/* Arithmetic (UM 4-9, 4-10, 4-14)                                                             */
/* ------------------------------------------------------------------------------------------ */

static void add(mcs48_t *m, uint8_t v, int c) {
    unsigned r = (unsigned)m->a + v + (unsigned)c;
    unsigned h = (m->a & 0x0F) + (v & 0x0F) + (unsigned)c;
    m->psw = (uint8_t)((m->psw & ~(MCS48_CY | MCS48_AC)) | (r > 0xFF ? MCS48_CY : 0) | (h > 0x0F ? MCS48_AC : 0));
    m->a = (uint8_t)r;
}

static int carry(const mcs48_t *m) { return (m->psw & MCS48_CY) ? 1 : 0; }

/* DA A (UM 4-14): six into the low digit when it is above nine or AC is set; then six into the
 * high digit when it is above nine or C is set; an overflow sets C. */
static void da(mcs48_t *m) {
    unsigned a = m->a;
    if ((a & 0x0F) > 9 || (m->psw & MCS48_AC)) {
        a += 0x06;
        if (a > 0xFF) m->psw |= MCS48_CY;
        a &= 0xFF;
    }
    if ((a >> 4) > 9 || (m->psw & MCS48_CY)) {
        a += 0x60;
        if (a > 0xFF) m->psw |= MCS48_CY;
        a &= 0xFF;
    }
    m->a = (uint8_t)a;
}

static void set_cy(mcs48_t *m, bool c) { m->psw = (uint8_t)((m->psw & ~MCS48_CY) | (c ? MCS48_CY : 0)); }

/* ------------------------------------------------------------------------------------------ */
/* Timer/counter (UM 2-8, 2-9; HB 12-9)                                                        */
/* ------------------------------------------------------------------------------------------ */

static void timer_count(mcs48_t *m) {
    if (++m->t == 0) {
        m->tf = true;
        if (m->tcnti_en) m->tirq = true;      /* UM 2-7 note 3: disabled, only TF is set */
    }
}

/* S4: ALE has fallen; the prescaler counts it; the counter looks at T1 (HB 12-9). */
static void timer_s4(mcs48_t *m) {
    if (m->tmode == 1 && ++m->prescale == 32) { m->prescale = 0; timer_count(m); }
    if (m->tmode == 2 && m->t1_was && !m->in_t1) timer_count(m);
    m->t1_was = m->in_t1;
}

/* ------------------------------------------------------------------------------------------ */
/* Ports (UM 2-4, 2-5)                                                                         */
/* ------------------------------------------------------------------------------------------ */

static void port_write(mcs48_t *m, int p, uint8_t v) {
    if (p == 1) { m->p1 = v; m->pulse1 = v; m->pulse2 = 0; }
    else        { m->p2 = v; m->pulse2 = v; m->pulse1 = 0; }
    m->pulse_states = 1;                        /* the strong pull-up for the next state */
}

static uint8_t port_in(const mcs48_t *m, int p) { return p == 1 ? m->in_p1 : m->in_p2; }

/* ------------------------------------------------------------------------------------------ */
/* Reset (UM 2-12, HB 12-10)                                                                   */
/* ------------------------------------------------------------------------------------------ */

static void reset(mcs48_t *m) {
    m->pc = 0;
    m->psw &= (uint8_t)(MCS48_CY | MCS48_AC);   /* SP 0, bank 0, F0 cleared */
    m->dbf = false;
    m->f1 = false;
    m->bus_out = false;
    m->p1 = m->p2 = 0xFF;
    m->pulse_states = 0;
    m->int_en = m->tcnti_en = false;
    m->in_progress = m->int_next = m->tirq = false;
    m->tmode = 0;
    m->tf = false;
    m->clk_out = false;
    m->stopped = false;
    m->released = false;
    m->seq = MCS48_SEQ_RESET;
    m->cyc = 0;
    if (m->win.kind != MCS48_W_FETCH) m->win = window(MCS48_W_NONE, 0);
}

void mcs48_init(mcs48_t *m, mcs48_type_t type) {
    memset(m, 0, sizeof *m);
    m->type = type;
    m->rom_size = PART[type].rom;
    m->ram_size = PART[type].ram;
    m->in_reset_low = true;
    m->in_t1 = m->t1_was = true;
    m->in_p1 = m->in_p2 = m->in_db = 0xFF;
    reset(m);
}

bool mcs48_load_rom(mcs48_t *m, const uint8_t *rom, size_t len) {
    if (!rom || m->rom_size == 0 || len != (size_t)m->rom_size) return false;
    memcpy(m->rom, rom, len);
    return true;
}

/* ------------------------------------------------------------------------------------------ */
/* The instructions                                                                            */
/* ------------------------------------------------------------------------------------------ */

static int insn_cycles(const mcs48_t *m) {
    if (m->seq == MCS48_SEQ_INSN) return mcs48_op_cycles(m->op);
    return m->seq == MCS48_SEQ_INT ? 2 : 1;
}
static bool last_cycle(const mcs48_t *m) { return m->cyc == insn_cycles(m) - 1; }

bool mcs48_at_insn_start(const mcs48_t *m) {
    return m->seq == MCS48_SEQ_INSN && m->cyc == 0 && m->st == 0 && !m->stopped;
}

/* Cycle 1, end of S2: the PC has counted past the op code; the window from S3 (UM 2-11). */
static mcs48_window_t plan_first(mcs48_t *m) {
    uint8_t op = m->op;
    switch (KIND[op]) {
    case K_IMM:
        m->operand_addr = m->pc;
        return fetch_window(m, m->pc);
    case K_IO:
        return addr_window(m);
    case K_INS:
        m->bus_out = false;                     /* BUS becomes an input; the latch stays */
        return window(MCS48_W_INS, 0);
    case K_OUTLB:
        return window(MCS48_W_OUTL, 0);
    case K_MOVXR: case K_MOVXW: {
        mcs48_window_t w = window(KIND[op] == K_MOVXR ? MCS48_W_READ : MCS48_W_WRITE, *reg(m, op & 1));
        w.data = m->a;
        m->bus_out = false;                     /* UM 4-28: MOVX destroys the BUS latch */
        return w;
    }
    case K_MOVP: case K_JMPP:
        return fetch_window(m, (uint16_t)((m->pc & 0xF00) | m->a));   /* UM 4-25, 4-19 */
    case K_MOVP3:
        return fetch_window(m, (uint16_t)(0x300 | m->a));             /* UM 4-26 */
    case K_EXP: {
        /* UM 3-6: nibble 1 is the instruction code (00 read, 01 write, 10 OR, 11 AND) and the
         * port (00-11 for ports 4-7); nibble 2 the data. */
        mcs48_window_t w = window(MCS48_W_EXP, 0);
        int code = op < 0x10 ? 0 : op < 0x80 ? 1 : op < 0x90 ? 2 : 3;
        w.nibble = (uint8_t)(code << 2 | (op & 3));
        w.data = m->a & 0x0F;
        w.exp_read = code == 0;
        return w;
    }
    default:                                    /* one cycle: the next instruction */
        return fetch_window(m, m->pc);
    }
}

static bool condition(mcs48_t *m) {
    uint8_t op = m->op;
    if ((op & 0x1F) == 0x12) return (m->a >> (op >> 5)) & 1;           /* JBb */
    switch (op) {
    case 0x16: { bool f = m->tf; m->tf = false; return f; }            /* JTF clears TF */
    case 0x26: return !m->in_t0;                                       /* JNT0 */
    case 0x36: return m->in_t0;                                        /* JT0 */
    case 0x46: return !m->in_t1;                                       /* JNT1 */
    case 0x56: return m->in_t1;                                        /* JT1 */
    case 0x76: return m->f1;                                           /* JF1 */
    case 0x86: return m->in_int_low;                                   /* JNI */
    case 0x96: return m->a != 0;                                       /* JNZ */
    case 0xB6: return (m->psw & MCS48_F0) != 0;                        /* JF0 */
    case 0xC6: return m->a == 0;                                       /* JZ */
    case 0xE6: return !(m->psw & MCS48_CY);                            /* JNC */
    case 0xF6: return (m->psw & MCS48_CY) != 0;                        /* JC */
    default:   return false;
    }
}

/* Cycle 1, end of S3: the one-cycle instructions, the conditions of the jumps (sampled here,
 * UM 2-11), DJNZ's decrement and the returns' pop. */
static void exec_first(mcs48_t *m) {
    uint8_t op = m->op, t;
    int r = op & 7;
    switch (op) {
    case 0x00: break;                                                   /* NOP */
    case 0x05: m->int_en = true; break;                                 /* EN I */
    case 0x07: m->a--; break;                                           /* DEC A */
    case 0x10: case 0x11: (*ind(m, op & 1))++; break;                   /* INC @R */
    case 0x15: m->int_en = false; break;                                /* DIS I */
    case 0x17: m->a++; break;                                           /* INC A */
    case 0x20: case 0x21: t = *ind(m, op & 1); *ind(m, op & 1) = m->a; m->a = t; break;  /* XCH A,@R */
    case 0x25: m->tcnti_en = true; break;                               /* EN TCNTI */
    case 0x27: m->a = 0; break;                                         /* CLR A */
    case 0x30: case 0x31: {                                             /* XCHD A,@R */
        uint8_t *p = ind(m, op & 1);
        t = *p;
        *p = (uint8_t)((t & 0xF0) | (m->a & 0x0F));
        m->a = (uint8_t)((m->a & 0xF0) | (t & 0x0F));
        break;
    }
    case 0x35: m->tcnti_en = false; m->tirq = false; break;             /* DIS TCNTI */
    case 0x37: m->a = (uint8_t)~m->a; break;                            /* CPL A */
    case 0x40: case 0x41: m->a |= *ind(m, op & 1); break;               /* ORL A,@R */
    case 0x42: m->a = m->t; break;                                      /* MOV A,T */
    case 0x47: m->a = (uint8_t)(m->a << 4 | m->a >> 4); break;          /* SWAP A */
    case 0x50: case 0x51: m->a &= *ind(m, op & 1); break;               /* ANL A,@R */
    case 0x57: da(m); break;                                            /* DA A */
    case 0x60: case 0x61: add(m, *ind(m, op & 1), 0); break;            /* ADD A,@R */
    case 0x62: m->t = m->a; break;                                      /* MOV T,A */
    case 0x67: { bool c = m->a & 1; m->a = (uint8_t)(m->a >> 1 | carry(m) << 7); set_cy(m, c); break; }  /* RRC */
    case 0x70: case 0x71: add(m, *ind(m, op & 1), carry(m)); break;     /* ADDC A,@R */
    case 0x75: m->clk_out = true; break;                                /* ENT0 CLK */
    case 0x77: m->a = (uint8_t)(m->a >> 1 | m->a << 7); break;          /* RR A */
    case 0x83: case 0x93: pop(m); break;                                /* RET, RETR */
    case 0x85: m->psw &= (uint8_t)~MCS48_F0; break;                     /* CLR F0 */
    case 0x95: m->psw ^= MCS48_F0; break;                               /* CPL F0 */
    case 0x97: set_cy(m, false); break;                                 /* CLR C */
    case 0xA0: case 0xA1: *ind(m, op & 1) = m->a; break;                /* MOV @R,A */
    case 0xA5: m->f1 = false; break;                                    /* CLR F1 */
    case 0xA7: m->psw ^= MCS48_CY; break;                               /* CPL C */
    case 0xB5: m->f1 = !m->f1; break;                                   /* CPL F1 */
    case 0xC5: m->psw &= (uint8_t)~MCS48_BS; break;                     /* SEL RB0 */
    case 0xC7: m->a = mcs48_psw(m); break;                              /* MOV A,PSW */
    case 0xD0: case 0xD1: m->a ^= *ind(m, op & 1); break;               /* XRL A,@R */
    case 0xD5: m->psw |= MCS48_BS; break;                               /* SEL RB1 */
    case 0xD7: m->psw = m->a & (uint8_t)~0x08; break;                   /* MOV PSW,A */
    case 0xE5: m->dbf = false; break;                                   /* SEL MB0 */
    case 0xE7: m->a = (uint8_t)(m->a << 1 | m->a >> 7); break;          /* RL A */
    case 0xF0: case 0xF1: m->a = *ind(m, op & 1); break;                /* MOV A,@R */
    case 0xF5: m->dbf = true; break;                                    /* SEL MB1 */
    case 0xF7: { bool c = m->a & 0x80; m->a = (uint8_t)(m->a << 1 | carry(m)); set_cy(m, c); break; }  /* RLC */
    default:
        switch (op & 0xF8) {
        case 0x18: (*reg(m, r))++; break;                                /* INC Rr */
        case 0x28: t = *reg(m, r); *reg(m, r) = m->a; m->a = t; break;    /* XCH A,Rr */
        case 0x48: m->a |= *reg(m, r); break;                            /* ORL A,Rr */
        case 0x58: m->a &= *reg(m, r); break;                            /* ANL A,Rr */
        case 0x68: add(m, *reg(m, r), 0); break;                         /* ADD A,Rr */
        case 0x78: add(m, *reg(m, r), carry(m)); break;                  /* ADDC A,Rr */
        case 0xA8: *reg(m, r) = m->a; break;                             /* MOV Rr,A */
        case 0xC8: (*reg(m, r))--; break;                                /* DEC Rr */
        case 0xD8: m->a ^= *reg(m, r); break;                            /* XRL A,Rr */
        case 0xE8: m->cond = --(*reg(m, r)) != 0; break;                 /* DJNZ: decrement and test */
        case 0xF8: m->a = *reg(m, r); break;                             /* MOV A,Rr */
        default:
            if (KIND[op] == K_UNDEF) m->undefined++;
            else if ((op & 0x0F) == 0x06 || (op & 0x1F) == 0x12) m->cond = condition(m);
            break;
        }
    }
}

/* Cycle 2, end of S2: what the second byte, the read data or the stack gives; the PC's update. */
static void exec_second_s2(mcs48_t *m) {
    uint8_t op = m->op, d = m->operand;
    switch (KIND[op]) {
    case K_MOVXR: case K_INS:
        m->a = m->old.kind == MCS48_W_READ || m->old.kind == MCS48_W_INS ? m->in_db : m->a;
        return;
    case K_IO:
        if (op == 0x09 || op == 0x0A) m->a = port_in(m, op & 3);        /* IN A,Pp */
        if (op == 0x83 || op == 0x93) {                                  /* RET, RETR */
            m->pc = m->ret;
            if (op == 0x93) m->psw = (uint8_t)((m->psw & 0x0F) | m->ret_psw);
        }
        return;
    case K_EXP:
        if (op < 0x10) m->a = m->in_p2 & 0x0F;                           /* MOVD A,Pp: A4-7 zeroed */
        return;
    case K_MOVP: case K_MOVP3:
        m->a = d;
        return;
    case K_JMPP:
        m->pc = (uint16_t)((m->pc & 0xF00) | d);
        return;
    case K_IMM:
        break;
    default:
        return;
    }
    /* the two-byte instructions: the second byte was fetched in S1 */
    if ((op & 0x1F) == 0x04) {                                           /* JMP */
        m->pc = (uint16_t)(a11(m) | (op & 0xE0) << 3 | d);
    } else if ((op & 0x1F) == 0x14) {                                    /* CALL */
        pc_inc(m);
        push(m);
        m->pc = (uint16_t)(a11(m) | (op & 0xE0) << 3 | d);
    } else if ((op & 0x0F) == 0x06 || (op & 0x1F) == 0x12 || (op & 0xF8) == 0xE8) {
        /* Jcc, JBb, DJNZ: within the page of the second byte (UM 4-16 note) */
        if (m->cond) m->pc = (uint16_t)((m->operand_addr & 0xF00) | d);
        else pc_inc(m);
    } else {
        pc_inc(m);
    }
}

/* Cycle 2, end of S3: the immediate operations (UM 2-11: execution after the fetch in S1). */
static void exec_second_s3(mcs48_t *m) {
    uint8_t op = m->op, d = m->operand;
    switch (op) {
    case 0x03: add(m, d, 0); break;                                      /* ADD A,# */
    case 0x13: add(m, d, carry(m)); break;                               /* ADDC A,# */
    case 0x23: m->a = d; break;                                          /* MOV A,# */
    case 0x43: m->a |= d; break;                                         /* ORL A,# */
    case 0x53: m->a &= d; break;                                         /* ANL A,# */
    case 0xB0: case 0xB1: *ind(m, op & 1) = d; break;                    /* MOV @R,# */
    case 0xD3: m->a ^= d; break;                                         /* XRL A,# */
    default:
        if ((op & 0xF8) == 0xB8) *reg(m, op & 7) = d;                    /* MOV Rr,# */
        break;
    }
}

/* Cycle 2, end of S4: ANL/ORL to a port ("OUTPUT TO PORT", UM 2-11). */
static void exec_second_s4(mcs48_t *m) {
    uint8_t op = m->op, d = m->operand;
    switch (op) {
    case 0x88: m->bus |= d; m->bus_out = true; break;                    /* ORL BUS,# */
    case 0x89: port_write(m, 1, m->p1 | d); break;                       /* ORL P1,# */
    case 0x8A: port_write(m, 2, m->p2 | d); break;                       /* ORL P2,# */
    case 0x98: m->bus &= d; m->bus_out = true; break;                    /* ANL BUS,# */
    case 0x99: port_write(m, 1, m->p1 & d); break;                       /* ANL P1,# */
    case 0x9A: port_write(m, 2, m->p2 & d); break;                       /* ANL P2,# */
    default: break;
    }
}

/* ------------------------------------------------------------------------------------------ */
/* The states                                                                                  */
/* ------------------------------------------------------------------------------------------ */

static void end_s1(mcs48_t *m) {
    if (m->seq != MCS48_SEQ_INSN) return;
    uint8_t b = fetched(m);
    if (m->cyc == 0) m->op = b;
    else if (KIND[m->op] == K_IMM || KIND[m->op] == K_MOVP || KIND[m->op] == K_MOVP3 || KIND[m->op] == K_JMPP)
        m->operand = b;
}

static void end_s2(mcs48_t *m) {
    mcs48_window_t w;
    m->old = m->win;
    switch (m->seq) {
    case MCS48_SEQ_RESET:
        if (!m->in_reset_low) m->released = true;
        /* HB 12-10: in reset ALE runs, and /PSEN too with EA high */
        w = fetch_window(m, m->pc);
        if (!w.ext && !m->released) w = window(MCS48_W_NONE, 0);
        break;
    case MCS48_SEQ_INT:
        w = m->cyc == 0 ? addr_window(m) : fetch_window(m, m->pc = m->vector);
        break;
    default:
        if (m->cyc == 0) {
            pc_inc(m);
            w = mcs48_op_cycles(m->op) == 1 ? fetch_window(m, m->pc) : plan_first(m);
        } else {
            exec_second_s2(m);
            w = fetch_window(m, m->pc);
        }
        break;
    }
    m->win = w;
}

static void end_s3(mcs48_t *m) {
    if (m->seq == MCS48_SEQ_INSN) {
        if (m->cyc == 0) exec_first(m);
        else exec_second_s3(m);
    } else if (m->seq == MCS48_SEQ_INT && m->cyc == 0) {
        push(m);
        m->in_progress = true;
        if (m->vector == 7) m->tirq = false;                             /* UM 2-9 */
    }
    /* UM 2-12: with /SS low the chip stops before the next fetch, ALE high */
    if (m->seq != MCS48_SEQ_RESET && last_cycle(m) && m->in_ss_low) m->stopped = true;
}

static void end_s4(mcs48_t *m) {
    if (m->seq == MCS48_SEQ_INSN) {
        if (m->cyc == 0 && m->op == 0x02) { m->bus = m->a; m->bus_out = true; }   /* OUTL BUS,A */
        if (m->cyc == 1) exec_second_s4(m);
    }
    timer_s4(m);
    /* HB 12-7: /INT is sampled with ALE in the last cycle of an instruction; a recognized
     * interrupt is called before the next one; external first (UM 2-8). */
    if (m->seq != MCS48_SEQ_RESET && last_cycle(m) && !m->in_progress) {
        if (m->int_en && m->in_int_low) { m->int_next = true; m->vector = 3; }
        else if (m->tirq) { m->int_next = true; m->vector = 7; }
    }
}

static void end_s5(mcs48_t *m) {
    if (m->seq == MCS48_SEQ_INSN && m->cyc == 0) {
        switch (m->op) {
        case 0x39: port_write(m, 1, m->a); break;                        /* OUTL P1,A */
        case 0x3A: port_write(m, 2, m->a); break;                        /* OUTL P2,A */
        case 0x45: m->tmode = 2; break;                                  /* STRT CNT */
        case 0x55: m->tmode = 1; m->prescale = 0; break;                 /* STRT T */
        case 0x65: m->tmode = 0; break;                                  /* STOP TCNT */
        case 0x93: m->in_progress = false; break;                        /* RETR: UM 2-8 */
        default: break;
        }
    }
    m->cycles++;
    if (m->seq == MCS48_SEQ_RESET) {
        if (m->released) { m->seq = MCS48_SEQ_INSN; m->released = false; }
        m->cyc = 0;
    } else if (last_cycle(m)) {
        if (m->seq == MCS48_SEQ_INSN) m->instructions++;
        m->cyc = 0;
        m->seq = m->int_next ? MCS48_SEQ_INT : MCS48_SEQ_INSN;
        m->int_next = false;
    } else {
        m->cyc = 1;
    }
}

void mcs48_state(mcs48_t *m) {
    if (m->in_reset_low) {
        if (m->seq != MCS48_SEQ_RESET || m->released) reset(m);
        m->stopped = false;
    }
    if (m->stopped) {                           /* UM 2-12: /SS high lets it go on with S4 */
        if (!m->in_ss_low) m->stopped = false;
        return;
    }
    if (m->pulse_states > 0) m->pulse_states--;
    switch (m->st) {
    case 0: end_s1(m); break;
    case 1: end_s2(m); break;
    case 2: end_s3(m); break;
    case 3: end_s4(m); break;
    default: end_s5(m); break;
    }
    m->st = (m->st + 1) % 5;                    /* stopped: held at the start of S4 */
}

void mcs48_cycle(mcs48_t *m) {
    for (int i = 0; i < 5; i++) mcs48_state(m);
}

/* ------------------------------------------------------------------------------------------ */
/* The pins (HB 15-13 A.C. characteristics, UM 2-10 and 3-1 to 3-6 figures)                   */
/* ------------------------------------------------------------------------------------------ */

/* c counts oscillator half-periods from the start of S1 (0-29); the window w was planned at the
 * end of S2 (c = 12), so for c < 12 it is still the previous cycle's, whose strobes end here. */
void mcs48_pins(const mcs48_t *m, int h, mcs48_pins_t *o) {
    int c = m->stopped ? 18 : m->st * 6 + h;
    const mcs48_window_t *w = &m->win, *old = &m->old;
    bool fetch_ext = w->kind == MCS48_W_FETCH && w->ext;
    bool addr_ext = (w->kind == MCS48_W_FETCH || w->kind == MCS48_W_ADDR) && w->ext;
    bool rd = w->kind == MCS48_W_READ || w->kind == MCS48_W_INS;
    bool wr = w->kind == MCS48_W_WRITE || w->kind == MCS48_W_OUTL;
    memset(o, 0, sizeof *o);

    o->ale = c >= 14 && c < 21;                                  /* 7t-10.5t */
    o->psen = !(fetch_ext && (c < 6 || c >= 24));                /* 12t-18t */
    o->rd = !(rd && (c < 12 || c >= 27));                        /* 13.5t-21t */
    o->wr = !(wr && (c < 12 || c >= 27));
    o->prog = !(w->kind == MCS48_W_EXP && (c < 12 || c >= 21));  /* 10.5t-21t */

    /* BUS */
    if (m->stopped) { o->db_out = true; o->db = (uint8_t)w->addr; }
    else if (c >= 14 && c < 23 && (addr_ext || w->kind == MCS48_W_READ || w->kind == MCS48_W_WRITE)) {
        o->db_out = true; o->db = (uint8_t)w->addr;              /* address 7t-11.5t */
    } else if (w->kind == MCS48_W_WRITE && (c < 12 || c >= 29)) {
        o->db_out = true; o->db = w->data;                        /* data 14.5t-21t */
    } else if (c >= 12 && c < 14 && old->kind == MCS48_W_WRITE) {
        o->db_out = true; o->db = old->data;                      /* held t past /WR (tWD) */
    } else if (m->bus_out) {
        o->db_out = true; o->db = m->bus;
    }

    /* port 1: 0s pulled down hard, 1s held by the weak pull-up, the strong one after a write */
    uint8_t pulse1 = m->pulse_states ? m->pulse1 : 0, pulse2 = m->pulse_states ? m->pulse2 : 0;
    o->p1 = m->p1;
    o->p1_strong = (uint8_t)(~m->p1 | pulse1);
    /* port 2, with PC8-11 on P20-P23 in an external fetch and the 8243's nibbles */
    o->p2 = m->p2;
    o->p2_strong = (uint8_t)(~m->p2 | pulse2);
    uint8_t lo = 0;
    bool lo_set = false, lo_off = false;
    if (m->stopped) { lo = (uint8_t)(w->addr >> 8 & 0x0F); lo_set = true; }
    else if (addr_ext && (c < 6 || c >= 15)) { lo = (uint8_t)(w->addr >> 8 & 0x0F); lo_set = true; }
    else if (c >= 12 && c < 15 && old->kind == MCS48_W_EXP && !old->exp_read) { lo = old->data; lo_set = true; }
    else if (w->kind == MCS48_W_EXP) {
        if (c >= 12 && c < 29) { lo = w->nibble; lo_set = true; }            /* 6t-14.5t */
        else if (w->exp_read) lo_off = true;                                 /* the 8243 drives */
        else { lo = w->data; lo_set = true; }                                /* 14.5t-22.5t */
    }
    if (lo_set) {
        o->p2 = (uint8_t)((o->p2 & 0xF0) | lo);
        o->p2_strong |= 0x0F;
    } else if (lo_off) {
        o->p2_off = 0x0F;
        o->p2_strong &= 0xF0;
    }

    /* T0: CLK = XTAL/3, high in the middle period of each state (UM 2-10, measured on the figure) */
    o->t0_out = m->clk_out;
    o->t0 = m->clk_out && (h == 3 || h == 4);
}
