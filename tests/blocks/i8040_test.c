/* i8040_test.c - the MCS-48 block at its pins.
 *
 * A mini board after the XF551's (drives/XF551-PLAN.md 1.2): an 8040 clocked on XTAL1 at
 * 8.333 MHz with EA high, the 74LS373 block latching DB0-DB7 on ALE (its /OE grounded), a 2764
 * EPROM (the test's own: /CE and A12 grounded, /OE on /PSEN, A0-A7 from the latch, A8-A11 from
 * P20-P23) holding a small program, and a register on /RD and /WR standing for the FDC. The
 * program is fetched at pin level through the latch; the order of the fetch addresses, the
 * register's write and read back, port 1's pins, the interrupt on /INT and ALE's period (15
 * oscillator periods, 555.6 kHz) are checked. Then the block's own parts: power and VDD, reset,
 * the quasi-bidirectional port pins, CLK on T0, the "type" and "rom" parameters and an 8050
 * running its mask ROM with EA low (no /PSEN). Expected values are the manuals' (see
 * mcs48_test.c). */
#define _POSIX_C_SOURCE 200809L         /* mkstemp, fdopen under -std=c11 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "blocks/i8040/i8040.h"
#include "blocks/sn74373/sn74373.h"
#include "links/chip_pins.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
#define CHECKV(a, b) do { checks++; long _a = (long)(a), _b = (long)(b); \
    if (_a != _b) { printf("FAIL %s:%d %s = %ld (0x%lX), expected %ld (0x%lX)\n", __FILE__, __LINE__, #a, _a, _a, _b, _b); fails++; } } while (0)

/* ------------------------------------------------------------------ the mini board's nets */

#define MAXM 4
typedef struct { port_t *p[MAXM]; int pin[MAXM]; int n; drive_t ext, level; } net_t;
static net_t nets[64];
static int nnets;

static int net(drive_t ext) { nets[nnets].ext = ext; nets[nnets].n = 0; return nnets++; }
static void join(int n, block_t *b, int pin) { net_t *x = &nets[n]; x->p[x->n] = &b->ports[0]; x->pin[x->n++] = pin; }
static bool lv(int n) { return DRV_LEVEL(nets[n].level); }

static block_t *cpu, *latch;
static int n_vcc, n_gnd, n_vdd, n_x1, n_reset, n_ss, n_int, n_ea, n_rd, n_psen, n_wr, n_ale, n_prog, n_t0, n_t1;
static int n_db[8], n_q[8], n_p1[8], n_p2[8];
static uint8_t eprom[8192];
static uint8_t reg, reg_writes, reg_addr;
static bool wr_was;
static drive_t p1_ext[8];                     /* what the outside puts on P10-P17 */

/* The EPROM and the register, from the nets' levels. */
static void devices(void) {
    unsigned a = 0;
    for (int i = 0; i < 8; i++) a |= (unsigned)lv(n_q[i]) << i;
    for (int i = 0; i < 4; i++) a |= (unsigned)lv(n_p2[i]) << (8 + i);     /* A12 grounded */
    bool oe = !lv(n_psen), rd = !lv(n_rd), wr = !lv(n_wr);
    uint8_t db = 0;
    for (int i = 0; i < 8; i++) db |= (uint8_t)(lv(n_db[i]) << i);
    if (wr_was && !wr) { reg = db; reg_writes++; reg_addr = (uint8_t)a; }  /* taken as /WR rises */
    wr_was = wr;
    for (int i = 0; i < 8; i++) {
        drive_t d = DRV_Z;
        if (oe) d = DRV_BIT(eprom[a] >> i & 1);
        if (rd) d = drive_join(d, DRV_BIT(reg >> i & 1));
        nets[n_db[i]].ext = d;
        nets[n_p1[i]].ext = p1_ext[i];
    }
}

static void settle_all(void) {
    for (int it = 0; it < 30; it++) {
        devices();
        bool changed = false;
        for (int n = 0; n < nnets; n++) {
            drive_t d = nets[n].ext;
            for (int k = 0; k < nets[n].n; k++) d = drive_join(d, nets[n].p[k]->out[nets[n].pin[k]]);
            if (d != nets[n].level) changed = true;
            nets[n].level = d;
            for (int k = 0; k < nets[n].n; k++) nets[n].p[k]->in[nets[n].pin[k]] = d;
        }
        cpu->cls->settle(cpu);
        latch->cls->settle(latch);
        if (!changed && it > 0) return;
    }
    printf("  the board does not settle\n");
    fails++;
}

/* ------------------------------------------------------------------ time and records */

#define HALF_PS 60000ull                      /* half of 120 ns: 8.333 MHz */
static bool x1;
static uint64_t edges;
static uint64_t ale_rises[64];
static int nale;
static uint16_t fetches[256];
static int nfetch;
static bool ale_was, psen_was = true;
static uint8_t p1_seen[64];
static int np1;

static void x1_edge(void) {
    x1 = !x1;
    nets[n_x1].ext = DRV_BIT(x1);
    settle_all();
    edges++;
    bool ale = lv(n_ale), psen = lv(n_psen);
    if (ale && !ale_was && nale < 64) ale_rises[nale++] = edges;
    if (!psen && psen_was && nfetch < 256) {
        unsigned a = 0;
        for (int i = 0; i < 8; i++) a |= (unsigned)lv(n_q[i]) << i;
        for (int i = 0; i < 4; i++) a |= (unsigned)lv(n_p2[i]) << (8 + i);
        fetches[nfetch++] = (uint16_t)a;
    }
    ale_was = ale; psen_was = psen;
    uint8_t p1 = 0;
    for (int i = 0; i < 8; i++) p1 |= (uint8_t)(lv(n_p1[i]) << i);
    if (np1 == 0 || (p1 != p1_seen[np1 - 1] && np1 < 64)) p1_seen[np1++] = p1;
}

static void cycles(int n) { for (int i = 0; i < n * 30; i++) x1_edge(); }

static void build(void) {
    nnets = 0;
    cpu = i8040_create();
    latch = sn74373_create();
    n_vcc = net(DRIVE(S_SUPPLY, 1)); n_gnd = net(DRIVE(S_SUPPLY, 0)); n_vdd = net(DRIVE(S_SUPPLY, 1));
    join(n_vcc, cpu, I8040_P_VCC); join(n_vcc, latch, 20);
    join(n_vdd, cpu, I8040_P_VDD);
    join(n_gnd, cpu, I8040_P_VSS); join(n_gnd, latch, 10); join(n_gnd, latch, 1);   /* 373 /OE grounded */
    n_x1 = net(DRV_LO); join(n_x1, cpu, I8040_P_XTAL1);
    n_reset = net(DRV_LO); join(n_reset, cpu, I8040_P_RESET);
    n_ss = net(DRV_PULLUP); join(n_ss, cpu, I8040_P_SS);            /* R6 to VCC */
    n_int = net(DRV_PULLUP); join(n_int, cpu, I8040_P_INT);         /* R4 */
    n_ea = net(DRIVE(S_SUPPLY, 1)); join(n_ea, cpu, I8040_P_EA);    /* EA to VCC for the 8040 */
    n_t0 = net(DRV_PULLUP); join(n_t0, cpu, I8040_P_T0);            /* R5 */
    n_t1 = net(DRV_HI); join(n_t1, cpu, I8040_P_T1);
    n_rd = net(DRV_Z); join(n_rd, cpu, I8040_P_RD);
    n_wr = net(DRV_Z); join(n_wr, cpu, I8040_P_WR);
    n_psen = net(DRV_Z); join(n_psen, cpu, I8040_P_PSEN);
    n_prog = net(DRV_Z); join(n_prog, cpu, I8040_P_PROG);
    n_ale = net(DRV_Z); join(n_ale, cpu, I8040_P_ALE); join(n_ale, latch, 11);
    static const int d[8] = { 3, 4, 7, 8, 13, 14, 17, 18 }, q[8] = { 2, 5, 6, 9, 12, 15, 16, 19 };
    for (int i = 0; i < 8; i++) {
        n_db[i] = net(DRV_Z); join(n_db[i], cpu, i8040_port_pin(0, i)); join(n_db[i], latch, d[i]);
        n_q[i] = net(DRV_Z); join(n_q[i], latch, q[i]);
        n_p1[i] = net(DRV_Z); join(n_p1[i], cpu, i8040_port_pin(1, i));
        n_p2[i] = net(DRV_Z); join(n_p2[i], cpu, i8040_port_pin(2, i));
        p1_ext[i] = DRV_Z;
    }
    nets[n_p2[6]].ext = DRV_PULLUP; nets[n_p2[7]].ext = DRV_PULLUP;   /* S2 drive switches, R25 R21 */
    x1 = false; edges = 0; nale = nfetch = np1 = 0;
    ale_was = false; psen_was = true; wr_was = false; reg = 0; reg_writes = 0;
    for (int n = 0; n < nnets; n++) nets[n].level = DRV_Z;
    settle_all();
    reg = 0; reg_writes = 0;                  /* /WR's first rise is the power coming up */
}

static void teardown(void) {
    cpu->cls->destroy(cpu);
    latch->cls->destroy(latch);
}

/* ------------------------------------------------------------------ the program from the EPROM */

static void xf551_board(void) {
    memset(eprom, 0xFF, sizeof eprom);
    static const struct { uint16_t at; uint8_t b[4]; int n; } prog[] = {
        { 0x000, { 0x04, 0x10 }, 2 },                       /* JMP 010 */
        { 0x003, { 0x24, 0x40 }, 2 },                       /* JMP 140: /INT */
        { 0x010, { 0x23, 0xA5 }, 2 },                       /* MOV A,#A5 */
        { 0x012, { 0xB8, 0x07 }, 2 },                       /* MOV R0,#07 */
        { 0x014, { 0x90 }, 1 },                             /* MOVX @R0,A */
        { 0x015, { 0x27 }, 1 },                             /* CLR A */
        { 0x016, { 0x80 }, 1 },                             /* MOVX A,@R0 */
        { 0x017, { 0x39 }, 1 },                             /* OUTL P1,A */
        { 0x018, { 0x54, 0x00 }, 2 },                       /* CALL 200 */
        { 0x01A, { 0x39 }, 1 },                             /* OUTL P1,A */
        { 0x01B, { 0x05 }, 1 },                             /* EN I */
        { 0x01C, { 0x44, 0x20 }, 2 },                       /* JMP 220 */
        { 0x200, { 0x23, 0x5A }, 2 },                       /* MOV A,#5A */
        { 0x202, { 0x83 }, 1 },                             /* RET */
        { 0x220, { 0x17 }, 1 },                             /* INC A */
        { 0x221, { 0x39 }, 1 },                             /* OUTL P1,A */
        { 0x222, { 0x44, 0x20 }, 2 },                       /* JMP 220 */
        { 0x140, { 0x23, 0xEE }, 2 },                       /* MOV A,#EE */
        { 0x142, { 0x39 }, 1 },                             /* OUTL P1,A */
        { 0x143, { 0x24, 0x43 }, 2 },                       /* JMP 143 */
    };
    for (size_t i = 0; i < sizeof prog / sizeof prog[0]; i++) memcpy(&eprom[prog[i].at], prog[i].b, (size_t)prog[i].n);
    build();
    CHECKV(i8040_block_cpu(cpu)->type, MCS48_8040);
    cycles(10);                                             /* /RESET held low */
    /* HB 12-10: ALE, and /PSEN with EA high, run in reset */
    CHECK(nale >= 9);
    CHECK(nfetch >= 9);
    for (int i = 0; i < nfetch; i++) CHECKV(fetches[i], 0x000);
    for (int i = 0; i < 8; i++) CHECK(lv(n_p1[i]));          /* ports in input mode: pulled up */
    for (int i = 0; i < 8; i++) CHECKV(cpu->ports[0].out[i8040_port_pin(1, i)], DRV_PULLUP);
    nfetch = 0; nale = 0; np1 = 0;
    nets[n_reset].ext = DRV_HI;
    cycles(70);
    /* ALE every 15 oscillator periods: 1.8 us, 555.6 kHz at 8.333 MHz */
    for (int i = 1; i < nale; i++) CHECKV(ale_rises[i] - ale_rises[i - 1], 30);
    double period_ps = (double)(ale_rises[nale - 1] - ale_rises[0]) * HALF_PS / (nale - 1);
    double khz = 1e9 / period_ps;
    CHECK(khz > 555.5 && khz < 555.6);
    /* the fetches, in order, after the dummy ones of reset (at 000) */
    static const uint16_t expect[] = {
        0x000, 0x001, 0x010, 0x011, 0x012, 0x013, 0x014, 0x015, 0x016, 0x017, 0x018, 0x019,
        0x200, 0x201, 0x202, 0x01A, 0x01B, 0x01C, 0x01D, 0x220, 0x221, 0x222, 0x223, 0x220, 0x221,
    };
    int start = 0;
    while (start + 1 < nfetch && fetches[start + 1] == 0x000) start++;
    int ne = (int)(sizeof expect / sizeof expect[0]);
    CHECK(nfetch - start >= ne);
    for (int i = 0; i < ne && start + i < nfetch; i++) {
        if (fetches[start + i] != expect[i]) printf("  fetch %d: %03X, expected %03X\n", i, fetches[start + i], expect[i]);
        CHECKV(fetches[start + i], expect[i]);
    }
    /* the register: written once with A5 at address 07, read back, out on P1; then 5A from the
     * subroutine; then counting */
    CHECKV(reg_writes, 1);
    CHECKV(reg, 0xA5);
    CHECKV(reg_addr, 0x07);
    int i5a = -1, ia5 = -1;
    for (int i = 0; i < np1; i++) { if (p1_seen[i] == 0xA5 && ia5 < 0) ia5 = i; if (p1_seen[i] == 0x5A && i5a < 0) i5a = i; }
    CHECK(ia5 >= 0 && i5a > ia5);
    CHECK(i5a + 2 < np1 && p1_seen[i5a + 1] == 0x5B && p1_seen[i5a + 2] == 0x5C);
    /* /INT low (the XF551's COMMAND): the next fetch after the CALL is at 003 */
    nfetch = 0;
    nets[n_int].ext = DRV_LO;
    cycles(12);
    nets[n_int].ext = DRV_PULLUP;
    bool at3 = false;
    for (int i = 0; i + 1 < nfetch; i++) if (fetches[i] == 0x003 && fetches[i + 1] == 0x004) at3 = true;
    CHECK(at3);
    cycles(10);
    uint8_t p1 = 0;
    for (int i = 0; i < 8; i++) p1 |= (uint8_t)(lv(n_p1[i]) << i);
    CHECKV(p1, 0xEE);
    CHECK(i8040_block_cpu(cpu)->in_progress);
    /* the stack holds the interrupted PC in RAM 8/9 (bank-free, UM 2-5) */
    const mcs48_t *m = i8040_block_cpu(cpu);
    uint16_t ret = (uint16_t)(m->ram[8] | (m->ram[9] & 0x0F) << 8);
    CHECK(ret >= 0x220 && ret <= 0x223);
    /* EA low on an 8040: it has no ROM, it still fetches from outside (see mcs48.h) */
    teardown();
}

/* ------------------------------------------------------------------ the block's own parts */

static drive_t pin_out(int pin) { return cpu->ports[0].out[pin]; }

static void block_parts(void) {
    /* an 8050 with its mask ROM from a file: EA low, so no /PSEN */
    memset(eprom, 0xFF, sizeof eprom);
    build();
    CHECK(block_set(cpu, "type", "8051") != NULL);
    CHECK(block_set(cpu, "rom", "/nonexistent/rom.bin") != NULL);
    uint8_t rom[4096];
    CHECK(i8040_block_load_rom(cpu, rom, sizeof rom) != NULL);      /* the 8040 has no ROM */
    CHECK(block_set(cpu, "type", "8050AH") == NULL);
    CHECK(strcmp(cpu->name, "8050") == 0);
    memset(rom, 0, sizeof rom);
    static const uint8_t prog[] = { 0x23, 0x0F, 0x39, 0x75, 0x09, 0xAA, 0x04, 0x07 };  /* MOV A,#0F; OUTL P1,A; ENT0 CLK; IN A,P1; MOV R2,A; JMP 7 */
    memcpy(rom, prog, sizeof prog);
    char path[] = "/tmp/i8040_test_romXXXXXX";
    int fd = mkstemp(path);
    CHECK(fd >= 0);
    FILE *f = fdopen(fd, "wb");
    fwrite(rom, 1, 100, f);
    fclose(f);
    CHECK(block_set(cpu, "rom", path) != NULL);                     /* 100 bytes: the wrong size */
    f = fopen(path, "wb");
    fwrite(rom, 1, sizeof rom, f);
    fclose(f);
    CHECK(block_set(cpu, "rom", path) == NULL);
    remove(path);
    nets[n_ea].ext = DRIVE(S_SUPPLY, 0);
    p1_ext[0] = DRV_LO;                                             /* the outside holds P10 low */
    settle_all();
    cycles(4);
    nets[n_reset].ext = DRV_HI;
    nfetch = 0; nale = 0;
    /* OUTL P1,A writes at the end of cycle 1's S5: watch the pins state by state */
    int pulse_states = 0, weak_after = 0;
    for (int i = 0; i < 12 * 30; i++) {
        x1_edge();
        drive_t d = pin_out(i8040_port_pin(1, 1));
        if (d == DRV_HI) pulse_states++;
        if (d == DRV_PULLUP && pulse_states) weak_after++;
    }
    CHECKV(nfetch, 0);                                              /* internal ROM: no /PSEN */
    CHECK(nale >= 11);
    CHECKV(pulse_states, 6);                                        /* the strong pull-up: one state */
    CHECK(weak_after > 0);
    CHECKV(pin_out(i8040_port_pin(1, 4)), DRV_LO);                  /* a 0: driven hard */
    CHECKV(i8040_block_cpu(cpu)->ram[2], 0x0E);                     /* IN A,P1 saw P10 held low */
    /* CLK on T0: XTAL/3, a rise every 6 edges of XTAL1 */
    int rises = 0;
    bool was = lv(n_t0);
    uint64_t first = 0, last = 0;
    for (int i = 0; i < 60; i++) {
        x1_edge();
        bool t0 = lv(n_t0);
        if (t0 && !was) { if (!first) first = edges; last = edges; rises++; }
        was = t0;
    }
    CHECKV(rises, 10);
    CHECKV(last - first, 54);
    /* EA high on the 8050 sends every fetch outside (UM 2-14) */
    nets[n_ea].ext = DRIVE(S_SUPPLY, 1);
    nfetch = 0;
    cycles(6);
    CHECK(nfetch >= 3);
    nets[n_ea].ext = DRIVE(S_SUPPLY, 0);
    /* power: no VCC, nothing driven; VDD held keeps the RAM (UM 2-13), VDD gone loses it */
    nets[n_reset].ext = DRV_LO;
    cycles(2);
    nets[n_vcc].ext = DRV_Z;
    settle_all();
    for (int pin = 1; pin <= 40; pin++) CHECKV(pin_out(pin), DRV_Z);
    nets[n_vcc].ext = DRIVE(S_SUPPLY, 1);
    settle_all();
    CHECKV(i8040_block_cpu(cpu)->ram[2], 0x0E);
    CHECKV(i8040_block_cpu(cpu)->rom[0], 0x23);                     /* the mask ROM stays */
    nets[n_vcc].ext = DRV_Z; nets[n_vdd].ext = DRV_Z;
    settle_all();
    nets[n_vcc].ext = DRIVE(S_SUPPLY, 1); nets[n_vdd].ext = DRIVE(S_SUPPLY, 1);
    settle_all();
    CHECKV(i8040_block_cpu(cpu)->ram[2], 0x00);
    CHECKV(i8040_block_cpu(cpu)->rom[0], 0x23);
    teardown();
}

int main(void) {
    xf551_board();
    block_parts();
    printf("%s  i8040: %d checks, %d failed\n", fails ? "FAIL" : "PASS", checks, fails);
    return fails != 0;
}
