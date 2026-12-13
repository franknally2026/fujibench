/* paths_test.c - things a program must see the same on the fast path and at pin level, on the
 * 800XL and the 130XE, checked with two small programs made here:
 *
 *  - a 64K cartridge of the Diamond kind (8K banks chosen by a write to $D5D0-$D5D7) whose code,
 *    copied to RAM, switches banks and reads back a byte that names the bank, with the next
 *    instruction's address following each access on the bus; it then reads the joystick port,
 *    which with nothing plugged in reads $FF through the PIA's own pull-ups;
 *  - a binary file that loads a piece under the BASIC ROM and whose INIT routine fills the bottom
 *    of the stack page, as loaders of banked programs do, before the rest of the file loads.
 *
 * Also the color of the border beside a high-resolution line, straight from the GTIA. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "blocks/atari800/atari800.h"
#include "bench_cart.h"
#include "blocks/cart/cart.h"
#include "gtia.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static char tmpdir[64];
static const char *tmp_file(const char *name, const uint8_t *data, size_t n) {
    static char path[128];
    snprintf(path, sizeof path, "%s/%s", tmpdir, name);
    FILE *f = fopen(path, "wb");
    if (!f || fwrite(data, 1, n, f) != n) { printf("FAIL cannot write %s\n", path); exit(1); }
    fclose(f);
    return path;
}

/* The cartridge's routine, run from $0600 once $0690 is set. */
static const uint8_t ROUTINE[] = {
    0xAD, 0x90, 0x06,       /* 0600 LDA $0690   wait for the go */
    0xF0, 0xFB,             /* 0603 BEQ $0600 */
    0x8D, 0xD5, 0xD5,       /* 0605 STA $D5D5   bank 2 */
    0xAD, 0x10, 0xA0,       /* 0608 LDA $A010 */
    0x8D, 0x80, 0x06,       /* 060B STA $0680 */
    0x8D, 0xD0, 0xD5,       /* 060E STA $D5D0   bank 7 */
    0xAD, 0x10, 0xA0,       /* 0611 LDA $A010 */
    0x8D, 0x81, 0x06,       /* 0614 STA $0681 */
    0xAD, 0xD2, 0xD5,       /* 0617 LDA $D5D2   a read selects nothing */
    0xAD, 0x10, 0xA0,       /* 061A LDA $A010 */
    0x8D, 0x82, 0x06,       /* 061D STA $0682 */
    0xAD, 0x00, 0xD3,       /* 0620 LDA PORTA */
    0x8D, 0x83, 0x06,       /* 0623 STA $0683 */
    0x8D, 0xD4, 0xD5,       /* 0626 STA $D5D4   bank 3 */
    0xAD, 0x10, 0xA0,       /* 0629 LDA $A010 */
    0x8D, 0x84, 0x06,       /* 062C STA $0684 */
    0xA9, 0xA5,             /* 062F LDA #$A5 */
    0x8D, 0x85, 0x06,       /* 0631 STA $0685   done */
    0x4C, 0x34, 0x06,       /* 0634 JMP $0634 */
};

/* A second cartridge, of the kind whose banks are chosen by the address of ANY access to
 * $D500-$D51F, reads included (MaxFlash 128K; $D510-$D51F switch it off). Its routine runs
 * from $0510 and reads PORTA: the opcode fetch that follows is at $0518, an address that has
 * the control page's A8-A10. The board decodes the page from those lines and from an I/O select
 * made of the upper ones, so a new address appearing before PHI2 has fallen would look, for a
 * moment, like a read of $D518 and switch the cartridge off. */
static const uint8_t ROUTINE2[] = {
    0xAD, 0x90, 0x06,       /* 0510 LDA $0690   wait for the go */
    0xF0, 0xFB,             /* 0513 BEQ $0510 */
    0xAD, 0x00, 0xD3,       /* 0515 LDA PORTA */
    0xAD, 0x10, 0xA0,       /* 0518 LDA $A010 */
    0x8D, 0x80, 0x06,       /* 051B STA $0680   still bank 0 */
    0x8D, 0x03, 0xD5,       /* 051E STA $D503   bank 3 */
    0xAD, 0x10, 0xA0,       /* 0521 LDA $A010 */
    0x8D, 0x81, 0x06,       /* 0524 STA $0681 */
    0xA9, 0xA5,             /* 0527 LDA #$A5 */
    0x8D, 0x85, 0x06,       /* 0529 STA $0685   done */
    0x4C, 0x2C, 0x05,       /* 052C JMP $052C */
};

/* Every bank holds the same start code, which copies `routine` to `dest` and jumps there, and
 * at $A010 a byte that names the bank (`mark` + bank). */
static const char *make_cart(int car_type, int banks, const uint8_t *routine, int len, uint16_t dest, uint8_t mark) {
    static uint8_t car[16 + 0x20000];
    memset(car, 0xFF, sizeof car);
    memset(car, 0, 16);
    memcpy(car, "CART", 4);
    car[7] = (uint8_t)car_type;
    for (int bank = 0; bank < banks; bank++) {
        uint8_t *b = car + 16 + bank * 0x2000;
        const uint8_t start[] = {
            0xA2, (uint8_t)(len - 1),                               /* A000 LDX #n-1 */
            0xBD, 0x20, 0xA0,                                       /* A002 LDA $A020,X */
            0x9D, (uint8_t)dest, (uint8_t)(dest >> 8),              /* A005 STA dest,X */
            0xCA,                                                   /* A008 DEX */
            0x10, 0xF7,                                             /* A009 BPL $A002 */
            0x4C, (uint8_t)dest, (uint8_t)(dest >> 8),              /* A00B JMP dest */
        };
        memcpy(b, start, sizeof start);
        b[0x10] = (uint8_t)(mark + bank);
        b[0x1F] = 0x60;                             /* RTS: the init routine */
        memcpy(b + 0x20, routine, (size_t)len);
        b[0x1FFA] = 0x00; b[0x1FFB] = 0xA0;         /* start $A000 */
        b[0x1FFC] = 0x00;                           /* a cartridge is present */
        b[0x1FFD] = 0x04;                           /* start it, no disk boot */
        b[0x1FFE] = 0x1F; b[0x1FFF] = 0xA0;         /* init $A01F */
    }
    return tmp_file("banks.car", car, 16 + (size_t)banks * 0x2000);
}

static void cart_case(bool xe, bool fast, bool by_read) {
    char msg[300], what[64];
    snprintf(what, sizeof what, "%s, %s", xe ? "130XE" : "800XL", fast ? "fast path" : "pin level");
    atari800_t *a = xe ? atari800_create_xe(true) : atari800_create_xl(true);
    const char *car = by_read ? make_cart(41, 16, ROUTINE2, sizeof ROUTINE2, 0x0510, 0x40)
                              : make_cart(10, 8, ROUTINE, sizeof ROUTINE, 0x0600, 0);
    if (!bench_cart_push_file(a, car, msg, sizeof msg)) { printf("FAIL %s: %s\n", what, msg); fails++; return; }
    atari800_power_on(a);
    for (int f = 0; f < 200; f++) atari800_run(a, ATARI_CYCLES_PER_FRAME);    /* the OS starts the cartridge */
    a->fast_enabled = fast;
    atari800_run(a, 2000);
    atari800_dram_poke(a, 0x0690, 1);
    atari800_run(a, 3000);
    uint8_t got[6];
    for (int i = 0; i < 6; i++) got[i] = atari800_dram_peek(a, (uint16_t)(0x0680 + i));
    static const uint8_t want[6] = { 2, 7, 7, 0xFF, 3, 0xA5 };
    if (by_read) {
        if (got[0] != 0x40 || got[1] != 0x43 || got[5] != 0xA5) {
            printf("FAIL %s, banks by any access: read %02X then %02X, end mark %02X; wanted 40 43, A5\n",
                   what, got[0], got[1], got[5]);
            fails++;
        }
    } else if (memcmp(got, want, 6)) {
        printf("FAIL %s: banks read %02X %02X %02X, PORTA %02X, bank %02X, end mark %02X; wanted 02 07 07, FF, 03, A5\n",
               what, got[0], got[1], got[2], got[3], got[4], got[5]);
        fails++;
    }
    bench_cart_pull(a);             /* the bench has one cartridge: take it out before the computer goes */
    atari800_destroy(a);
}

/* The fast path reads a cartridge a page at a time through the slot's pins. Those pins may still
 * show the last cycle made at pin level; here they are left as after a read of the other half
 * (its select low), and a page of each half must still come back as the image has it. Done for
 * a plain 16K cartridge and for a banked one with a window in each half (MegaCart, 32K). */
static void slot_case(bool banked) {
    static uint8_t car[16 + 0x8000];
    size_t size = banked ? 0x8000 : 0x4000;
    memset(car, 0, 16);
    memcpy(car, "CART", 4);
    car[7] = banked ? 27 : 2;
    uint8_t *rom = car + 16;
    for (size_t i = 0; i < size; i++) rom[i] = (uint8_t)((i * 5) ^ (i >> 7) ^ (i >> 13));
    for (size_t top = 0x4000; top <= size; top += 0x4000) rom[top - 4] = 0xFF;    /* $BFFC: the OS starts nothing */
    char msg[300];
    atari800_t *a = atari800_create_xl(true);
    if (!bench_cart_push_file(a, tmp_file("banks.car", car, 16 + size), msg, sizeof msg)) {
        printf("FAIL slot pages: %s\n", msg); fails++; return;
    }
    atari800_power_on(a);
    for (int f = 0; f < 30; f++) atari800_run(a, ATARI_CYCLES_PER_FRAME);
    port_t *slot = atari800_cart_port(a, 0);
    static const struct { uint16_t at; int stale; } pages[] = {
        { 0x9300, CARTP_S5 }, { 0xB300, CARTP_S4 }, { 0x8D00, CARTP_S5 }, { 0xAD00, CARTP_S4 },
    };
    for (unsigned k = 0; k < sizeof pages / sizeof pages[0]; k++) {
        slot->out[pages[k].stale] = DRV_LO;
        int bad = 0;
        for (unsigned i = 0; i < 256; i++) {
            uint8_t v = 0;
            uint16_t ad = (uint16_t)(pages[k].at + i);
            if (!atari800_cart_peek(a, ad, &v) || v != rom[ad - 0x8000]) bad++;
        }
        if (bad) {
            printf("FAIL %s cartridge: %d bytes of page $%04X read wrong with the other half's select left low\n",
                   banked ? "banked" : "16K", bad, pages[k].at);
            fails++;
        }
    }
    bench_cart_pull(a);
    atari800_destroy(a);
}

static void put_seg(uint8_t **p, uint16_t at, const uint8_t *d, uint16_t n) {
    uint8_t *q = *p;
    *q++ = (uint8_t)at; *q++ = (uint8_t)(at >> 8);
    *q++ = (uint8_t)(at + n - 1); *q++ = (uint8_t)((at + n - 1) >> 8);
    memcpy(q, d, n);
    *p = q + n;
}

static void xex_case(bool xe) {
    static const uint8_t init[] = {
        0xA2, 0x7F,             /* 2000 LDX #$7F */
        0xA9, 0xEE,             /* 2002 LDA #$EE */
        0x9D, 0x00, 0x01,       /* 2004 STA $0100,X */
        0xCA,                   /* 2007 DEX */
        0x10, 0xFA,             /* 2008 BPL $2004 */
        0x60,                   /* 200A RTS */
    };
    static const uint8_t initad[] = { 0x00, 0x20 }, runad[] = { 0x00, 0x21 };
    static const uint8_t under[] = { 0xDE, 0xAD, 0xBE, 0xEF };
    static const uint8_t prog[] = {
        0xAD, 0x00, 0xA0,       /* 2100 LDA $A000 */
        0x8D, 0x80, 0x06,       /* 2103 STA $0680 */
        0xAD, 0x03, 0xA0,       /* 2106 LDA $A003 */
        0x8D, 0x81, 0x06,       /* 2109 STA $0681 */
        0xAD, 0x00, 0x50,       /* 210C LDA $5000 */
        0x8D, 0x82, 0x06,       /* 210F STA $0682 */
        0xA9, 0xA5,             /* 2112 LDA #$A5 */
        0x8D, 0x83, 0x06,       /* 2114 STA $0683 */
        0x4C, 0x17, 0x21,       /* 2117 JMP $2117 */
    };
    uint8_t xex[256], *p = xex;
    *p++ = 0xFF; *p++ = 0xFF;
    put_seg(&p, 0x2000, init, sizeof init);
    put_seg(&p, 0x02E2, initad, 2);
    put_seg(&p, 0xA000, under, sizeof under);       /* under the BASIC ROM */
    put_seg(&p, 0x5000, under + 1, 1);              /* where the self-test ROM can sit */
    put_seg(&p, 0x2100, prog, sizeof prog);
    put_seg(&p, 0x02E0, runad, 2);
    const char *path = tmp_file("under.xex", xex, (size_t)(p - xex));

    char msg[300];
    atari800_t *a = xe ? atari800_create_xe(true) : atari800_create_xl(true);
    atari800_power_on(a);
    for (int f = 0; f < 300; f++) atari800_run(a, ATARI_CYCLES_PER_FRAME);    /* BASIC is at Ready */
    if (!atari800_load_file(a, path, true, msg, sizeof msg)) { printf("FAIL %s\n", msg); fails++; }
    for (int f = 0; f < 20; f++) atari800_run(a, ATARI_CYCLES_PER_FRAME);
    uint8_t got[4];
    for (int i = 0; i < 4; i++) got[i] = atari800_dram_peek(a, (uint16_t)(0x0680 + i));
    static const uint8_t want[4] = { 0xDE, 0xEF, 0xAD, 0xA5 };
    if (memcmp(got, want, 4)) {
        printf("FAIL binary load on the %s: program read %02X %02X %02X, end mark %02X; wanted DE EF AD, A5\n",
               xe ? "130XE" : "800XL", got[0], got[1], got[2], got[3]);
        fails++;
    }
    atari800_destroy(a);
}

/* A high-resolution line: the playfield's background is COLPF2, the border beside it COLBK. */
static void border_case(void) {
    gtia_t g;
    gtia_init(&g);
    gtia_write(&g, 0x17, 0x0E);     /* COLPF1 */
    gtia_write(&g, 0x18, 0x94);     /* COLPF2 */
    gtia_write(&g, 0x1A, 0x00);     /* COLBK */
    /* GTIA sends each color clock's color on the clock after it (GTIA_PIPE), so every call
     * returns the clock given to the call before. */
    gtia_cycle(&g, 3, 100, 0);                    /* horizontal blank, high resolution next */
    gtia_cycle(&g, 0, 100, 40);
    uint16_t border = gtia_cycle(&g, 4, 100, 60);    /* clock 40 */
    uint16_t field = gtia_cycle(&g, 7, 100, 61);     /* clock 60 */
    uint16_t lit = gtia_cycle(&g, 0, 100, 62);       /* clock 61 */
    CHECK((border & 0xFF) == 0x00 && (border >> 8) == 0x00);
    CHECK((field & 0xFF) == 0x94 && (field >> 8) == 0x94);
    CHECK((lit & 0xFF) == 0x9E && (lit >> 8) == 0x9E);
}

int main(void) {
    snprintf(tmpdir, sizeof tmpdir, "/tmp/fujibench-paths.XXXXXX");
    if (!mkdtemp(tmpdir)) { printf("FAIL no temporary folder\n"); return 1; }
    border_case();
    slot_case(false);
    slot_case(true);
    for (int xe = 0; xe < 2; xe++) {
        for (int by_read = 0; by_read < 2; by_read++) {
            cart_case(xe, true, by_read);
            cart_case(xe, false, by_read);
        }
        xex_case(xe);
    }
    char path[128];
    snprintf(path, sizeof path, "%s/banks.car", tmpdir); unlink(path);
    snprintf(path, sizeof path, "%s/under.xex", tmpdir); unlink(path);
    rmdir(tmpdir);
    if (!fails) printf("ok: bank switching, the joystick port, binary loads and the border agree on both paths\n");
    return fails ? 1 : 0;
}
