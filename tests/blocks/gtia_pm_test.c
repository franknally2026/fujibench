/* Players and missiles over GTIA's own modes (9, 10, 11), the chip alone. AN0..AN2 symbols for one
 * mode F line of GTIA pixels go in a color clock at a time, with four players and a missile placed
 * as in a probe program, and every color clock from 44 to 211 must come out as Altirra 4.x showed
 * that program's line (its NTSC screenshot read through its own palette, where all 256 colors differ). The rows below were taken
 * that way for PRIOR $41, $50, $81, $84, $C1 and $D0: players over or under the playfield, the
 * fifth player, and the luminance (9) or hue (11) ORed into the background where no player is.
 * Collisions: in 9 and 11 the playfield is off, so only player-player hits register; in 10 the
 * playfield colors do (P1 over PF1-PF3 gives P1PF $0E), as Altirra read them. */
#include <stdio.h>
#include <string.h>
#include "chips/gtia.h"

static const uint8_t regs[27] = {
    0x31, 0x36, 0x3D, 0x3E,  0x44, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  0x00,  /* HPOS, SIZE */
    0x80, 0xF0, 0xC0, 0x80,  0x03,                                                    /* GRAFP0-3, GRAFM */
    0x46, 0xC8, 0x76, 0x3A,  0x24, 0x0E, 0x94, 0xD6,  0x02,                           /* COLPM, COLPF, COLBK */
};
static const uint8_t scr[40] = {
    0x84, 0x56, 0x78, 0x12, 0x30, 0x8C, 0x47, 0x5A, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
    0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF,
    0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0x66,
};
static const struct { uint8_t prior; const char *row; } want[] = {
    { 0x41,
      "020202020A4606060707C8C8C8C80A0A037676020303020246460E0E0606070707070A0A020202020303"
      "03030202020203030303060606060707070706060606070707070A0A0A0A0B0B0B0B0A0A0A0A0B0B0B0B"
      "0E0E0E0E0F0F0F0F0E0E0E0E0F0F0F0F020203030202030306060707060607070A0A0B0B0A0A0B0B0E0E"
      "0F0F0E0E0F0F030302020303020207070606070706060B0B0A0A0B0B0A0A0F0F0E0E0606060602020202"
    },
    { 0x50,
      "020202020A4606060707C8C8C8C80A0A0376760203030202DEDE0E0E0606070707070A0A020202020303"
      "03030202020203030303060606060707070706060606070707070A0A0A0A0B0B0B0B0A0A0A0A0B0B0B0B"
      "0E0E0E0E0F0F0F0F0E0E0E0E0F0F0F0F020203030202030306060707060607070A0A0B0B0A0A0B0B0E0E"
      "0F0F0E0E0F0F030302020303020207070606070706060B0B0A0A0B0B0A0A0F0F0E0E0606060602020202"
    },
    { 0x81,
      "4646464646460224240EC8C8C8C8D60202C8C876763A3A4646460224242424D6D60E0E020246464646C8"
      "C8C8C8767676763A3A3A3A242424240E0E0E0E94949494D6D6D6D6020202020202020202020202020202"
      "02242424240E0E0E0E94949494D6D6D6D64646C8C876763A3A24240E0E9494D6D6020202020202020224"
      "240E0E9494D6D6C8C846463A3A76760E0E2424D6D6949402020202020202020E0E242494949494464646"
    },
    { 0x84,
      "4646464646460224240E0E9494D6D60202C8C876763A3A4646460224242424D6D60E0E020246464646C8"
      "C8C8C8767676763A3A3A3A242424240E0E0E0E94949494D6D6D6D6020202020202020202020202020202"
      "02242424240E0E0E0E94949494D6D6D6D64646C8C876763A3A24240E0E9494D6D6020202020202020224"
      "240E0E9494D6D6C8C846463A3A76760E0E2424D6D6949402020202020202020E0E242494949494464646"
    },
    { 0xC1,
      "00000000824642425252C8C8C8C8828212767622323200004646C2C2424272725252A2A2000000001212"
      "12122222222232323232424242425252525262626262727272728282828292929292A2A2A2A2B2B2B2B2"
      "C2C2C2C2D2D2D2D2E2E2E2E2F2F2F2F20000121222223232424252526262727282829292A2A2B2B2C2C2"
      "D2D2E2E2F2F21212000032322222525242427272626292928282B2B2A2A2D2D2C2C26262626200000000"
    },
    { 0xD0,
      "00000000824642425252C8C8C8C882821276762232320000D6D6C2C2424272725252A2A2000000001212"
      "12122222222232323232424242425252525262626262727272728282828292929292A2A2A2A2B2B2B2B2"
      "C2C2C2C2D2D2D2D2E2E2E2E2F2F2F2F20000121222223232424252526262727282829292A2A2B2B2C2C2"
      "D2D2E2E2F2F21212000032322222525242427272626292928282B2B2A2A2D2D2C2C26262626200000000"
    },
};

static int fails;

static uint8_t hexbyte(const char *s) {
    unsigned v = 0;
    sscanf(s, "%2x", &v);
    return (uint8_t)v;
}

int main(void) {
    for (size_t k = 0; k < sizeof want / sizeof want[0]; k++) {
        static gtia_t g;
        gtia_init(&g);
        for (int r = 0; r < 27; r++) gtia_write(&g, (uint8_t)r, regs[r]);
        gtia_write(&g, 0x1B, want[k].prior);
        uint8_t out[228];
        for (int line = 0; line < 2; line++)          /* the first line settles the output stage */
            for (int c = 0; c < 228 + GTIA_PIPE; c++) {
                int x = c % 228;
                uint8_t an = 0;
                if (x < 34) an = 3;                     /* horizontal blank, hires (mode F) next */
                else if (x >= 48 && x < 208) {          /* playfield: 2 bits a color clock, AN2 set */
                    int b = scr[(x - 48) / 4], sh = 6 - 2 * ((x - 48) & 3);
                    an = (uint8_t)(4 | ((b >> sh) & 3));
                }
                uint16_t cols = gtia_cycle(&g, an, 40, x);
                if (x - GTIA_PIPE >= 0) out[x - GTIA_PIPE] = (uint8_t)cols;
            }
        char row[400] = "";
        for (const char *p = want[k].row; *p; p++) if (*p != ' ') strncat(row, p, 1);
        int bad = 0;
        for (int c = 44; c < 212; c++) {
            uint8_t w = hexbyte(row + 2 * (c - 44));
            if (out[c] != w) {
                if (bad++ < 6) printf("FAIL PRIOR $%02X: color clock %d is $%02X, Altirra $%02X\n", want[k].prior, c, out[c], w);
            }
        }
        if (bad) fails++;
        uint8_t p1pf_want = (want[k].prior & 0xC0) == 0x80 ? 0x0E : 0x00;
        if (g.p2pl[2] != 0x08 || g.p2pl[3] != 0x04 || g.p2pf[1] != p1pf_want || g.p2pf[0] || g.m2pf[0]) {
            fails++;
            printf("FAIL PRIOR $%02X collisions: P2PL %02X P3PL %02X P1PF %02X P0PF %02X M0PF %02X; Altirra 08 04 %02X 00 00\n",
                   want[k].prior, g.p2pl[2], g.p2pl[3], g.p2pf[1], g.p2pf[0], g.m2pf[0], p1pf_want);
        }
    }
    if (fails) { printf("gtia pm: %d failed\n", fails); return 1; }
    printf("gtia pm: players, missiles and the fifth player over modes 9, 10 and 11 match Altirra clock for clock, collisions too: ok\n");
    return 0;
}
