/* GTIA's output stage, the chip alone: AN0..AN2 symbols in, one per color clock, colors out.
 * Checks, against the AHRM (ch. 6) and Altirra's renderer:
 *   - the output is the color clock before the one given (GTIA_PIPE), sync included;
 *   - a hires (mode F) line keeps every pixel on its own color clock;
 *   - in the 16-hue mode (11) a pixel takes its halves from an even and the following odd clock and
 *     shows on both; the 16-luminance mode (9) likewise;
 *   - the 9-color mode (10) shows each pixel a color clock later, on the odd clock and the even one
 *     after. */
#include <stdio.h>
#include <string.h>
#include "chips/gtia.h"

static int fails;
static uint8_t out[228];
static bool sync_out[228];

/* one line: hblank (hires or not) to cclk 34, then the symbols from cclk 48 on, background between */
static void line(gtia_t *g, bool hires, const uint8_t *sym, int n) {
    for (int c = 0; c < 228 + GTIA_PIPE; c++) {
        int x = c % 228;
        uint8_t an = x < 34 ? (hires ? 3 : 2) : (x >= 48 && x < 48 + n) ? sym[x - 48] : 0;
        uint16_t cols = gtia_cycle(g, an, 40, x);
        int at = x - GTIA_PIPE;
        if (at >= 0) { out[at] = (uint8_t)cols; sync_out[at] = g->cur_csync; }
    }
}

static void expect_row(const char *what, const uint8_t *want, int n) {
    for (int i = 0; i < n; i++)
        if (out[48 + i] != want[i]) {
            fails++;
            printf("FAIL %s: clock %d is $%02X, want $%02X\n", what, 48 + i, out[48 + i], want[i]);
            return;
        }
}

int main(void) {
    static gtia_t g;
    gtia_init(&g);
    gtia_write(&g, 0x1A, 0x06);         /* COLBK */
    gtia_write(&g, 0x16, 0x24);         /* COLPF0 */
    gtia_write(&g, 0x17, 0x0E);         /* COLPF1 */
    gtia_write(&g, 0x18, 0x94);         /* COLPF2 */

    /* hires: AN2 set, AN1/AN0 the two half-clock pixels; each clock stands alone */
    const uint8_t hires[] = { 4 | 2, 4, 4 | 1, 4 | 3 };
    line(&g, true, hires, 4);
    const uint8_t hires_want[] = { 0x9E, 0x94, 0x94, 0x9E };   /* left half of each clock (col_lo) */
    expect_row("mode F stays clock for clock", hires_want, 4);
    int nsync = 0, first = -1;
    for (int i = 0; i < 228; i++) if (sync_out[i]) { nsync++; if (first < 0) first = i; }
    if (first != 0 || nsync != 10) { fails++; printf("FAIL sync: clocks %d.. (%d of them), want 0.. (10)\n", first, nsync); }

    /* mode 11 (16 hues at COLBK's luminance): nibbles 8, 1, 2, $C from symbol pairs */
    gtia_write(&g, 0x1B, 0xC0);
    const uint8_t m11[] = { 4 | 2, 4 | 0, 4 | 0, 4 | 1, 4 | 0, 4 | 2, 4 | 3, 4 | 0 };
    line(&g, true, m11, 8);
    const uint8_t m11_want[] = { 0x86, 0x86, 0x16, 0x16, 0x26, 0x26, 0xC6, 0xC6 };
    expect_row("mode 11 pixels whole on both clocks", m11_want, 8);

    /* mode 9 (16 luminances of COLBK's hue): the luminance is ORed into COLBK ($06), as Altirra does */
    gtia_write(&g, 0x1B, 0x40);
    line(&g, true, m11, 8);
    const uint8_t m9_want[] = { 0x0E, 0x0E, 0x07, 0x07, 0x06, 0x06, 0x0E, 0x0E };
    expect_row("mode 9 pixels whole on both clocks", m9_want, 8);

    /* mode 10: nibble 4 = COLPF0, 5 = COLPF1, 6 = COLPF2 shown a clock later */
    gtia_write(&g, 0x1B, 0x80);
    const uint8_t m10[] = { 4 | 1, 4 | 0, 4 | 1, 4 | 1, 4 | 1, 4 | 2 };
    line(&g, true, m10, 6);
    /* clock 48: the pixel before (background, map10[0] = COLPM0 = 0) */
    const uint8_t m10_want[] = { 0x00, 0x24, 0x24, 0x0E, 0x0E, 0x94 };
    expect_row("mode 10 a color clock later", m10_want, 6);

    if (fails) { printf("gtia pipe: %d failed\n", fails); return 1; }
    printf("gtia pipe: output one color clock behind (sync too), mode F clock for clock, modes 9/11 whole pixels, mode 10 a clock later: ok\n");
    return 0;
}
