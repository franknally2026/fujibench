/* ANTIC vertical scrolling, the chip alone: a display list in memory, ANTIC's DMA answered from it,
 * and VSCROL written at chosen cycles. Checks, against the behavior of Altirra's antic.cpp:
 *   - outside a scrolled region every mode row is its own height;
 *   - the first row of a region starts its row counter at VSCROL; rows inside run full height; the
 *     row after the region ends at row VSCROL;
 *   - the row counter is 4 bits: a mode F row (height 1) entered at VSCROL 3 runs rows 3..15, 0;
 *   - the end of a row compares VSCROL live: a write while the row runs moves its end, a write at
 *     cycle 109 or later counts only from the next scanline;
 *   - a DLI comes on the scanline the row ends on, and Unified's chunky mode (pairs of $6F/$CF with
 *     VSCROL set to 13 and then 3 by the DLI) gives one DLI every 8 scanlines. */
#include <stdio.h>
#include <string.h>
#include "chips/antic.h"

static uint8_t mem[65536];
static int fetch_y[64], nfetch;     /* scanlines that took a Display List instruction */
static int dli_y[64], ndli;
static int row_at[312];             /* the row counter on each scanline */
static int fails;

struct vwrite { int y, x; uint8_t v; };

static void run_frame(antic_t *a, const struct vwrite *w, int nw, int dli_vs13) {
    nfetch = ndli = 0;
    int pending = -1, nmires = 0;
    antic_write(a, 0x02, 0x00);         /* as a VBI does: the list starts again at $3000 */
    antic_write(a, 0x03, 0x30);
    for (int y = 0; y < a->lines; y++) {
        for (int x = 0; x < 114; x++) {
            for (int i = 0; i < nw; i++)
                if (w[i].y == a->scan_y && w[i].x == a->cycle_x) antic_write(a, 0x05, w[i].v);
            /* Unified's DLI: after it, VSCROL = 13 as the next scanline starts, then 3 */
            if (dli_vs13 && pending >= 0) {
                if (a->scan_y == pending + 1 && a->cycle_x == 0) antic_write(a, 0x05, 13);
                if (a->scan_y == pending + 1 && a->cycle_x == 8) { antic_write(a, 0x05, 3); pending = -1; }
            }
            if (nmires) { antic_write(a, 0x0F, 0); nmires = 0; }   /* NMIRES, a cycle after */
            uint8_t st = a->nmist;
            antic_begin_cycle(a, 1, 1);
            if (!(st & 0x80) && (a->nmist & 0x80)) {
                if (ndli < 64) dli_y[ndli++] = a->scan_y;
                pending = a->scan_y;
                nmires = 1;     /* NMIRES in the cycle the bit is set would not clear it */
            }
            if (a->dma_kind == ANTIC_DMA_DLIST && nfetch < 64) fetch_y[nfetch++] = a->scan_y;
            if (a->dma_kind != ANTIC_DMA_NONE) antic_complete_dma(a, mem[a->dma_addr]);
            if (a->cycle_x == 50) row_at[a->scan_y] = a->mode_line;
            antic_end_cycle(a);
        }
    }
}

static void setup(antic_t *a, const uint8_t *dl, int n, uint8_t vscrol) {
    memset(mem, 0, sizeof mem);
    memcpy(mem + 0x3000, dl, (size_t)n);
    antic_init(a);
    antic_set_pal(a, true);
    antic_write(a, 0x02, 0x00);
    antic_write(a, 0x03, 0x30);
    antic_write(a, 0x00, 0x22);         /* DL DMA, normal playfield */
    antic_write(a, 0x0E, 0xC0);
    antic_write(a, 0x05, vscrol);
}

static void expect_fetches(const char *what, const int *want, int n) {
    int ok = nfetch >= n;
    for (int i = 0; ok && i < n; i++) ok = fetch_y[i] == want[i];
    if (!ok) {
        fails++;
        printf("FAIL %s: instructions taken on scanlines", what);
        for (int i = 0; i < nfetch && i < n + 2; i++) printf(" %d", fetch_y[i]);
        printf(", want");
        for (int i = 0; i < n; i++) printf(" %d", want[i]);
        printf("\n");
    }
}

static void expect(const char *what, int got, int want) {
    if (got != want) { fails++; printf("FAIL %s: %d, want %d\n", what, got, want); }
}

int main(void) {
    static antic_t a;

    /* 24 blank lines, then mode 2 rows: plain */
    static const uint8_t plain[] = { 0x70, 0x70, 0x70, 0x42, 0x00, 0x40, 0x02, 0x02, 0x41, 0x00, 0x30 };
    setup(&a, plain, sizeof plain, 3);
    run_frame(&a, NULL, 0, 0);
    expect_fetches("unscrolled mode 2 rows", (const int[]){ 8, 16, 24, 32, 40, 48, 56 }, 7);

    /* the same rows in a scrolled region ($62 enters, $22 inside, $02 leaves), VSCROL 3:
     * rows 3..7 (5 scanlines), 0..7 (8), 0..3 (4) */
    static const uint8_t region[] = { 0x70, 0x70, 0x70, 0x62, 0x00, 0x40, 0x22, 0x02, 0x41, 0x00, 0x30 };
    setup(&a, region, sizeof region, 3);
    run_frame(&a, NULL, 0, 0);
    expect_fetches("scrolled region, VSCROL 3", (const int[]){ 8, 16, 24, 32, 37, 45, 49 }, 7);
    expect("first row starts at row VSCROL", row_at[32], 3);
    expect("last row's final row", row_at[48], 3);

    /* 4-bit wrap: a mode F row entered at VSCROL 3 runs rows 3..15 and 0 (14 scanlines), and the
     * mode F row leaving the region rows 0..3 */
    static const uint8_t wrap[] = { 0x70, 0x70, 0x70, 0x6F, 0x00, 0x40, 0x0F, 0x41, 0x00, 0x30 };
    setup(&a, wrap, sizeof wrap, 3);
    run_frame(&a, NULL, 0, 0);
    expect_fetches("mode F entered at row 3 wraps through 15 to 0", (const int[]){ 8, 16, 24, 32, 46, 50 }, 6);
    expect("row 15 then 0", row_at[44] * 100 + row_at[45], 1500);

    /* live compare: VSCROL 3, then 5 written at cycle 50 of the leaving row's first scanline:
     * that row now ends at row 5 (6 scanlines instead of 4) */
    struct vwrite live[] = { { 45, 50, 5 } };
    setup(&a, region, sizeof region, 3);
    run_frame(&a, live, 1, 0);
    expect_fetches("VSCROL written while the last row runs", (const int[]){ 8, 16, 24, 32, 37, 45, 51 }, 7);

    /* a write at cycle 110 on the scanline the row would end on counts from the next scanline:
     * VSCROL 3 -> 5 at (48, 110): the row still ends at row 3 */
    struct vwrite late[] = { { 48, 110, 5 } };
    setup(&a, region, sizeof region, 3);
    run_frame(&a, late, 1, 0);
    expect_fetches("VSCROL written at cycle 110", (const int[]){ 8, 16, 24, 32, 37, 45, 49 }, 7);
    /* ... while at cycle 100 it moves the end */
    struct vwrite early[] = { { 48, 100, 5 } };
    setup(&a, region, sizeof region, 3);
    run_frame(&a, early, 1, 0);
    expect_fetches("VSCROL written at cycle 100", (const int[]){ 8, 16, 24, 32, 37, 45, 51 }, 7);

    /* DLI on the scanline the scrolled region's last row ends on: $82 leaving the region, VSCROL 3 */
    static const uint8_t dli[] = { 0x70, 0x70, 0x70, 0x62, 0x00, 0x40, 0x22, 0x82, 0x41, 0x00, 0x30 };
    setup(&a, dli, sizeof dli, 3);
    run_frame(&a, NULL, 0, 0);
    expect("DLIs", ndli, 1);
    expect("DLI scanline", ndli ? dli_y[0] : -1, 48);

    /* Unified's chunky mode: $70 x3, then pairs of $6F (LMS) / $CF (DLI, LMS), the DLI setting
     * VSCROL to 13 and then 3. Each pair is 8 scanlines; the DLIs land 8 apart. */
    static uint8_t uni[200];
    int n = 0;
    uni[n++] = 0x70; uni[n++] = 0x70; uni[n++] = 0x70;
    for (int i = 0; i < 27; i++) {
        uni[n++] = 0x6F; uni[n++] = 0x00; uni[n++] = (uint8_t)(0x80 + 2 * i);
        uni[n++] = 0xCF; uni[n++] = 0x00; uni[n++] = (uint8_t)(0x81 + 2 * i);
    }
    uni[n++] = 0x41; uni[n++] = 0x00; uni[n++] = 0x30;
    setup(&a, uni, n, 3);
    run_frame(&a, NULL, 0, 1);       /* first frame: VSCROL 3 until the first DLI */
    run_frame(&a, NULL, 0, 1);
    int step_ok = ndli >= 20;
    for (int i = 1; step_ok && i < 20; i++) step_ok = dli_y[i] - dli_y[i - 1] == 8;
    if (!step_ok) {
        fails++;
        printf("FAIL chunky mode: DLIs on scanlines");
        for (int i = 0; i < ndli && i < 12; i++) printf(" %d", dli_y[i]);
        printf(" (want 8 apart)\n");
    }

    if (fails) { printf("antic vscroll: %d failed\n", fails); return 1; }
    printf("antic vscroll: region start/end rows, 4-bit wrap, live and cycle-109 VSCROL compare, DLI row, chunky 8-line pairs: ok\n");
    return 0;
}
