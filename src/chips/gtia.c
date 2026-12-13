/* gtia.c - Atari CO14805 GTIA core + NTSC 256-color artifact-free palette. */
#include "gtia.h"
#include <math.h>
#include <string.h>

uint32_t gtia_ntsc_palette_tbl[256];
uint32_t gtia_pal_palette_tbl[256];
static bool palette_built;

static void build_ntsc_palette(void) {
    if (palette_built) return;
    /* Standard Atari NTSC GTIA YIQ phase & luma curve (SMPTE / Altirra NTSC defaults). */
    for (int c = 0; c < 256; c++) {
        int hue = (c >> 4) & 0x0F;
        int lum = c & 0x0F;
        double y = 0.08 + (double)lum / 15.0 * 0.92;
        if (c == 0) y = 0.0;
        double r = y, g = y, b = y;
        /* Hue 1 starts at gold/amber; Hue 9 ($94 default GR.0 COLPF2) is classic Atari blue. */
        if (hue != 0) {
            double angle = (155.0 - (double)(hue - 1) * 24.5) * (3.14159265358979323846 / 180.0);
            double sat = 0.28;
            double u = sat * cos(angle);
            double v = sat * sin(angle);
            r = y + 1.140 * v;
            g = y - 0.395 * u - 0.581 * v;
            b = y + 2.032 * u;
        }
        int ir = (int)(r * 255.0 + 0.5); if (ir < 0) ir = 0; if (ir > 255) ir = 255;
        int ig = (int)(g * 255.0 + 0.5); if (ig < 0) ig = 0; if (ig > 255) ig = 255;
        int ib = (int)(b * 255.0 + 0.5); if (ib < 0) ib = 0; if (ib > 255) ib = 255;
        gtia_ntsc_palette_tbl[c] = 0xFF000000u | ((uint32_t)ib << 16) | ((uint32_t)ig << 8) | (uint32_t)ir;
    }
    /* PAL: the hue is whichever tap of the chip's delay line the color selects, measured against the
     * swinging burst, as a PAL set decodes it. Same taps as the cable encoder (pal_tap_even in
     * vidout.c): 22.5 degrees a tap, bit 3 inverts. */
    static const unsigned char pal_tap[16] = { 0, 1, 0, 7|8, 6|8, 5|8, 4|8, 2|8, 1|8, 0|8, 7, 5, 4, 3, 2, 1 };
    for (int c = 0; c < 256; c++) {
        int hue = (c >> 4) & 0x0F;
        int lum = c & 0x0F;
        double y = (c == 0) ? 0.0 : 0.08 + (double)lum / 15.0 * 0.92;
        double r = y, g = y, b = y;
        if (hue != 0) {
            int t = pal_tap[hue];
            double angle = (112.5 + (t & 7) * 22.5 + ((t & 8) ? 180.0 : 0.0)) * (3.14159265358979323846 / 180.0);
            double sat = 0.28;
            double u = sat * cos(angle);
            double v = sat * sin(angle);
            r = y + 1.140 * v;
            g = y - 0.395 * u - 0.581 * v;
            b = y + 2.032 * u;
        }
        int ir = (int)(r * 255.0 + 0.5); if (ir < 0) ir = 0; if (ir > 255) ir = 255;
        int ig = (int)(g * 255.0 + 0.5); if (ig < 0) ig = 0; if (ig > 255) ig = 255;
        int ib = (int)(b * 255.0 + 0.5); if (ib < 0) ib = 0; if (ib > 255) ib = 255;
        gtia_pal_palette_tbl[c] = 0xFF000000u | ((uint32_t)ib << 16) | ((uint32_t)ig << 8) | (uint32_t)ir;
    }
    palette_built = true;
}

void gtia_init(gtia_t *g) {
    build_ntsc_palette();
    gtia_reset(g);
}

void gtia_reset(gtia_t *g) {
    build_ntsc_palette();
    bool pal = g->pal;              /* which chip is in the socket survives a reset */
    memset(g, 0, sizeof(*g));
    g->pal = pal;
    g->consol_out = 0x0F;
    for (int i = 0; i < 4; i++) g->trig_latch[i] = 1;
    g->hpos_at[0] = 0xFF;           /* every position register reads 0 */
}

/* Move object bit `bit` (players $01-$08, missiles $10-$80) from position `old` to `pos` in the
 * comparators' table; positions 228-255 never match. */
static void gtia_hpos_move(gtia_t *g, uint8_t bit, uint8_t old, uint8_t pos) {
    if (old < 228) g->hpos_at[old] &= (uint8_t)~bit;
    if (pos < 228) g->hpos_at[pos] |= bit;
}

uint8_t gtia_read(const gtia_t *g, uint8_t addr, uint8_t trig_pins, uint8_t consol_pins) {
    addr &= 0x1F;
    switch (addr) {
    case 0x00: case 0x01: case 0x02: case 0x03: return g->m2pf[addr];
    case 0x04: case 0x05: case 0x06: case 0x07: return g->p2pf[addr - 4];
    case 0x08: case 0x09: case 0x0A: case 0x0B: return g->m2pl[addr - 8];
    case 0x0C: case 0x0D: case 0x0E: case 0x0F: return g->p2pl[addr - 12];
    case 0x10: case 0x11: case 0x12: case 0x13: {
        int t = addr - 0x10;
        int pin = (trig_pins >> t) & 1;
        return (g->gractl & 0x04) ? (g->trig_latch[t] & (uint8_t)pin) : (uint8_t)pin;
    }
    case 0x14: /* PAL/NTSC flag: 0x0F = NTSC, 0x01 = PAL */
        return g->pal ? 0x01 : 0x0F;
    case 0x1F: /* CONSOL (bits 0..3 read physical S0..S3 pins.) */
        return consol_pins & 0x0F;
    default:
        return 0x0F;
    }
}

void gtia_write(gtia_t *g, uint8_t addr, uint8_t data) {
    addr &= 0x1F;
    switch (addr) {
    case 0x00: case 0x01: case 0x02: case 0x03:
        gtia_hpos_move(g, (uint8_t)(1u << addr), g->hposp[addr], data);
        g->hposp[addr] = data;
        break;
    case 0x04: case 0x05: case 0x06: case 0x07:
        gtia_hpos_move(g, (uint8_t)(0x10u << (addr - 4)), g->hposm[addr - 4], data);
        g->hposm[addr - 4] = data;
        break;
    case 0x08: case 0x09: case 0x0A: case 0x0B: g->sizep[addr - 8] = data & 3; break;
    case 0x0C: g->sizem = data; break;
    case 0x0D: case 0x0E: case 0x0F: case 0x10: g->grafp[addr - 0x0D] = data; break;
    case 0x11: g->grafm = data; break;
    case 0x12: case 0x13: case 0x14: case 0x15: g->colpm[addr - 0x12] = data & 0xFE; break;
    case 0x16: case 0x17: case 0x18: case 0x19: g->colpf[addr - 0x16] = data & 0xFE; break;
    case 0x1A: g->colbk = data & 0xFE; break;
    case 0x1B: g->prior = data; break;
    case 0x1C: g->vdelay = data; break;
    case 0x1D:
        g->gractl = data;
        if (!(data & 0x04))
            for (int i = 0; i < 4; i++) g->trig_latch[i] = 1;
        break;
    case 0x1E: /* HITCLR */
        memset(g->m2pf, 0, 4);
        memset(g->p2pf, 0, 4);
        memset(g->m2pl, 0, 4);
        memset(g->p2pl, 0, 4);
        break;
    case 0x1F: /* CONSOL: writing 0 to bits 0..3 pulls S0..S3 low (bit 3 = speaker click.) */
        g->consol_out = (~data) & 0x0F; /* wait: in Atari OS, writing $08 to CONSOL clicks speaker:
         * Let's verify Atari Hardware Manual for CONSOL ($D01F):
         * "Writing a 1 to bits 0-3 of CONSOL turns ON the open-drain pulldown transistor on S0-S3
         *  (forcing the pin LOW, 0V). Writing 0 turns OFF the pulldown so the 4.7K pull-up pulls it HIGH!"
         * Yes. OS initializes CONSOL = $08 (pulls S3 low), and toggles $00/$08 for keyclick. */
        g->consol_out = (~data) & 0x0F;
        break;
    default:
        break;
    }
}

/* Player/missile DMA as GTIA sees it (AHRM 4.13, 6.5): GTIA does not know what ANTIC fetches. It
 * watches /HALT and takes the first cycle ANTIC halts the CPU in horizontal blank as the missile
 * fetch and the second to fifth cycles after it as the player 0-3 fetches, whatever is on the data
 * bus then. GRACTL decides whether the bytes are loaded into GRAFM and GRAFP0-3. With player DMA on
 * but missile DMA off in ANTIC the players take the CPU's bus cycles 2-5; with no P/M DMA at all, a
 * display list fetch on cycle 1 is taken for the missile fetch. An object whose VDELAY bit is set
 * (P0-P3 in bits 4-7, M0-M3 in bits 0-3) is only loaded on odd scan lines (scan_y of gtia_cycle). */
void gtia_bus_cycle(gtia_t *g, bool halt, uint8_t data) {
    bool hblank = g->color_clk >= GTIA_HBLANK_START || g->color_clk < GTIA_HBLANK_END;
    if (halt && hblank && !g->pm_dma_seen) {
        g->pm_dma_seen = true;
        g->pm_dma_slot = 1;
    }
    if (!hblank) g->pm_dma_seen = false;
    if (!g->pm_dma_slot) return;
    int slot = g->pm_dma_slot - 1;
    uint8_t load = (g->scan_y & 1) ? 0xFF : (uint8_t)~g->vdelay;
    if (slot == 0 && (g->gractl & 0x01)) {
        uint8_t keep = 0;
        for (int i = 0; i < 4; i++)
            if (!(load & (1u << i))) keep |= (uint8_t)(3u << (i * 2));
        g->grafm = (uint8_t)((g->grafm & keep) | (data & ~keep));
    } else if (slot >= 2 && (g->gractl & 0x02) && (load & (0x10u << (slot - 2)))) {
        g->grafp[slot - 2] = data;
    }
    g->pm_dma_slot = slot < 5 ? (uint8_t)(slot + 2) : 0;
}

/* One color clock of the player/missile shifters (AHRM 6.5). Each object has a shift register and a
 * two-bit state machine, state' = (state + 1) AND size, that shifts the register each time it comes
 * to %00: every clock at normal width, every second at double, every fourth at quadruple width (and
 * the %10 code can lock up in state %10). The shifters run all the time, blanks included.
 * When the horizontal counter matches an object's position the state machine is forced to %00,
 * which shifts the register as any change to %00 does, and the graphics data register is ORed into
 * it: bits of an image not yet shifted out mix with the new one (as Altirra shows retriggering
 * mid-image at 1x, 2x and 4x).
 * The comparator works three color clocks ahead of the pixel it starts and the register is loaded
 * two clocks after the match, so a position write must come five clocks before the object (Altirra:
 * a write on cycle 63 still starts a player at $83, one on 64 no longer at $84) and a graphics write
 * three. The state machines take the widths a clock after the size registers: a write on cycle 62
 * still widens the first pixel of a player at $80, one on 63 is too late for it.
 * Returns the objects showing a pixel on this clock: players in p_hit, missiles in m_hit. */
static void gtia_pm_clock(gtia_t *g, int cclk, uint8_t *p_hit, uint8_t *m_hit) {
    uint8_t load = g->pm_match[1];
    uint32_t ps, ms;
    memcpy(&ps, g->p_shift, 4);
    memcpy(&ms, g->m_shift, 4);
    if (!(ps | ms | load)) {
        /* Every shift register is empty and none is loaded: nothing shows and nothing changes but
         * the width state machines, whose state does not matter until a load resets it. */
        *p_hit = *m_hit = 0;
    } else {
        uint8_t ph = 0, mh = 0;
        for (int i = 0; i < 4; i++) {
            if (g->p_shift[i] & 0x80) ph |= (uint8_t)(1u << i);
            if (g->m_shift[i] & 0x02) mh |= (uint8_t)(1u << i);
        }
        *p_hit = ph;
        *m_hit = mh;
        for (int i = 0; i < 4; i++) {
            if (load & (1u << i)) {
                g->p_shift[i] = (uint8_t)((g->p_shift[i] << 1) | g->grafp[i]);
                g->p_state[i] = 0;
            } else {
                g->p_state[i] = (uint8_t)((g->p_state[i] + 1) & g->size_p[i]);
                if (!g->p_state[i]) g->p_shift[i] = (uint8_t)(g->p_shift[i] << 1);
            }
            if (load & (0x10u << i)) {
                g->m_shift[i] = (uint8_t)(((g->m_shift[i] << 1) | (g->grafm >> (i * 2))) & 3);
                g->m_state[i] = 0;
            } else {
                g->m_state[i] = (uint8_t)((g->m_state[i] + 1) & (g->size_m >> (i * 2)) & 3);
                if (!g->m_state[i]) g->m_shift[i] = (uint8_t)((g->m_shift[i] << 1) & 3);
            }
        }
    }
    int count = cclk + 3;
    if (count >= 228) count -= 228;
    g->pm_match[1] = g->pm_match[0];
    g->pm_match[0] = g->hpos_at[count];
    memcpy(g->size_p, g->sizep, 4);
    g->size_m = g->sizem;
}

/* GTIA's priority logic over one color clock (Altirra's gtiatables.cpp equations; GTIA schematic).
 * bits: PF0 $01, PF1 $02, PF2 $04, PF3 $08 (also the fifth player), P0-P3 $10-$80. The selected
 * colors are ORed; none selected is black, nothing present is COLBK. */
static uint8_t gtia_priority(const gtia_t *g, uint8_t bits) {
    bool multi = (g->prior & 0x20) != 0;
    bool pri0 = g->prior & 1, pri1 = g->prior & 2, pri2 = g->prior & 4, pri3 = g->prior & 8;
    bool pri01 = pri0 || pri1, pri12 = pri1 || pri2, pri23 = pri2 || pri3, pri03 = pri0 || pri3;
    bool pf0 = bits & 1, pf1 = bits & 2, pf2 = bits & 4, pf3 = bits & 8;
    bool p0 = bits & 0x10, p1 = bits & 0x20, p2 = bits & 0x40, p3 = bits & 0x80;
    bool p01 = p0 || p1, p23 = p2 || p3, pf01 = pf0 || pf1, pf23 = pf2 || pf3;
    bool sp0 = p0 && !(pf01 && pri23) && !(pri2 && pf23);
    bool sp1 = p1 && !(pf01 && pri23) && !(pri2 && pf23) && (!p0 || multi);
    bool sp2 = p2 && !p01 && !(pf23 && pri12) && !(pf01 && !pri0);
    bool sp3 = p3 && !p01 && !(pf23 && pri12) && !(pf01 && !pri0) && (!p2 || multi);
    bool sf3 = pf3 && !(p23 && pri03) && !(p01 && !pri2);
    bool sf2 = pf2 && !(p23 && pri03) && !(p01 && !pri2) && !sf3;
    bool sf1 = pf1 && !(p23 && pri0) && !(p01 && pri01) && !sf3;
    bool sf0 = pf0 && !(p23 && pri0) && !(p01 && pri01) && !sf3;
    if (!p01 && !p23 && !pf01 && !pf23) return g->colbk;
    uint8_t c = 0;
    if (sp0) c |= g->colpm[0];
    if (sp1) c |= g->colpm[1];
    if (sp2) c |= g->colpm[2];
    if (sp3) c |= g->colpm[3];
    if (sf0) c |= g->colpf[0];
    if (sf1) c |= g->colpf[1];
    if (sf2) c |= g->colpf[2];
    if (sf3) c |= g->colpf[3];
    return c;
}

/* Modes 9/10/11, one color clock: the color from the 4-bit pixel and the player bits there
 * (Altirra's RenderMode9/10/11). In 9 and 11 the playfield is off, so the priority logic sees only
 * the players and the fifth player; the pixel's luminance (9) or hue (11) is ORed in only where no
 * player is. In 10 the pixel selects a player or playfield color register, which takes that
 * player's or playfield's place in the priority logic; only its playfield colors collide.
 * Collisions are recorded here as well. */
static uint8_t gtia_mode_clock(gtia_t *g, uint8_t mode, uint8_t nib, uint8_t pm, uint8_t p_hit, uint8_t m_hit) {
    uint8_t pf = 0;
    uint8_t c;
    if (mode == 2) {
        static const uint8_t map10[16] = { 0x10, 0x20, 0x40, 0x80, 1, 2, 4, 8, 0, 0, 0, 0, 1, 2, 4, 8 };
        uint8_t sel = map10[nib];
        pf = sel & 0x0F;
        c = gtia_priority(g, (uint8_t)(sel | pm));
    } else {
        uint8_t pri = gtia_priority(g, pm);
        bool players = (pm & 0xF0) != 0;
        if (mode == 1) c = players ? pri : (uint8_t)(pri | nib);
        else if (players) c = pri;
        else c = nib ? (uint8_t)(pri | (nib << 4)) : (uint8_t)(pri & 0xF0);
    }
    for (int i = 0; i < 4; i++) {
        if (m_hit & (1u << i)) { g->m2pf[i] |= pf; g->m2pl[i] |= p_hit; }
        if (p_hit & (1u << i)) { g->p2pf[i] |= pf; g->p2pl[i] |= (uint8_t)(p_hit & ~(1u << i)); }
    }
    return c;
}

/* Decode two color clocks (4 hires pixels) from the 3-bit AN0..AN2 bus.
 * Real Atari AN0..AN2 protocol between ANTIC and GTIA:
 *   During HBLANK:
 *     000 = VSync / Blank
 *     010 = HBlank normal mode
 *     011 = HBlank + latch hires mode (modes 2, 3, F) for the upcoming scanline.
 *   During active display:
 *     000 = Background (COLBK)
 *     001 = VSync (if in blank) -> during active display never sent except sync
 *     010 = HBlank + clear hires
 *     011 = HBlank + set hires
 *     100 = PF0 (or hires pixels 00)
 *     101 = PF1 (or hires pixels 01)
 *     110 = PF2 (or hires pixels 10)
 *     111 = PF3 (or hires pixels 11) */
uint16_t gtia_cycle(gtia_t *g, uint8_t an, int scan_y, int cycle_x) {
    g->scan_y = scan_y;
    g->color_clk = cycle_x;
    an &= 7;

    /* Update GTIA horizontal/vertical sync & hires state purely from AN0..AN2. */
    bool is_blank_cmd = false;
    if (an == 2) {
        g->hires_line = false;
        is_blank_cmd = true;
    } else if (an == 3) {
        g->hires_line = true;
        is_blank_cmd = true;
    } else if (an == 1) {
        is_blank_cmd = true;
    }

    /* Any GTIA mode in PRIOR resets the hi-res flip-flop, which only the blank code sets again: a
     * GTIA mode set and cleared after that code has gone by leaves the rest of the line's hi-res
     * data read as lo-res, PF0-PF3 for the pixel pairs %00-%11 (AHRM 6.8, pseudo mode E). */
    if (g->prior & 0xC0) g->hires_line = false;

    bool sync_now = (an == 1) || (is_blank_cmd && cycle_x < 10);

    uint8_t gtia_mode = (g->prior >> 6) & 3;

    /* Handle 2-cycle nibble assembly for GTIA modes 9, 10, 11 */
    uint8_t gtia_nibble = 0;
    bool gtia_hold = false;
    if (gtia_mode != 0 && !is_blank_cmd) {
        /* In hires/GTIA modes, ANTIC sends 2 bits per color clock -> wait: each 1.79 MHz
         * cycle has TWO color clocks on real hardware, wait: no.
         * Check Atari clock frequencies:
         *   Master colorburst OSC = 3.579545 MHz = 1 color clock.
         *   CPU/ANTIC PHI2        = 1.7897725 MHz = HALF of 3.579545 MHz.
         *   So 1 machine cycle = TWO color clocks (4 hires pixels).
         *   Wait: AN0..AN2 changes at 3.58 MHz (FPHI0).
         *   Let's double check that.
         *   ANTIC pin 35 = FPHI0 (3.58 MHz) and GTIA pin 29 = FPHI0 (3.58 MHz).
         *   In 1 machine cycle (114 cycles/line = 228 color clocks/line), ANTIC sends
         *   TWO 3-bit symbols on AN0..AN2 (one in PHI1, one in PHI2).
         *   BINGO. Because our board steps PHI1 and PHI2 separately on every 1.79 MHz
         *   cycle, ANTIC puts the FIRST color-clock AN0..2 on pins 2,3,5 during PHI1
         *   and the SECOND color-clock AN0..2 on pins 2,3,5 during PHI2.
         *   That means AN0..AN2 is 100% genuine 3-pin physical communication at 3.58 MHz. */
        (void)gtia_nibble;
        (void)gtia_hold;
    }

    /* Notice: we actually call gtia_color_clock() TWICE per machine cycle (once in PHI1,
     * once in PHI2), reading the live AN0..AN2 pins after net_sim_settle().
     * Let's support being called per color-clock (`cycle_x` here is `color_clk` 0..227). */
    int cclk = cycle_x;
    uint8_t col_lo = 0, col_hi = 0;
    uint8_t p_hit, m_hit;
    gtia_pm_clock(g, cclk, &p_hit, &m_hit);

    if (is_blank_cmd) {
        col_lo = col_hi = 0x00;
    } else if (gtia_mode != 0) {
        /* GTIA 16-shade / 9-color / 16-hue modes: the 2-bit symbols of an even and the following odd
         * color clock form one 4-bit pixel, shown on both clocks (AHRM ch. 6). The 9-color mode
         * shows it a color clock later, on the odd clock and the even one after. Each clock keeps
         * its own players, so the pixel's two clocks are decided once both are known: the clock
         * before is still held in the output stage and is replaced there. */
        uint8_t two = (an & 4) ? (an & 3) : 0;
        bool first = (cclk & 1) == 0;
        if (first) g->prev_an = two;
        uint8_t nib = (uint8_t)((g->prev_an << 2) | two);
        uint8_t pm = (uint8_t)((g->prior & 0x10) ? ((p_hit << 4) | (m_hit ? 0x08 : 0)) : ((p_hit | m_hit) << 4));
        uint8_t c;
        if (gtia_mode == 2 ? first : !first) {
            uint8_t n = gtia_mode == 2 ? g->mode10_nib : nib;
            uint8_t ph = g->prev_pm >> 4, mh = g->prev_pm & 0x0F;
            uint8_t before = gtia_mode_clock(g, gtia_mode, n, g->prev_pm_bits, ph, mh);
            c = gtia_mode_clock(g, gtia_mode, n, pm, p_hit, m_hit);
            g->held_cols = (uint16_t)(before | (before << 8));
        } else {
            c = gtia_priority(g, pm);          /* replaced on the next clock */
        }
        if (gtia_mode == 2 && !first) g->mode10_nib = nib;
        g->prev_pm = (uint8_t)((p_hit << 4) | m_hit);
        g->prev_pm_bits = pm;
        col_lo = col_hi = c;
    } else {
        /* Normal & Hires modes */
        uint8_t pf_mask = 0;
        uint8_t pf_col_l = g->colbk, pf_col_r = g->colbk;
        bool hires_fg_l = false, hires_fg_r = false;

        if (g->hires_line) {
            /* Hires (ANTIC modes 2, 3, F): AN1 = left pixel, AN0 = right pixel (when AN2=1) */
            /* Outside the playfield ANTIC sends 000 on these lines as on any other: the border is COLBK. */
            if (an & 4) {
                hires_fg_l = (an & 2) != 0;
                hires_fg_r = (an & 1) != 0;
                pf_col_l = hires_fg_l ? ((g->colpf[2] & 0xF0) | (g->colpf[1] & 0x0E)) : g->colpf[2];
                pf_col_r = hires_fg_r ? ((g->colpf[2] & 0xF0) | (g->colpf[1] & 0x0E)) : g->colpf[2];
            }
            if (hires_fg_l || hires_fg_r) pf_mask |= 0x04; /* counts as PF2 for priority/collision */
        } else if (an & 4) {
            int pfi = an & 3;
            pf_mask = (uint8_t)(1u << pfi);
            pf_col_l = pf_col_r = g->colpf[pfi];
        }

        if (!(p_hit | m_hit)) {        /* no player or missile here: the playfield or COLBK */
            col_lo = pf_col_l;
            col_hi = pf_col_r;
        } else {
            /* Hardware collision registers */
            for (int i = 0; i < 4; i++) {
                if (m_hit & (1u << i)) {
                    g->m2pf[i] |= pf_mask;
                    g->m2pl[i] |= p_hit;
                }
                if (p_hit & (1u << i)) {
                    g->p2pf[i] |= pf_mask;
                    g->p2pl[i] |= (uint8_t)(p_hit & ~(1u << i));
                }
            }

            /* 5th player mode (PRIOR bit 4): missiles take COLPF3 */
            if (g->prior & 0x10) {
                if (m_hit) {
                    pf_mask |= 0x08;
                    if (!g->hires_line) pf_col_l = pf_col_r = g->colpf[3];
                }
            } else {
                p_hit |= m_hit;
            }

            /* Priority resolution (simplified standard PRIOR modes 1, 2, 4, 8) */
            uint8_t pm01_col = (p_hit & 1) ? g->colpm[0] : g->colpm[1];
            if ((g->prior & 0x20) && (p_hit & 3) == 3) pm01_col = g->colpm[0] | g->colpm[1];
            uint8_t pm23_col = (p_hit & 4) ? g->colpm[2] : g->colpm[3];
            if ((g->prior & 0x20) && (p_hit & 12) == 12) pm23_col = g->colpm[2] | g->colpm[3];

            bool has_pm01 = (p_hit & 0x03) != 0;
            bool has_pm23 = (p_hit & 0x0C) != 0;
            bool has_pf01 = (pf_mask & 0x03) != 0;
            bool has_pf23 = (pf_mask & 0x0C) != 0;
            uint8_t pri = g->prior & 0x0F;
            if (!pri) pri = 1;

            for (int sub = 0; sub < 2; sub++) {
                uint8_t c = sub ? pf_col_r : pf_col_l;
                bool hfg = sub ? hires_fg_r : hires_fg_l;
                uint8_t pm_c = has_pm01 ? pm01_col : pm23_col;
                if (pri & 0x01) {       /* PM0-3 > PF0-3 > BK */
                    if (has_pm01 || has_pm23) {
                        c = g->hires_line && hfg ? ((pm_c & 0xF0) | (g->colpf[1] & 0x0E)) : pm_c;
                    }
                } else if (pri & 0x02) {/* PM0-1 > PF0-3 > PM2-3 > BK */
                    if (has_pm01) c = g->hires_line && hfg ? ((pm01_col & 0xF0) | (g->colpf[1] & 0x0E)) : pm01_col;
                    else if (!has_pf01 && !has_pf23 && has_pm23) c = pm23_col;
                } else if (pri & 0x04) {/* PF0-3 > PM0-3 > BK */
                    if (!has_pf01 && !has_pf23 && (has_pm01 || has_pm23)) c = pm_c;
                } else {                /* PF0-1 > PM0-3 > PF2-3 > BK */
                    /* In hi-res modes the lit pixels keep PF1's luminance over a player too, so text
                     * stays readable under a selection bar drawn with players (PRIOR = $08). */
                    if (!has_pf01 && (has_pm01 || has_pm23))
                        c = g->hires_line && hfg ? ((pm_c & 0xF0) | (g->colpf[1] & 0x0E)) : pm_c;
                }
                if (sub == 0) col_lo = c;
                else          col_hi = c;
            }
        }
    }

    /* The output stage: send the clock before this one, which a whole 16-color/luminance pixel
     * finished now takes over as well, and hold this one. */
    uint16_t now = (uint16_t)col_lo | ((uint16_t)col_hi << 8);
    uint16_t out = g->held_cols;
    g->cur_csync = g->held_sync;
    g->held_cols = now;
    g->held_sync = sync_now;

    /* Update physical pin outputs LUM0..3 and COL from the pixel leaving the chip. */
    g->cur_lum = (uint8_t)(out & 0x0F);
    g->cur_hue = (uint8_t)((out >> 4) & 0x0F);

    return out;
}
