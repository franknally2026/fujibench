/* antic.c - Atari CO12296 ANTIC DMA, Display List, Refresh, and AN0..2 generator. */
#include "antic.h"
#include <string.h>

/* Scanline height of ANTIC display modes 0x02..0x0F. */
static const int mode_heights[16] = {
    0, 0, 8, 10, 8, 16, 8, 16, 8, 4, 4, 2, 1, 2, 1, 1
};

/* Per mode 0-F: character mode, hires mode, playfield DMA clock ring length (the fetch rate:
 * every 2 cycles for modes 2-5 and D-F, every 4 for modes 6-7 and A-C, every 8 for modes 8-9),
 * and the shift register's color clocks per shift (1, 2 or 4) and bits per shift (1 or 2). */
static const uint8_t m_char[16]  = { 0,0,1,1,1,1,1,1, 0,0,0,0,0,0,0,0 };
static const uint8_t m_hires[16] = { 0,0,1,1,0,0,0,0, 0,0,0,0,0,0,0,1 };
static const uint8_t m_ring[16]  = { 2,2,2,2,2,2,4,4, 8,8,4,4,4,2,2,2 };
static const uint8_t m_rate[16]  = { 1,1,1,1,1,1,1,1, 4,2,2,1,1,1,1,1 };
static const uint8_t m_bits[16]  = { 2,2,2,2,2,2,1,1, 2,1,2,1,1,2,2,2 };

static bool mode_is_char(int m)  { return m_char[m & 15]; }
static bool mode_is_hires(int m) { return m_hires[m & 15]; }
static int pf_ring(int m) { return m_ring[m & 15]; }
static int sr_rate(int m) { return m_rate[m & 15]; }
static int sr_bits(int m) { return m_bits[m & 15]; }

/* True when the current mode line has the HSCROL bit and a playfield to widen. */
static bool line_hscrolled(const antic_t *a) {
    return (a->ir & 0x0F) >= 2 && (a->ir & 0x10) && (a->dmactl_dma & 0x03) != 0;
}

/* Playfield fetch width: the DMACTL width, one step wider on an HSCROL line. */
static int fetch_width(const antic_t *a) {
    int w = a->dmactl_dma & 0x03;
    if (w != 0 && w < 3 && line_hscrolled(a)) w++;
    return w;
}

/* Playfield start and stop: the DMA clock gets its bit at cycle 26 / 18 / 10 for a narrow /
 * normal / wide fetch and loses it at cycle 90 / 98 / 106, both one cycle later for every
 * two of HSCROL on an HSCROL line. The wide stop is always active. */
static int pf_hdelay(const antic_t *a) {
    return line_hscrolled(a) ? (a->pf_hscrol >> 1) : 0;
}

void antic_init(antic_t *a) {
    antic_reset(a);
}

void antic_set_pal(antic_t *a, bool pal) {
    a->lines = pal ? 312 : 262;
    a->vsync_y = pal ? 275 : 251;
    if (a->scan_y >= a->lines) a->scan_y = 0;
}

void antic_reset(antic_t *a) {
    bool pal = a->lines == 312;     /* which chip is in the socket survives a reset */
    memset(a, 0, sizeof(*a));
    antic_set_pal(a, pal);
    a->rnmi_prev = 1;
    a->lp_prev = 1;
    a->nmist = 0x1F;
}

static void antic_trigger_nmi(antic_t *a, uint8_t status_bit, uint8_t enable_bit) {
    /* A DLI clears the VBI bit in NMIST (the DLI bit is cleared at the start of line 248, in
     * antic_begin_cycle); RNMI (0x20) has no enable bit. */
    if (status_bit == 0x80) a->nmist &= (uint8_t)~0x40;
    a->nmist |= status_bit;
    a->nmist_new |= status_bit;
    if (enable_bit == 0) {              /* RNMI: no enable, straight to /NMI */
        a->nmi_hold = 2;
        a->nmi_pulse = true;
    } else {                            /* VBI/DLI: /NMI on the next cycle, NMIEN permitting */
        a->nmi_want = enable_bit;
        a->nmi_req = a->nmien & enable_bit;
    }
}

/* AN symbol for the bits at the top of the shift register. */
static uint8_t pf_symbol(const antic_t *a, int mode) {
    uint8_t sr = a->sr;
    switch (mode) {
    case 2: case 3: case 0x0F:
        return (uint8_t)(0x04 | (sr >> 6));                 /* two hires pixels: PF2 / PF1 lum */
    case 4: case 5: {
        uint8_t pair = sr >> 6;                             /* 11 is PF3 under an inverse name */
        if (pair == 0) return 0;
        if (pair == 3 && (a->sr_attr & 0x80)) return 0x07;
        return (uint8_t)(0x04 | (pair - 1));
    }
    case 6: case 7:                                         /* the name's top bits pick PF0-PF3 */
        return (sr & 0x80) ? (uint8_t)(0x04 | (a->sr_attr >> 6)) : 0;
    case 9: case 0x0B: case 0x0C:
        return (sr & 0x80) ? 0x04 : 0;
    default: {                                              /* 8, A, D, E: BAK, PF0-PF2 */
        uint8_t pair = sr >> 6;
        return pair ? (uint8_t)(0x04 | (pair - 1)) : 0;
    }
    }
}

/* One color clock of playfield output from the shift register. */
static uint8_t pf_clock(antic_t *a, int mode) {
    uint8_t sym = pf_symbol(a, mode);
    if (++a->sr_phase >= sr_rate(mode)) {
        a->sr_phase = 0;
        a->sr = (uint8_t)(a->sr << sr_bits(mode));
    }
    return sym;
}

/* Compute the two 3-bit AN0..AN2 symbols for this cycle (color clocks 2*cx and 2*cx+1). */
static void compute_an_outputs(antic_t *a) {
    int y = a->scan_y;
    int cx = a->cycle_x;
    int mode = a->ir & 0x0F;
    int width = a->dmactl_dma & 0x03;
    bool vblank = (y < 8 || y >= 248);
    bool vsync  = (y >= a->vsync_y && y <= a->vsync_y + 2);
    bool hires  = !vblank && mode_is_hires(mode) && width != 0;

    /* Data reaching the shift register this cycle; it restarts the shift clock. Extra loads
     * of an abnormal DMA pattern are ORed into what is still there. */
    int slot = cx & 7;
    if (a->ld_due[slot]) {
        a->ld_due[slot] = false;
        a->sr |= a->ld_data[slot];
        a->sr_attr = a->ld_attr[slot];
        a->sr_phase = 0;
    }
    uint8_t s0 = 0, s1 = 0;
    if (!vblank && mode >= 2) {
        s0 = pf_clock(a, mode);
        s1 = pf_clock(a, mode);
        if (line_hscrolled(a) && (a->pf_hscrol & 1)) {     /* odd HSCROL: one color clock later */
            uint8_t late = a->an_late;
            a->an_late = s1;
            s1 = s0;
            s0 = late;
        }
    }
    if (cx < 8) a->sr = a->sr_phase = 0;   /* cleared during the special DMA cycles */

    /* Hi-res last line bug: when scan line 247 is a hires line, ANTIC fails to blank (or sync)
     * the playfield region through vertical blank while the playfield is enabled; GTIA keeps
     * showing hires playfield there, with players and their collisions. */
    if (vblank && a->hires_vbl && width != 0) {
        int ws = (width == 1) ? 32 : (width == 2) ? 24 : 16;
        int we = (width == 1) ? 96 : (width == 2) ? 104 : 112;
        if (cx >= ws && cx < we && cx >= 17 && cx < 111) {
            a->an_phi1 = a->an_phi2 = 0x04;
            return;
        }
    }
    if (vsync) {
        a->an_phi1 = a->an_phi2 = 1;    /* 001: VSync */
        return;
    }
    if (vblank) {
        a->an_phi1 = a->an_phi2 = 2;    /* 010: blank for the whole vertical blank line */
        return;
    }
    if (width == 0 || mode < 2) {
        /* Blank line or playfield disabled: HBlank during 0..16 and 111..113, else COLBK (000) */
        if (cx < 17 || cx >= 111)
            a->an_phi1 = a->an_phi2 = 2;
        else
            a->an_phi1 = a->an_phi2 = 0;
        return;
    }
    if (cx < 17 || cx >= 111) {
        /* HBlank command tells GTIA whether upcoming active area is hires (3) or normal (2). */
        a->an_phi1 = a->an_phi2 = hires ? 3 : 2;
        return;
    }
    /* The displayed window is the DMACTL width: cycles 32..95, 24..103 or 17..110. */
    int disp_start = (width == 1) ? 32 : (width == 2) ? 24 : 16;
    int disp_end   = (width == 1) ? 96 : (width == 2) ? 104 : 112;
    if (cx < disp_start || cx >= disp_end) {
        a->an_phi1 = a->an_phi2 = 0;    /* Border: COLBK */
        return;
    }
    a->an_phi1 = s0;
    a->an_phi2 = s1;
}

/* Hand a fetched byte to the shift register `delay` cycles from now. */
static void pf_load_later(antic_t *a, int delay, uint8_t data, uint8_t attr) {
    int slot = (a->cycle_x + delay) & 7;
    a->ld_due[slot] = true;
    a->ld_data[slot] = data;
    a->ld_attr[slot] = attr;
}

/* Character data for `name` on this scan line, as fetched (`data`) and as displayed. */
static uint8_t char_glyph(const antic_t *a, int mode, uint8_t name, uint8_t data) {
    if (mode == 3) {
        /* rows 8-9 repeat rows 0-1; names 60-7F show rows 2-9, the others rows 0-7 */
        bool desc = (name & 0x60) == 0x60;
        int row = a->mode_line;
        if (desc ? row < 2 : row >= 8) data = 0;
    }
    if ((mode == 2 || mode == 3) && (name & 0x80)) {
        if (a->chactl & 0x01) data = 0;
        if (a->chactl & 0x02) data = (uint8_t)~data;
    }
    return data;
}

/* Character data address for `name`: the font row of this scan line. */
static uint16_t char_addr(const antic_t *a, int mode, uint8_t name) {
    int row = a->mode_line;
    if (mode == 5 || mode == 7) row >>= 1;
    row &= 7;
    if (a->chactl & 0x04) row = 7 - row;
    if (mode == 6 || mode == 7)
        return (uint16_t)(((a->chbase_pf & 0xFE) << 8) | ((name & 0x3F) << 3) | row);
    return (uint16_t)(((a->chbase_pf & 0xFC) << 8) | ((name & 0x7F) << 3) | row);
}

static uint8_t lb_read(const antic_t *a, uint8_t addr) {
    return addr < 48 ? a->lb[addr] : 0xFF;
}

/* Name or bitmap byte arriving from the line buffer or the bus. */
static void pf_got_byte(antic_t *a, int mode, uint8_t data) {
    if (mode_is_char(mode)) {
        if (a->names_n < 4) a->names[a->names_n++] = data;
    } else {
        pf_load_later(a, 4, data, 0);
    }
}

/* A display list instruction taking effect: fetched on cycle 1, or with display list DMA off the
 * instruction register as it stands, run again without its address fetch. */
static void dl_instruction(antic_t *a, uint8_t data) {
    uint8_t prev = a->ir;
    a->ir = data;
    int low = data & 0x0F;
    a->mode_line = 0;
    if (low == 0) {
        /* Blank lines: bits 6..4 + 1 (1..8 scanlines) */
        a->mode_height = ((data >> 4) & 7) + 1;
    } else if (low == 1) {
        /* JMP (0x01) or JVB (0x41): fetch 2-byte target at cycles 6..7 */
        a->need_lms = a->need_dlist;
        a->mode_height = 1;
        if (data & 0x40) a->dlist_wait_vbl = true;
    } else {
        a->mode_height = mode_heights[low];
        a->need_lms = a->need_dlist && (data & 0x40) != 0;
    }
    /* Vertical scrolling: a mode row whose VSCROL bit differs from the row before. Entering a
     * region, the row counter starts at VSCROL; leaving one, the row ends at row VSCROL.
     * Blank lines and jumps count as unscrolled. */
    uint8_t sp = (prev & 0x0F) < 2 ? 0 : prev, sc = low < 2 ? 0 : data;
    if ((sp ^ sc) & 0x20) {
        if (sc & 0x20) a->mode_line = a->vscrol;
        else a->row_stop_vs = true;
    }
}

void antic_begin_cycle(antic_t *a, int rnmi_pin, int lp_pin) {
    int y  = a->scan_y;
    int cx = a->cycle_x;
    int mode = a->ir & 0x0F;

    a->dma_kind = ANTIC_DMA_NONE;
    a->halt_active = false;
    a->ref_active = false;
    a->virt_active = false;
    a->pf_req = 0;

    if (y == 248 && cx == 0) a->nmist &= (uint8_t)~0x80;   /* DLI bit cleared as line 248 starts */

    if (a->nmi_hold > 0) {
        if (--a->nmi_hold == 0) a->nmi_pulse = false;
    }

    /* Edge detect /RNMI (SYSTEM RESET button on pin 6, active low). */
    if (a->rnmi_prev && !rnmi_pin)
        antic_trigger_nmi(a, 0x20, 0);
    a->rnmi_prev = (uint8_t)rnmi_pin;

    /* Edge detect /LP (Light Pen on pin 4, active low). */
    if (a->lp_prev && !lp_pin) {
        a->penh = (uint8_t)(cx * 2);
        a->penv = (uint8_t)(y >> 1);
    }
    a->lp_prev = (uint8_t)lp_pin;

    /* Start of frame (scanline 8): end the JVB wait. The instruction register keeps all but
     * bit 6 across vertical blank; a mode line cut off by it is not resumed. */
    if (y == 8 && cx == 0) {
        a->dlist_wait_vbl = false;
        a->ir &= (uint8_t)~0x40;
        a->mode_line = 0;
        a->mode_height = 0;
        a->row_stop_vs = false;
        a->row_first = true;
    }

    bool active_y = (y >= 8 && y < 248);

    /* Start of scanline setup (cycle 0) */
    if (cx == 0) {
        a->need_dlist = active_y && (a->dmactl & 0x20) && !a->dlist_wait_vbl && a->row_first;
        a->need_lms = false;
        a->ref_pending = false;
    }

    /* VBI and DLI: NMIST shows the bit from cycle 7 and /NMI falls on cycle 8, so the 6502
     * starts the NMI sequence on its first instruction boundary at cycle 10 or later. The DLI
     * is judged with VSCROL as it was at the end of cycle 5 (antic_end_cycle). NMIEN lets the
     * interrupt through if it allows it as cycle 7 starts; if a write on cycle 7 is what
     * enables it, /NMI falls a cycle late, on cycle 9. A write on cycle 7 cannot stop it. */
    if ((cx == 8 && a->nmi_want) || (cx == 9 && a->nmi_late)) {
        if (cx == 9 || a->nmi_req) {
            a->nmi_hold = 2;
            a->nmi_pulse = true;
        }
        a->nmi_late = cx == 8 && !a->nmi_req && (a->nmien & a->nmi_want);
        a->nmi_req = a->nmi_want = 0;
    }
    if (cx == 7) {
        if (y == 248) {
            antic_trigger_nmi(a, 0x40, 0x40);   /* VBI */
        } else if (active_y && (a->ir & 0x80)) {
            /* DLI on the last line of the mode row */
            int stop = a->row_stop_vs ? a->dli_vs : ((a->mode_height - 1) & 15);
            if (a->mode_height > 0 && a->mode_line == stop)
                antic_trigger_nmi(a, 0x80, 0x80);
        }
    }

    /* Special DMA:
     *   Cycle 0: Missile DMA (also whenever player DMA is on)
     *   Cycle 1: Display List instruction fetch
     *   Cycles 2..5: Player 0..3 DMA
     *   Cycles 6..7: LMS / jump address bytes
     * GTIA takes the player/missile bytes off the bus itself. */
    uint16_t addr = 0xFFFF;
    if (active_y && cx == 0 && (a->dmactl_dma & 0x0C)) {
        bool single_line = (a->dmactl_dma & 0x10) != 0;
        addr = single_line ? ((uint16_t)(a->pmbase & 0xF8) << 8) + 0x0300u + (uint16_t)y
                           : ((uint16_t)(a->pmbase & 0xFC) << 8) + 0x0180u + (uint16_t)(y >> 1);
        a->dma_kind = ANTIC_DMA_MISSILE;
    } else if (active_y && cx == 1 && a->row_first && !a->dlist_wait_vbl && !a->need_dlist) {
        dl_instruction(a, a->ir);       /* display list DMA off: the same instruction again */
    } else if (active_y && cx == 1 && a->need_dlist) {
        a->dma_kind = ANTIC_DMA_DLIST;
        addr = a->dlist;
        a->dlist = (a->dlist & 0xFC00u) | ((a->dlist + 1) & 0x03FFu);
    } else if (active_y && cx >= 2 && cx <= 5 && (a->dmactl_dma & 0x08)) {
        int p = cx - 2;
        bool single_line = (a->dmactl_dma & 0x10) != 0;
        addr = single_line ? ((uint16_t)(a->pmbase & 0xF8) << 8) + 0x0400u + (uint16_t)(p * 256) + (uint16_t)y
                           : ((uint16_t)(a->pmbase & 0xFC) << 8) + 0x0200u + (uint16_t)(p * 128) + (uint16_t)(y >> 1);
        a->dma_kind = ANTIC_DMA_PLAYER0 + p;
    } else if (active_y && (cx == 6 || cx == 7) && a->need_lms) {
        a->dma_kind = cx == 6 ? ANTIC_DMA_DLIST_LO : ANTIC_DMA_DLIST_HI;
        addr = a->dlist;
        /* JMP (0x01 / 0x41) wraps across 16 bits, normal LMS wraps 1K DLIST counter */
        if ((a->ir & 0x0F) == 1) a->dlist++;
        else a->dlist = (a->dlist & 0xFC00u) | ((a->dlist + 1) & 0x03FFu);
    }
    bool special = a->dma_kind != ANTIC_DMA_NONE;

    /* Playfield DMA clock. It is cleared in vertical blank and on blank and jump lines;
     * otherwise it turns every cycle, on every scan line of the mode line (it addresses the
     * line buffer even where nothing is fetched). */
    if (!active_y || mode < 2) {
        a->pf_clk = 0;
    } else {
        int ring = pf_ring(mode);
        a->pf_clk = (uint8_t)((a->pf_clk << 1) | ((a->pf_clk >> (ring - 1)) & 1));
        int h = pf_hdelay(a), fw = fetch_width(a);
        if (fw && cx == (fw == 1 ? 26 : fw == 2 ? 18 : 10) + h) {
            a->pf_clk |= 1;
            a->lb_addr = 0;                 /* the start always meets the first location */
        }
        if ((fw && cx == (fw == 1 ? 90 : fw == 2 ? 98 : 106) + h) || cx == 106 + h)
            a->pf_clk &= (uint8_t)~1;

        bool first = a->row_first;
        uint16_t pf_addr = 0xFFFF;
        bool bus = false;
        if (mode_is_char(mode) && (a->pf_clk & 0x08) && a->names_n) {
            uint8_t name = a->names[0];
            a->names_n--;
            memmove(a->names, a->names + 1, a->names_n);
            a->pf_req |= 4;
            a->cur_name = name;
            pf_addr &= char_addr(a, mode, name);
            bus = true;
        }
        uint8_t tap = mode_is_char(mode) ? (a->pf_clk & 0x01) : (a->pf_clk & 0x04);
        if (tap) {
            a->lb_wr = a->lb_addr;
            a->lb_addr = (uint8_t)(a->lb_addr == 62 ? 0 : a->lb_addr + 1);
            if (first) {
                a->pf_req |= mode_is_char(mode) ? 1 : 2;
                pf_addr &= a->msc;
                a->msc = (a->msc & 0xF000u) | ((a->msc + 1) & 0x0FFFu);
                bus = true;
            } else {
                pf_got_byte(a, mode, lb_read(a, a->lb_wr));
            }
        }
        if (bus) {
            /* Fetches from cycle 106 on, or with the playfield off, leave the bus to the CPU,
             * but ANTIC still takes in whatever is on it. Overlapping fetches use the AND of
             * their addresses and all take the same byte. */
            if (cx <= 105 && (a->dmactl_dma & 0x03)) {
                addr &= pf_addr;
                if (!special) a->dma_kind = (a->pf_req & 4) ? ANTIC_DMA_CHAR : ANTIC_DMA_PF;
            } else if (!special) {
                a->virt_active = true;
            }
        }
    }

    /* Nine refresh cycles per scan line at 25, 29, ..., 57. One blocked by DMA waits for the
     * next free cycle; a second blocked while one waits is lost. */
    bool ref_due = cx >= 25 && cx <= 57 && ((cx - 25) & 3) == 0;
    if (a->dma_kind != ANTIC_DMA_NONE) {
        if (ref_due) a->ref_pending = true;
    } else if (ref_due || a->ref_pending) {
        if (!ref_due) a->ref_pending = false;
        a->dma_kind = ANTIC_DMA_REFRESH;
        addr = a->refresh_row;
        a->refresh_row = (a->refresh_row + 1) & 0x7F;
        a->ref_active = true;
    }

    a->dma_addr = addr;
    a->halt_active = (a->dma_kind != ANTIC_DMA_NONE);
    compute_an_outputs(a);
}

void antic_complete_dma(antic_t *a, uint8_t data) {
    int mode = a->ir & 0x0F;
    if (a->pf_req & 4) {
        if (mode_is_char(mode))
            pf_load_later(a, 3, char_glyph(a, mode, a->cur_name, data), a->cur_name);
    }
    if (a->pf_req & 3) {
        if (a->lb_wr < 48) a->lb[a->lb_wr] = data;
        pf_got_byte(a, mode, data);
    }
    switch (a->dma_kind) {
    case ANTIC_DMA_DLIST:
        dl_instruction(a, data);
        break;
    case ANTIC_DMA_DLIST_LO:
        /* Held until the high byte arrives: for a jump the display list counter addresses
         * that fetch. */
        a->lms_lo = data;
        break;
    case ANTIC_DMA_DLIST_HI:
        if ((a->ir & 0x0F) == 1)
            a->dlist = (uint16_t)((data << 8) | a->lms_lo);
        else
            a->msc = (uint16_t)((data << 8) | a->lms_lo);
        break;
    default:
        break;
    }
}

bool antic_end_cycle(antic_t *a) {
    /* DMACTL, HSCROL and CHBASE reach the DMA logic two cycles after a write */
    if (a->dmactl_wait && --a->dmactl_wait == 0) a->dmactl_dma = a->dmactl;
    if (a->hscrol_wait && --a->hscrol_wait == 0) a->pf_hscrol = a->hscrol;
    if (a->chbase_wait && --a->chbase_wait == 0) a->chbase_pf = a->chbase;
    /* WSYNC: a write on cycle N pulls RDY low from cycle N+2 (the CPU runs one more cycle)
     * and RDY lets go for cycle 105, where the held read completes. So a write up to cycle 102
     * holds the CPU until 105, one on 103 not at all, one on 104 or later a line more. Each
     * write counts on its own: INC WSYNC writing on 103 and 104 lets the next opcode fetch
     * through on 105 and holds its second cycle to the next line's 105. */
    a->nmist_new = 0;                   /* an NMIRES from the next cycle on clears it */
    if (a->cycle_x == 5) a->dli_vs = a->vscrol;
    if (a->wsync_arm & 1) a->wsync_halt = true;
    a->wsync_arm >>= 1;
    if (a->cycle_x == 104) a->wsync_halt = false;
    if (++a->cycle_x < 114) return false;
    a->cycle_x = 0;

    /* End of the scanline: the row counter counts on (4 bits, wrapping) until it reaches the
     * row's last row, then the next scanline takes a new instruction. */
    a->row_first = a->mode_height == 0;    /* no instruction yet: take one next line */
    if (a->scan_y >= 8 && a->scan_y < 248 && !a->dlist_wait_vbl && a->mode_height > 0) {
        int stop = a->row_stop_vs ? a->vs_latch : ((a->mode_height - 1) & 15);
        if (a->mode_line != stop) {
            a->mode_line = (a->mode_line + 1) & 15;
        } else {
            a->mode_line = 0;
            a->mode_height = 0;
            a->row_stop_vs = false;
            a->row_first = true;
        }
    }
    a->vs_latch = a->vscrol;

    if (a->scan_y == 247)
        a->hires_vbl = mode_is_hires(a->ir & 0x0F) && (a->dmactl_dma & 0x03);
    else if (a->scan_y == 7)
        a->hires_vbl = false;
    if (++a->scan_y >= a->lines) {
        a->scan_y = 0;
        return true;
    }
    return false;
}

uint8_t antic_read(const antic_t *a, uint8_t addr) {
    switch (addr & 0x0F) {
    case 0x0B: {                                    /* VCOUNT */
        /* bits 1-8 of the vertical counter, which counts on during horizontal blank: the
         * next scan line's value reads from cycle 111. On the last line the counter reaches
         * 262 (312 on PAL) on cycle 111 and takes a cycle more to be reset to 0. */
        int y = a->scan_y;
        if (a->cycle_x >= 111) {
            y++;
            if (y >= a->lines && a->cycle_x >= 112) y = 0;
        }
        return (uint8_t)(y >> 1);
    }
    case 0x0C: return a->penh;
    case 0x0D: return a->penv;
    case 0x0F: return a->nmist | 0x1F;              /* NMIST */
    default:   return 0xFF;
    }
}

void antic_write(antic_t *a, uint8_t addr, uint8_t data) {
    switch (addr & 0x0F) {
    case 0x00: a->dmactl = data; a->dmactl_wait = 2; break;
    case 0x01: a->chactl = data; break;
    case 0x02: a->dlist = (a->dlist & 0xFF00u) | data; break;
    case 0x03: a->dlist = ((uint16_t)data << 8) | (a->dlist & 0x00FFu); break;
    case 0x04: a->hscrol = data & 0x0F; a->hscrol_wait = 2; break;
    case 0x05:
        a->vscrol = data & 0x0F;
        if (a->cycle_x >= 1 && a->cycle_x < 109) a->vs_latch = a->vscrol;
        break;
    case 0x07: a->pmbase = data; break;
    case 0x09: a->chbase = data; a->chbase_wait = 2; break;
    case 0x0A: a->wsync_arm |= 2; break;            /* WSYNC: RDY low from cycle N+2 */
    case 0x0E: a->nmien = data & 0xC0; break;       /* NMIEN */
    case 0x0F: a->nmist = (uint8_t)(0x1F | a->nmist_new); break;   /* NMIRES: a bit set this cycle stays */
    default:   break;
    }
}
