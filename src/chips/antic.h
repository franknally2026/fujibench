/* antic.h - Atari CO12296 ANTIC (Alphanumeric Television Interface Controller, A302).
 *
 * ANTIC is a second microprocessor on the CPU card that shares the 6502's
 * 16-bit address bus and 8-bit data bus:
 *   - Divides 3.58 MHz OSC into FPHI0 (pin 35) and PHI0 (pin 34);
 *   - Pulls /HALT (pin 9) low during PHI2 before a stolen DMA or DRAM refresh
 *     cycle, disabling Z303/Z304 (74LS244) so ANTIC can drive A0..A15 itself;
 *   - Pulls RDY (pin 15) low on WSYNC ($D40A) until horizontal blank;
 *   - Pulls /REF (pin 8) low during DRAM refresh cycles so all three 16K RAM
 *     cards pulse /RAS without enabling their 74LS244 data buffers;
 *   - Sends 3-bit video symbols on AN0..AN2 (pins 2, 3, 5) at 3.58 MHz (FPHI0)
 *     to GTIA pins 18..20;
 *   - Combines VBI, DLI, and physical /RNMI (pin 6, SYSTEM RESET button) into
 *     NMIST ($D40F) and drives /NMI (pin 7). */
#ifndef ANTIC_H
#define ANTIC_H

#include <stdint.h>
#include <stdbool.h>

enum {
    ANTIC_DMA_NONE = 0,
    ANTIC_DMA_REFRESH,
    ANTIC_DMA_DLIST,
    ANTIC_DMA_DLIST_LO,
    ANTIC_DMA_DLIST_HI,
    ANTIC_DMA_PF,
    ANTIC_DMA_CHAR,
    ANTIC_DMA_MISSILE,
    ANTIC_DMA_PLAYER0,
    ANTIC_DMA_PLAYER1,
    ANTIC_DMA_PLAYER2,
    ANTIC_DMA_PLAYER3,
};

typedef struct {
    /* Registers ($D400-$D40F) */
    uint8_t dmactl;
    /* DMACTL as the DMA logic sees it, two cycles after a write (ANTIC has /HALT down before
     * the cycle it takes) */
    uint8_t dmactl_dma, dmactl_wait;
    uint8_t chactl;
    uint16_t dlist;
    uint8_t hscrol;
    uint8_t vscrol;
    uint8_t pmbase;
    uint8_t chbase;
    uint8_t nmien;
    uint8_t nmist;
    uint8_t penh, penv;

    /* Beam & scanline state (114 cycles/line; 262 lines/frame on the NTSC chip CO12296,
     * 312 on the PAL chip CO14887) */
    int     scan_y;         /* 0..lines-1 */
    int     lines;          /* 262 or 312 */
    int     vsync_y;        /* first of the three vertical sync lines: 251 or 275 */
    int     cycle_x;        /* 0..113 */
    bool    wsync_halt;     /* RDY (pin 15) low in this cycle */
    uint8_t dli_vs;         /* VSCROL as the DLI check took it, at the end of cycle 5 */
    uint8_t wsync_arm;      /* WSYNC writes on their way to RDY: bit n: RDY falls n+1 cycle ends on */

    /* Display List execution state */
    uint8_t ir;             /* current Display List instruction byte */
    int     mode_line;      /* the row counter (4 bits): scanline within the mode row, from VSCROL
                             * on the first row of a vertically scrolled region */
    int     mode_height;    /* scanlines in the mode row; the row ends at row mode_height - 1 */
    bool    row_first;      /* this scanline took a new Display List instruction */
    bool    row_stop_vs;    /* the row after a scrolled region: it ends at row VSCROL instead */
    uint8_t vs_latch;       /* VSCROL as the row-end check sees it (writes from cycle 109 on count
                             * from the next scanline) */
    bool    dlist_wait_vbl; /* JVB (0x41) waiting for next frame */
    bool    need_dlist;     /* fetch next Display List instruction on this scanline */
    bool    need_lms;       /* current IR has LMS (bit 6): fetch 2-byte MSC */
    uint16_t msc;           /* Memory Scan Counter (playfield VRAM pointer) */
    uint8_t  lms_lo;        /* low byte of an LMS or jump address until its high byte arrives */

    /* Playfield DMA clock: an 8-bit shift register whose ring is 2, 4 or 8 bits long by the
     * mode's fetch rate. A bit is injected at playfield start and cleared at playfield stop;
     * taps at bit 0, 2 and 3 request character name, bitmap and character data fetches. */
    uint8_t pf_clk;
    uint8_t pf_hscrol;      /* HSCROL as the playfield logic sees it, two cycles after a write */
    uint8_t hscrol_wait;
    uint8_t chbase_pf, chbase_wait;   /* CHBASE likewise */
    uint8_t pf_req;         /* this cycle's playfield fetches: 1 name, 2 bitmap, 4 character data */
    bool    virt_active;    /* playfield fetch with the bus not taken: ANTIC still latches it */
    bool    ref_pending;    /* a refresh cycle blocked by DMA, waiting for a free cycle */

    /* Line buffer: 48 bytes on a 63-step address counter (steps 48-62 have no RAM) */
    uint8_t lb[48];
    uint8_t lb_addr;
    uint8_t lb_wr;          /* line buffer address of this cycle's name or bitmap fetch */
    uint8_t names[4];       /* character names on their way to the data fetch, three cycles on */
    uint8_t names_n;
    uint8_t cur_name;       /* the name of this cycle's character data fetch */

    /* Playfield shift register: data reaches it three (character) or four (bitmap) cycles
     * after its fetch, then shifts 1 or 2 bits every 1, 2 or 4 color clocks by mode. */
    uint8_t ld_data[8], ld_attr[8];
    bool    ld_due[8];
    uint8_t sr, sr_attr, sr_phase;
    bool    hires_vbl;      /* line 247 was hires: vertical blank and sync stay off in the playfield */
    uint8_t an_late;        /* last symbol, for the extra color clock of an odd HSCROL */

    /* DRAM refresh row counter */
    uint8_t refresh_row;

    /* Per-cycle bus & pin outputs */
    int      dma_kind;      /* ANTIC_DMA_* for current cycle */
    uint16_t dma_addr;      /* address ANTIC drives when /HALT is low */
    bool     halt_active;   /* true during stolen cycle (/HALT pin 9 driven LOW) */
    bool     ref_active;    /* true during refresh cycle (/REF pin 8 driven LOW) */
    bool     nmi_pulse;     /* /NMI pin 7 driven LOW for 2 cycles on NMI trigger */
    int      nmi_hold;
    uint8_t  nmist_new;     /* NMIST bits set this cycle: an NMIRES write in the same cycle loses */
    uint8_t  nmi_want;      /* the VBI/DLI flagged on cycle 7, sent on cycle 8 if NMIEN lets it */
    uint8_t  nmi_req;       /* ... and NMIEN let it through as cycle 7 started */
    bool     nmi_late;      /* NMIEN let it through only by a write on cycle 7: /NMI on cycle 9 */
    uint8_t  rnmi_prev;     /* edge detector on pin 6 (/RNMI) */
    uint8_t  lp_prev;       /* edge detector on pin 4 (/LP) */

    /* Two 3-bit AN0..AN2 symbols emitted during PHI1 and PHI2 of this cycle */
    uint8_t  an_phi1;
    uint8_t  an_phi2;

    /* Register read output on D0..D7 */
    bool     out_en;
    uint8_t  out_data;
} antic_t;

void    antic_init(antic_t *a);
void    antic_reset(antic_t *a);

/* Plan the upcoming cycle (0..113 of scan_y 0..261): decides whether ANTIC
 * steals the bus (/HALT low, /REF low, dma_addr), updates VBI/DLI/RNMI, and
 * computes the two AN0..AN2 color-clock symbols for GTIA. */
void    antic_begin_cycle(antic_t *a, int rnmi_pin, int lp_pin);

/* Latch the byte read from the physical data bus D0..D7 at the end of PHI2
 * during an ANTIC DMA cycle (halt_active), or a virtual one (virt_active): a playfield fetch
 * the hardware keeps off the bus, which takes in whatever the bus carries. */
void    antic_complete_dma(antic_t *a, uint8_t bus_data);

/* Advance beam counters to the next cycle (returns true at end of frame). */
bool    antic_end_cycle(antic_t *a);

uint8_t antic_read(const antic_t *a, uint8_t addr);
void    antic_write(antic_t *a, uint8_t addr, uint8_t data);

/* Make this the PAL chip (CO14887) or the NTSC chip (CO12296). */
void antic_set_pal(antic_t *a, bool pal);

#endif
