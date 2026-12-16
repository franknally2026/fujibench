/* wd279x.h - Western Digital WD279X-02 floppy disk formatter/controller: WD2791, WD2793, WD2795,
 * WD2797.
 *
 * Source: the WD279X-02 data sheet in the WD 1984 Storage Management Products handbook
 * (refs/drives/1050/bitsavers-wd1984-storage/wd1984storageProducts_01.pdf, PDF pages 121-142;
 * the WD279X application note follows on PDF pages 143-146). "p.N" below is the PDF page. Where
 * the Altirra Hardware Reference Manual (HRM, refs/drives/1050/altirra-hw-ref-manual/) documents
 * behaviour the data sheet leaves open, it is named where it is used.
 *
 * The family (p.121, p.124 feature table): all four do FM and MFM and have the on-chip PLL data
 * separator and write precompensation. 2791 and 2795 have an inverted (active low) data bus,
 * 2793 and 2797 a true one; 2791/2793 have /ENMF on pin 25 (an internal divide by two of CLK),
 * 2795/2797 have SSO (side select out) there, and read bits 1 and 3 of the Type II commands as
 * U (update SSO) and L (sector length table) where the 2791/2793 read C (side compare enable) and
 * S (side to compare) (p.127 Table 1, p.132).
 *
 * The model works on true register and disk values; the block (src/blocks/wd279x) inverts DAL on
 * the 2791/2795. It is stepped on each edge of CLK (wd279x_clk). With /ENMF low on a 2791/2793
 * the internal clock is CLK / 2 (p.123 pin 25, p.126 clock table). All timing is counted in
 * internal clock cycles, so the data sheet's "times double when CLK = 1 MHz" (p.128, p.136,
 * p.140) is automatic: the 15 ms head settle and E delay are 30000 cycles, the step rates 6000,
 * 12000, 20000, 30000 cycles (p.128 Table 3), an MFM write cell 2 cycles and an FM cell 4.
 *
 * Read path: the analog PLL data separator is modelled in time, not in clock cycles. A RAW READ
 * leading edge (wd279x_raw_read) is placed at its time in nanoseconds; the VCO, nominally
 * 4.0 MHz (p.140), divided by 8, 16 or 32 (RCLK, by /DDEN and 5/8, p.140) gives the read
 * windows (half an RCLK period each); a pulse in a window is a 1 cell. The phase detector pumps
 * the VCO up for a pulse early in its window and down for a late one (p.128 PUMP; the WD1691
 * description of the same detector, PDF p.149), the pump time being the phase difference up to a
 * quarter of a window (PU/PD time on, p.140). PUMP is the VCO's input (p.128): during a pump
 * pulse the VCO runs at the end of its +-25 % swing (Pump Up/Pump Down rows, p.140), between
 * pulses at the voltage of the loop filter's capacitor, which each pulse moves towards the rail
 * (the data sheet's lag-lead filter, p.128). So a free-running centre (the C36 trimmer on the
 * 1050) a quarter off the data rate cannot lock at all, and one some 10 % off locks only while
 * the disk turns near its speed. RPW sets the internal read pulse the detector compares with
 * the window; the data sheet's adjustment (p.128, p.142) makes it 1/8 of the read clock period,
 * and a different width moves the point the loop locks the pulses to by half the difference
 * (the "proper phasing" of p.128), narrowing the margin on one side.
 * See wd279x.c for what in this is the model's own choice.
 *
 * Write path: with WG high the controller clocks its own cells from CLK and puts out a WD pulse
 * per 1 cell, address marks with their missing clocks (p.134 table). With ENP high in MFM each
 * pulse is moved early or late by the precompensation time and is three times that wide (p.126,
 * p.140 WPW rows); the exact time of every WD pulse is kept (wd_pulse_ns) beside the pin, whose
 * level only changes at CLK edges. */
#ifndef WD279X_H
#define WD279X_H

#include <stdint.h>
#include <stdbool.h>

/* Status register bits (p.141 Table 4, p.142) */
#define WD279X_S_BUSY      0x01
#define WD279X_S_DRQ       0x02   /* type II/III; type I: INDEX */
#define WD279X_S_INDEX     0x02
#define WD279X_S_LOST      0x04   /* type II/III; type I: TRACK 00 */
#define WD279X_S_TRACK0    0x04
#define WD279X_S_CRC       0x08
#define WD279X_S_RNF       0x10   /* type II/III; type I: SEEK ERROR */
#define WD279X_S_SEEK      0x10
#define WD279X_S_RECTYPE   0x20   /* read sector; type I: HEAD LOADED */
#define WD279X_S_HEAD      0x20
#define WD279X_S_WPROT     0x40
#define WD279X_S_NOTREADY  0x80

/* Timing in internal clock cycles (CLK, or CLK / 2 with /ENMF low on a 2791/2793) */
#define WD279X_SETTLE_CYCLES   30000   /* 15 ms at 2 MHz: Type I verify settle, Type II/III E (p.128) */
#define WD279X_DIRC_LEAD       24      /* TDIR 12 us at 2 MHz, direction to first step (p.140) */
#define WD279X_STEP_MFM        4       /* TSTP: 2 us (MFM) / 4 us (FM) at 2 MHz (p.128, p.140) */
#define WD279X_STEP_FM         8
#define WD279X_SYNC_MFM        12      /* command to busy: 6 us MFM / 12 us FM at 2 MHz (p.136) */
#define WD279X_SYNC_FM         24
#define WD279X_VERIFY_INDEX    5       /* verify and Type II searches: 5 revolutions (p.129, p.131) */
#define WD279X_ADDRESS_INDEX   6       /* Read Address: "HAVE 6 INDEX HOLES PASSED" (p.136 flow chart) */
#define WD279X_UNLOAD_INDEX    15      /* HLD drops after 15 idle index pulses (p.129) */

/* The analog adjustments: the parts on pins 18 (RPW), 23 (PUMP), 26 (VCO) and 33 (WPW). The
 * defaults (wd279x_analog_default) are an adjusted chip for 5 1/4" drives with 5/8 low. */
typedef struct {
    double vco_hz;      /* VCO free-running centre (pin 26 capacitor): 4.0 MHz adjusted (p.140, p.142) */
    double rpw_ns;      /* internal read pulse in MFM (pin 18); FM is twice (p.140 RPW rows) */
    double precomp_ns;  /* write precompensation (pin 33), 100-300 ns (p.128, p.140) */
    double loop_gain;   /* the PUMP filter: 1 = the data sheet's 5 1/4" filter; it divides the time
                           constant, 0 = no capacitor charge (open filter) */
} wd279x_analog_t;

/* The inputs as they stand, each turned to "active" */
typedef struct {
    bool mr;        /* /MR low */
    bool ip;        /* /IP low: index hole */
    bool tr00;      /* /TR00 low: head on track 0 */
    bool wprt;      /* /WPRT low: write protected */
    bool ready;     /* READY high */
    bool hlt;       /* HLT high: head engaged */
    bool mfm;       /* /DDEN low */
    bool enp;       /* ENP high: write precompensation */
    bool eight;     /* 5/8 high: 8" data separation */
    bool enmf;      /* /ENMF low: internal CLK / 2 (2791/2793 only) */
    bool test;      /* /TEST low: adjustment mode */
} wd279x_in_t;

#define WD279X_PULSES 16

typedef struct {
    int variant;                    /* 2791, 2793, 2795, 2797 */
    wd279x_analog_t an;

    /* Registers */
    uint8_t status, cr, tr, sr, dr, dsr;
    uint8_t exec;                   /* the command being carried out (cr may be rewritten while busy) */
    bool    drq, intrq, intrq_hold;
    uint8_t irq_cond;               /* force interrupt conditions I0-I3 armed */
    bool    type1;                  /* the status register shows Type I bits */

    /* Outputs */
    bool step, dirc, hld, tg43, wg, wd, sso;
    int  pump;                      /* PUMP: +1 up (high), -1 down (low), 0 high impedance */

    /* Inputs as last clocked */
    wd279x_in_t in;
    bool    mr_prev, ip_prev, ready_prev;
    bool    ext_vco;                /* /MR released with /TEST low: external VCO mode (p.128) */

    /* Clock */
    double  t_ns;                   /* time of the last CLK edge */
    double  half_ns;                /* half an internal cycle, as the edges show it */
    double  last_ht_ns;
    bool    have_t;
    bool    div_phase;              /* /ENMF divider */
    uint64_t hticks;                /* internal half cycles since power on */

    /* Command engine */
    int      op, phase, stage;
    int32_t  wait;                  /* internal cycles until the timed phase ends */
    int      index_count, idle_index;
    int      steps;
    bool     dir_in, first_step, restore;
    int      step_hi;
    int      byte_count, field_len, id_pos, am_count;
    int      dam_cells;             /* cells since the ID CRC while looking for the data mark */
    uint16_t crc;
    uint8_t  idf[6], crcb[2];
    bool     index_seen;            /* write track: an index pulse since writing began */

    /* PLL data separator */
    bool     pll_on;
    double   win_end, win_len;      /* current read window */
    double   v;                     /* VCO control, -1..+1 = -25 %..+25 % (the loop filter capacitor) */
    bool     win_pulse, rclk;
    double   pq[WD279X_PULSES];     /* RAW READ leading edges not yet taken */
    int      npq;
    double   pump_end, last_pulse_ns;
    uint64_t cells;                 /* windows ended since power on */

    /* Address mark detector and data shift register */
    uint16_t raw;
    int      raw_bits;

    /* Write side */
    uint8_t  wcell[64];             /* cells to go out, a ring */
    int      wc_head, wc_n;
    int      wr_ht;                 /* half cycles into the current cell */
    bool     wr_end;                /* no more bytes: drain and stop */
    bool     wr_prev;               /* last data bit written, for the MFM clock rule */
    int      wr_since_one;          /* cells since the last 1 cell went out (for precompensation) */
    int      wr_crc_left;           /* write track: CRC bytes still to send after F7 */
    uint8_t  wr_crc_lo;             /* write track: the low CRC byte to send */
    bool     wr_after_crc;          /* write track: the byte before was a CRC from F7 (HRM) */
    int      wr_k;                  /* write sector: bytes produced */
    struct { uint64_t at; int width; double ns; } wq[4];   /* WD pulses scheduled */
    int      nwq;
    int      wd_left;               /* half cycles left of the WD pulse on the pin */
    double   wd_pulse_ns;           /* exact time of the latest WD pulse */
    uint32_t wd_pulses;             /* WD pulses put out since power on */

    /* The levels on the output pins whose function /TEST changes (p.126): DIRC, TG43, WG, WD */
    bool     pin_dirc, pin_tg43, pin_wg, pin_wd;
} wd279x_t;

/* Power on: registers cleared, idle, the analog parts adjusted (wd279x_analog_default). */
void    wd279x_init(wd279x_t *f, int variant);
void    wd279x_analog_default(wd279x_analog_t *a);
/* The byte a read of register reg (A1A0) puts on DAL (true sense), without side effects. */
uint8_t wd279x_peek(const wd279x_t *f, const wd279x_in_t *in, int reg);
/* The end of a register read: status clears INTRQ, data clears DRQ (p.125, p.136). */
void    wd279x_read(wd279x_t *f, int reg);
void    wd279x_write(wd279x_t *f, int reg, uint8_t val);
/* A RAW READ leading (falling) edge at time t_ns, no earlier than the last CLK edge. */
void    wd279x_raw_read(wd279x_t *f, double t_ns);
/* A CLK edge at time t_ns. */
void    wd279x_clk(wd279x_t *f, const wd279x_in_t *in, bool rising, double t_ns);
/* The sector length the chip takes for ID length code `code` under the command it runs. */
int     wd279x_sector_length(const wd279x_t *f, uint8_t cmd, uint8_t code);

#endif
