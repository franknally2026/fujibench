/* wd1772.h - Western Digital WD1772 floppy disk controller/formatter.
 *
 * Source: the WD1770/1772 data sheet (research/references/atarist/chips/WD1772.pdf, the edition
 * with the command flow charts on pages 49-55). Where that edition and Atari's documents differ,
 * the difference is named where it is used below. Single density and the WD1770 come from the
 * Western Digital 1986 Storage Management Products Handbook (bitsavers), cited below as "HB p. N"
 * with N the PDF page: the WD177X-00 data sheet on HB pp. 26-48 (printed 1-1 to 1-23) and the
 * WD1772-02 data sheet on HB pp. 52-75.
 *
 * Parts: the WD1770 and WD1772 differ in their step rates (HB p. 26: "WD1770/WD1773 =
 * standard 179X step rates, WD1772 = faster step rates"; the r1r0 table on HB p. 31; for the
 * head settle time see wd1772.c, 30 ms on the WD1770, 15 ms on the WD1772). Both have
 * /DDEN on pin 26 and do single (FM) and double (MFM) density: "This input pin selects either
 * single (FM) or double (MFM) density. When DDEN = 0, double density is selected (internal
 * pull-up)" (HB p. 28 for the WD177X-00, the same on HB p. 54 for the WD1772-02).
 *
 * The model runs one step per CLK cycle (8 MHz on the Atari ST). Everything it sees of the drive
 * comes in on the drive pins each cycle and everything it does to the drive goes out on them:
 *   in:  /RD (raw read pulses), /IP, /TR00, /WPRT, /DDEN
 *   out: STEP, DIRC, MO, WG, WD
 * The host side is the register file: wd1772_peek() gives what a read of a register puts on
 * DAL0-7, wd1772_read() applies the read's side effects (status read clears INTRQ, data read
 * clears DRQ), wd1772_write() loads a register. The block in src/blocks/wd1772 puts these on the
 * chip's pins.
 *
 * Read path (MFM, /DDEN low): a digital data separator recovers the 2 us MFM bit cells (16 CLK)
 * from the falling edges of /RD and shifts them into a 16 bit register. The address mark
 * detector looks there for the A1 sync byte with its missing clock (raw 0x4489) and the C2 with
 * its missing clock (raw 0x5224); finding one sets the byte boundary. Every 16 cells after that a
 * byte is decoded from the data cells. ID fields and data fields are found by three A1 marks
 * followed by FE (ID), FB (data) or F8 (deleted data). CRC-CCITT preset to FFFF covers the A1
 * marks, the mark byte and the field, as the data sheet says ("all information starting with the
 * address mark").
 *
 * Read path (FM, /DDEN high): the same separator at 4 us cells (32 CLK; 125 kbit/s at 8 MHz,
 * HB p. 26), each data bit a clock cell and a data cell. The marks are the bytes written with a
 * clock other than FF (HB p. 38, write track table): FE (ID) and F8-FB (data, F8 deleted) with
 * clock C7, FC (index) with clock D7. The detector looks for those 16 cells; a mark sets the
 * byte boundary and is itself the address mark (no A1 prefix in FM), so the CRC, preset to FFFF,
 * starts with the mark byte.
 *
 * Write path: with WG high the controller clocks its own cells (2 us MFM, 4 us FM) and puts a
 * pulse on WD for every cell holding a 1 (clock or data): in MFM the A1/C2 marks with their clock
 * pulse left out, in FM the marks with their C7/D7 clock and everything else with clock FF.
 *
 * Not done: write precompensation (the P flag is accepted and ignored; HB p. 30: 125 ns in MFM,
 * none in FM). */
#ifndef WD1772_H
#define WD1772_H

#include <stdint.h>
#include <stdbool.h>

/* Status register bits */
#define WDS_BUSY      0x01
#define WDS_DRQ       0x02   /* type II/III: data request; type I: index */
#define WDS_INDEX     0x02
#define WDS_LOST      0x04   /* type II/III: lost data; type I: track 00 */
#define WDS_TRACK0    0x04
#define WDS_CRC       0x08
#define WDS_RNF       0x10   /* type II/III: record not found; type I: seek error */
#define WDS_SEEK      0x10
#define WDS_SPINUP    0x20   /* type I: spin-up done; type II/III read: deleted data mark */
#define WDS_RECTYPE   0x20
#define WDS_WPROT     0x40
#define WDS_MOTOR     0x80

/* Timing at the ST's 8 MHz CLK */
#define WD_CLK_PER_MS        8000
#define WD_CELL_CLKS         16      /* one MFM cell: 2 us */
#define WD_BYTE_CLKS         (16 * WD_CELL_CLKS)
#define WD_STEP_PULSE_CLKS   32      /* "a 4 us (MFM) ... pulse" */
#define WD_DIRC_LEAD_CLKS    192     /* "DIRC is valid 24 us before the first stepping pulse" */
#define WD_SETTLE_1770_CLKS  (30 * WD_CLK_PER_MS)   /* head settle (V in type I, E in II/III): WD1770 */
#define WD_SETTLE_1772_CLKS  (15 * WD_CLK_PER_MS)   /* WD1772: HB p. 31 "(1772 Add 15ms Delay", p. 57 */
#define WD_SPINUP_INDEX      6       /* "wait 6 revolutions" */
#define WD_VERIFY_INDEX      5       /* "within 5 revolutions" (verify, type II/III search) */
#define WD_MOTOR_OFF_INDEX   9       /* "remains idle for 9 revolutions" (1986 handbook): see wd1772.c */
#define WD_WRITE_PULSE_CLKS  4       /* width of a WD pulse: inferred, not in the data sheet on disk */

/* Single density (/DDEN high), HB p. 48 and p. 31: STEP pulse 8 us, DIRC setup 48 us; HB p. 26:
 * 125 kbit/s, a 4 us cell; HB p. 47: write data pulse width 1.38 us in FM (11 CLK). */
#define WD_FM_CELL_CLKS        32
#define WD_FM_BYTE_CLKS        (16 * WD_FM_CELL_CLKS)
#define WD_FM_STEP_PULSE_CLKS  64
#define WD_FM_DIRC_LEAD_CLKS   384
#define WD_FM_WRITE_PULSE_CLKS 11

/* The part: the r1r0 step rates (HB p. 31). Set before power-on; wd1772_power_on() keeps it. */
enum { WD_PART_1772 = 0, WD_PART_1770 = 1 };

/* What the drive pins say this cycle, already turned to "active" (true = the pin is low for the
 * active-low ones). */
typedef struct {
    bool rd;      /* /RD low: a read pulse */
    bool ip;      /* /IP low: index hole */
    bool tr00;    /* /TR00 low: head on track 0 */
    bool wprt;    /* /WPRT low: write protected */
    bool mfm;     /* /DDEN low */
} wd1772_in_t;

typedef struct {
    /* Registers */
    uint8_t status, command, track, sector, data, dsr;
    bool    drq, intrq;
    bool    intrq_hold;      /* D8 (immediate interrupt) holds INTRQ until a D0 */
    uint8_t irq_cond;        /* force interrupt conditions I0-I3 still armed */
    bool    type1;           /* the status register shows type I bits */
    int     part;            /* WD_PART_1772 or WD_PART_1770 */
    bool    fm;              /* /DDEN high (single density) as last clocked */

    /* Drive outputs */
    bool    mo, step, dirc, wg, wd;

    /* Command engine */
    int      op, phase;
    int32_t  wait;           /* CLK cycles until the timed phase ends; 0 = not timing */
    int      index_count;    /* index pulses seen in the current phase */
    int      idle_index;     /* index pulses since the last command ended (motor off) */
    bool     ip_prev;
    bool     in_tr00, in_wprt; /* the drive pins as last clocked */
    int      steps;          /* step pulses issued by the current command */
    bool     dir_in;
    bool     first_step;
    int      step_hi;        /* CLK cycles left of the STEP pulse */
    int      byte_count, field_len, id_pos;
    int      am_count;       /* consecutive A1 marks just read */
    uint16_t crc;
    uint8_t  idfield[6];
    uint8_t  crcbuf[2];

    /* Data separator and address mark detector */
    bool     rd_prev;
    int      sep_phase;      /* CLK cycles into the current cell */
    bool     sep_pulse;      /* a pulse fell in the current cell */
    uint16_t raw;            /* the last 16 cells, newest in bit 0 */
    int      raw_bits;       /* cells since the last byte boundary */

    /* Write side */
    uint16_t wr_raw;         /* the 16 cells of the byte going out, next in bit 15 */
    int      wr_cell;        /* cells of wr_raw already sent */
    int      wr_clk;         /* CLK cycles into the current cell */
    bool     wr_last_data;   /* last data bit written, for the MFM clock rule */
    int      wr_crc_pending; /* write track: CRC bytes still to send after an F7 */
} wd1772_t;

/* Power-on state; keeps f->part. */
void    wd1772_power_on(wd1772_t *f);
/* /MR low: the data sheet's "resets the device and initializes the status register". */
void    wd1772_master_reset(wd1772_t *f);
/* The byte a read of register reg (A1A0) drives onto DAL0-7, without side effects. */
uint8_t wd1772_peek(const wd1772_t *f, const wd1772_in_t *in, int reg);
/* The end of a read of register reg: clears INTRQ (status) or DRQ (data). */
void    wd1772_read(wd1772_t *f, int reg);
void    wd1772_write(wd1772_t *f, int reg, uint8_t val);
/* One CLK cycle. */
void    wd1772_clock(wd1772_t *f, const wd1772_in_t *in);

/* CRC-CCITT (x^16 + x^12 + x^5 + 1), MSB first, as the data sheet gives it. */
uint16_t wd1772_crc16(uint16_t crc, uint8_t byte);
/* The 16 MFM cells of a byte after a byte ending in data bit `prev`; for the marks pass
 * missing = 0x0020 (A1: the clock between bits 4 and 5) or 0x0080 (C2: between bits 3 and 4),
 * else 0. Bit 15 goes out first. */
uint16_t wd1772_mfm(uint8_t byte, bool prev, uint16_t missing);
/* The 16 FM cells of a byte with the given clock bits (FF for data, C7 or D7 for the marks):
 * clock bit 7, data bit 7, clock bit 6 ... data bit 0, bit 15 going out first. */
uint16_t wd1772_fm(uint8_t byte, uint8_t clock);

#endif
