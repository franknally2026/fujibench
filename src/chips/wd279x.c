/* wd279x.c - Western Digital WD279X-02 floppy disk controller (see wd279x.h).
 *
 * The command engine follows the data sheet's flow charts (PDF pages of the 1984 handbook):
 *   Type I   (p.129-130): set busy, reset CRC, seek error, DRQ, INTRQ; HLD from h; Restore loads
 *            FF into TR and 0 into DR; the loop A/B/C compares TR with DR, sets the direction,
 *            updates TR (Step/Step-in/Step-out only with T = 1), and with the head at track 0
 *            stepping out loads 0 into TR and stops, else issues one STEP pulse and waits the
 *            r1r0 rate. The verify sequence D: with V = 1, HLD on, 15 ms (30000 cycles), wait for
 *            HLT, then the first ID with TR's track and a good CRC ends the command; a bad CRC
 *            sets the CRC bit and the search goes on; 5 index holes set Seek Error.
 *   Type II  (p.131-132): set busy, reset DRQ, lost data, RNF, S5, S6; not ready: interrupt;
 *            SSO from U (2795/2797); HLD; E: 15 ms; HLT; TG43 = TR > 43; write protect; the ID
 *            search (track, sector, side, CRC) for 5 index holes; read: the data mark within 30
 *            (FM) or 43 (MFM) bytes of the ID CRC (p.132), record type to S5, the data, CRC;
 *            write: 2 bytes, DRQ, 8 bytes, DRQ served or Lost Data, 1 byte, (MFM: 11 more), WG
 *            on, 6 (FM) or 12 (MFM) bytes of 00, the data mark from a0, the data, CRC, FF, WG off.
 *            m = 1: the sector register goes up by one and the search starts again (p.131).
 *   Type III (p.133-136): Read Address (the next ID's 6 bytes, the track to SR, CRC; RNF after 6
 *            index holes), Read Track (index to index, the address mark detector always on, a
 *            mark resynchronises the bytes), Write Track (DRQ at once, 3 byte times for the
 *            first byte or Lost Data, the leading edge of the index pulse, index to index, the
 *            F5-FE table of p.134 in FM and MFM).
 *   Type IV  (p.135-136): force interrupt; busy: the command ends, busy reset, the rest of the
 *            status kept; idle: busy reset, the status cleared and Type I. I0/I1 READY edges,
 *            I2 every index pulse, I3 at once, held until a D0.
 *
 * Choices where the sources leave room, or disagree:
 *   - Restore with no TR00 (p.129 text vs p.130 chart): the chart's arithmetic (TR from FF down
 *     to DR = 0) gives exactly the 255 steps the text names; when TR reaches DR without TR00 the
 *     model sets Seek Error as the text says and then goes to the verify sequence ("A
 *     verification operation takes place if the V flag is set", p.129 and the application note
 *     p.144). A successful verify does not clear it (the chart's verify only resets CRC).
 *   - Write Track in FM, FD: the table (p.134) writes FD with clock FF, the chart (p.134) puts FD
 *     with F8-FB and FE (clock C7, CRC preset). The model follows the table. F5 and F6 in FM are
 *     "not allowed" in the table; the chart writes them as data with clock FF, as here.
 *   - Write Track CRC (HRM 10.8 "Writing CRC bytes"): the CRC runs over every byte written, the
 *     CRC bytes too; an F7 right after the two CRC bytes of an F7 is written as a plain F7 byte.
 *     An MFM F5 leaves the generator as three A1 from FFFF leave it, the state the reading side
 *     starts the field with (p.124 "starting with the address mark", p.138 "3 bytes of A1").
 *   - Data marks: F8-FB are taken in both densities (HRM "the FDC also supports $F9 and $FA");
 *     S5 is the inverse of the mark's bit 1, so F8/F9 read as deleted (HRM: the 279X reports
 *     only that bit, $F8 giving status $20, which the 1050 sends inverted as $DF).
 *   - Status bits reset at the start of Read Address / Read Track: the chart (p.135) resets bits
 *     2, 4, 5; the model also clears what Table 4 (p.141) fixes at 0 for the command (S3 and S6
 *     for Read Track, S6 for Read Address, S3 for Write Track) and DRQ, which every other
 *     command's chart resets.
 *   - The 2795/2797 compare SSO with the side byte's LSB in Type II searches ("The chip compares
 *     the SSO to the ID field", p.132), with no C flag; Read Address and verify do not compare.
 *   - Not Ready while /MR is low: the pin table (p.122) says S7 is reset during MR, the status
 *     table (p.141) that it is ORed with MR; the model takes the pin table.
 *   - A command written while busy (not a force interrupt) is loaded into the command register,
 *     and Type I stepping takes its rate from there at each step: the application note's "a
 *     quicker stepping rate can be written to the command register after a MR, in which case the
 *     remaining steps will occur at the faster programmed rate" (p.143). Nothing else of the
 *     running command changes.
 *   - The required programmed I/O delays (p.136: busy valid 6/12 us, status bits 14/28 us after a
 *     command at 2 MHz) are taken as the time the command takes to start: the status register
 *     keeps its old contents (busy clear) for 12 (MFM) / 24 (FM) cycles after the write.
 *   - DRQ for the last data byte of Write Sector: not raised (no byte follows it).
 *   - Write precompensation direction: the data sheet gives the amount (WPW) but not which
 *     pulses move (the FD179X sheet only says "depending upon the previous bit pattern"). The
 *     model moves a pulse towards its nearer neighbour (early when the previous transition is
 *     closer than the next, late when the next is closer), the direction that cancels the peak
 *     shift of close transitions. Its WD pulse is three times the precompensation wide (p.126,
 *     p.140). The pin shows the shift only to half a cycle; wd_pulse_ns is exact.
 *   - The PLL: the VCO range (+-25 %), the dividers, the PU/PD limit and the RPW adjustment point
 *     are the data sheet's. The loop: PUMP is the VCO's input (p.128), so while a pump pulse is
 *     driven the VCO runs at the end of its swing (the proportional part, with no gain of its
 *     own), and between pulses at the filter capacitor's voltage, which each pulse moves towards
 *     the rail with the time constant of the data sheet's 5 1/4" filter (1 kohm, 0.22 uF:
 *     220 us; loop_gain divides it). The 1050's filter is C35 0.22 uF on pin 23 (AKH sheet 2);
 *     whether a series resistor is fitted is not legible there [uncertain]. The detector's
 *     asymmetry "by a factor of two, in favor of a PUMP UP condition" for random data (p.128) is
 *     not modelled.
 *   - /TEST low: DIRC carries RCLK, TG43 the read pulse one-shot, WG is held off (p.126,
 *     p.128); WD carries a pulse every MFM cell [the period of that stream is not given].
 *     /MR released with /TEST low selects the external VCO mode (p.128): the model then has no
 *     read clock (no VCO input is modelled) and reads nothing.
 *   - The 8/16 us wait after a force interrupt before the next command (p.136) is not modelled. */
#include "wd279x.h"
#include "wd1772.h"     /* the CRC-CCITT and the MFM cell coding are the same in both families */

#include <math.h>
#include <string.h>

enum { OP_NONE = 0, OP_TYPE1, OP_READ, OP_WRITE, OP_READ_ADDR, OP_READ_TRACK, OP_WRITE_TRACK };

enum {
    PH_IDLE = 0,
    PH_SYNC,         /* the command was written; it starts after the internal sync */
    PH_DIRC,         /* DIRC set, waiting before the first STEP pulse */
    PH_STEP_WAIT,    /* STEP pulse issued, waiting out the step rate */
    PH_SETTLE,       /* the 15 ms of the verify sequence or of the E flag */
    PH_HLT,          /* waiting for HLT */
    PH_FIND_ID,      /* looking for an ID address mark */
    PH_ID,           /* the 6 bytes after it */
    PH_FIND_DAM,
    PH_DATA,
    PH_CRC,
    PH_WR_GAP,       /* write sector: counting bytes after the ID */
    PH_WRITING,
    PH_WT_FIRST,     /* write track: 3 byte times for the first DRQ */
    PH_WAIT_INDEX,   /* read/write track: the leading edge of the index pulse */
    PH_TRACK_R,
    PH_TRACK_W,
};

/* Table 3 (p.128), 1 MHz column = cycles at any clock */
static const int32_t step_cycles[4] = { 6000, 12000, 20000, 30000 };

/* The loop filter's time constant: the data sheet's lag-lead filter (p.128: 1 kohm with 0.1 uF
 * for 8", the capacitor doubled to 0.2-0.22 uF for 5 1/4"), with the 1050's C35 of 0.22 uF. */
#define PLL_TAU_NS (1000.0 * 0.22e-6 * 1e9)
#define VCO_NOMINAL_HZ 4.0e6   /* p.140: "VCO = 4.0MHz nom" */
#define VCO_SWING 0.25         /* p.140: Pump Up +25 %, Pump Down -25 % */

/* ---- small helpers ---- */

static bool sso_part(const wd279x_t *f) { return f->variant == 2795 || f->variant == 2797; }
static bool divides(const wd279x_t *f) { return (f->variant == 2791 || f->variant == 2793) && f->in.enmf; }
static int byte_cycles(const wd279x_t *f) { return f->in.mfm ? 32 : 64; }

void wd279x_analog_default(wd279x_analog_t *a) {
    a->vco_hz = VCO_NOMINAL_HZ;
    a->rpw_ns = 500.0;     /* 1/8 of the 5 1/4" DD read clock (p.142 step 5) */
    a->precomp_ns = 100.0; /* the first characterised setting of the WPW rows (p.140); the 1050's VR5
                              setting is not documented */
    a->loop_gain = 1.0;
}

int wd279x_sector_length(const wd279x_t *f, uint8_t cmd, uint8_t code) {
    code &= 3;
    if (sso_part(f) && !(cmd & 0x08)) {             /* L = 0 (p.127 Table 2) */
        static const int alt[4] = { 256, 512, 1024, 128 };
        return alt[code];
    }
    return 128 << code;
}

static uint16_t fm_raw(uint8_t clock, uint8_t data) {
    uint16_t r = 0;
    for (int i = 7; i >= 0; i--) r = (uint16_t)(r << 2 | ((clock >> i) & 1) << 1 | ((data >> i) & 1));
    return r;
}

static uint8_t data_of(uint16_t raw) {
    uint8_t b = 0;
    for (int i = 7; i >= 0; i--) b = (uint8_t)(b << 1 | ((raw >> (2 * i)) & 1));
    return b;
}

static uint16_t crc_after_a1(void) {
    uint16_t c = 0xFFFF;
    for (int i = 0; i < 3; i++) c = wd1772_crc16(c, 0xA1);
    return c;
}

/* ---- power, reset ---- */

void wd279x_init(wd279x_t *f, int variant) {
    memset(f, 0, sizeof *f);
    f->variant = variant;
    wd279x_analog_default(&f->an);
    f->type1 = true;
    f->dir_in = true;
    f->half_ns = 500.0;
}

static void stop_writer(wd279x_t *f) {
    f->wg = false;
    f->wd = false;
    f->nwq = 0;
    f->wd_left = 0;
    f->wc_n = 0;
}

static void mr_reset(wd279x_t *f) {          /* p.122 pin 19, p.143 */
    f->op = OP_NONE;
    f->phase = PH_IDLE;
    f->wait = 0;
    f->cr = f->exec = 0x03;
    f->sr = 0x01;
    f->status = 0;
    f->drq = f->intrq = f->intrq_hold = false;
    f->irq_cond = 0;
    f->type1 = true;
    f->hld = false;
    f->step = false;
    f->step_hi = 0;
    f->sso = false;
    f->tg43 = false;
    stop_writer(f);
}

static void finish(wd279x_t *f, uint8_t flags) {
    f->status = (uint8_t)((f->status & ~WD279X_S_BUSY) | flags);
    f->op = OP_NONE;
    f->phase = PH_IDLE;
    f->wait = 0;
    stop_writer(f);
    f->intrq = true;
    f->idle_index = 0;
}

/* ---- Type I ---- */

static int t1_kind(const wd279x_t *f) { return f->exec >> 5; }   /* 0 restore/seek, 1 step, 2 in, 3 out */

static void t1_D(wd279x_t *f) {
    if (!(f->exec & 0x04)) { finish(f, 0); return; }
    f->hld = true;
    f->phase = PH_SETTLE;
    f->wait = WD279X_SETTLE_CYCLES;
}

static void step_pulse(wd279x_t *f) {
    f->step = true;
    f->step_hi = f->in.mfm ? WD279X_STEP_MFM : WD279X_STEP_FM;
    f->steps++;
    f->phase = PH_STEP_WAIT;
    f->wait = step_cycles[f->cr & 3];
}

static void t1_C(wd279x_t *f) {
    if (f->in.tr00 && !f->dir_in) { f->tr = 0; t1_D(f); return; }
    f->dirc = f->dir_in;
    if (f->first_step) {
        f->first_step = false;
        f->phase = PH_DIRC;
        f->wait = WD279X_DIRC_LEAD;
        return;
    }
    step_pulse(f);
}

static void t1_B(wd279x_t *f) {
    f->tr = (uint8_t)(f->tr + (f->dir_in ? 1 : -1));
    t1_C(f);
}

static void t1_A(wd279x_t *f) {
    f->dsr = f->dr;
    if (f->tr == f->dsr) {
        if (f->restore) f->status |= WD279X_S_SEEK;   /* 255 steps without TR00 */
        t1_D(f);
        return;
    }
    f->dir_in = f->dsr > f->tr;
    t1_B(f);
}

static void t1_begin(wd279x_t *f) {
    f->type1 = true;
    f->status = (uint8_t)((f->status & ~(WD279X_S_CRC | WD279X_S_SEEK | WD279X_S_DRQ)) | WD279X_S_BUSY);
    f->drq = false;
    f->hld = (f->exec & 0x08) != 0;
    f->first_step = true;
    f->steps = 0;
    f->restore = false;
    switch (t1_kind(f)) {
    case 0:
        if (!(f->exec & 0x10)) { f->restore = true; f->tr = 0xFF; f->dr = 0; }
        t1_A(f);
        return;
    case 2: f->dir_in = true; break;
    case 3: f->dir_in = false; break;
    default: break;
    }
    if (f->exec & 0x10) t1_B(f);
    else t1_C(f);
}

/* ---- Type II / III ---- */

static void search_start(wd279x_t *f) {
    f->phase = PH_FIND_ID;
    f->index_count = 0;
    f->am_count = 0;
}

/* Entry 4 of the Type II chart: the write protect check, then the search. */
static void t2_entry4(wd279x_t *f) {
    if (f->op == OP_WRITE && f->in.wprt) { finish(f, WD279X_S_WPROT); return; }
    search_start(f);
}

static void after_hlt(wd279x_t *f) {
    if (f->op == OP_TYPE1) { search_start(f); return; }
    f->tg43 = f->tr > 43;
    switch (f->op) {
    case OP_READ: case OP_WRITE: t2_entry4(f); break;
    case OP_READ_ADDR: search_start(f); break;
    case OP_READ_TRACK: f->phase = PH_WAIT_INDEX; break;
    default:                                          /* write track */
        if (f->in.wprt) { finish(f, WD279X_S_WPROT); break; }
        f->drq = true;
        f->phase = PH_WT_FIRST;
        f->wait = 3 * byte_cycles(f);
        break;
    }
}

static void t23_begin(wd279x_t *f) {
    f->type1 = false;
    uint8_t keep;
    switch (f->op) {
    case OP_READ: case OP_WRITE: keep = WD279X_S_CRC; break;           /* p.131: DRQ, LD, RNF, S5, S6 */
    case OP_READ_ADDR: keep = WD279X_S_CRC; break;                     /* p.135: 2, 4, 5; S6 = 0 */
    default: keep = 0; break;                                          /* read/write track */
    }
    f->status = (uint8_t)((f->status & keep) | WD279X_S_BUSY);
    f->drq = false;
    if (!f->in.ready) { finish(f, 0); return; }
    if (sso_part(f)) f->sso = (f->exec & 0x02) != 0;
    f->hld = true;
    if (f->exec & 0x04) { f->phase = PH_SETTLE; f->wait = WD279X_SETTLE_CYCLES; return; }
    f->phase = PH_HLT;
}

static void begin(wd279x_t *f) {
    f->index_count = 0;
    f->idle_index = 0;
    if (f->op == OP_TYPE1) t1_begin(f);
    else t23_begin(f);
}

static void deliver(wd279x_t *f, uint8_t b) {
    if (f->drq) f->status |= WD279X_S_LOST;
    f->dr = b;
    f->drq = true;
}

/* ---- write side ---- */

static void push_raw(wd279x_t *f, uint16_t raw) {
    for (int i = 15; i >= 0; i--) {
        f->wcell[(f->wc_head + f->wc_n) & 63] = (uint8_t)((raw >> i) & 1);
        f->wc_n++;
    }
}

static void put_mfm(wd279x_t *f, uint8_t b, uint16_t missing) {
    push_raw(f, wd1772_mfm(b, f->wr_prev, missing));
    f->wr_prev = b & 1;
}

static void put_byte(wd279x_t *f, uint8_t b, uint8_t fm_clock) {
    if (f->in.mfm) put_mfm(f, b, 0);
    else push_raw(f, fm_raw(fm_clock, b));
}

/* The byte the CPU loaded, or 00 with Lost Data (p.125). */
static uint8_t take(wd279x_t *f) {
    if (f->drq) { f->status |= WD279X_S_LOST; return 0; }
    return f->dr;
}

static void produce_sector_byte(wd279x_t *f) {
    bool mfm = f->in.mfm;
    int k = f->wr_k++, zeros = mfm ? 12 : 6, len = f->field_len;
    if (k < zeros) { put_byte(f, 0x00, 0xFF); return; }
    k -= zeros;
    uint8_t dam = (f->exec & 1) ? 0xF8 : 0xFB;
    if (mfm) {
        if (k < 3) { put_mfm(f, 0xA1, 0x0020); return; }
        if (k == 3) { f->crc = wd1772_crc16(crc_after_a1(), dam); put_mfm(f, dam, 0); return; }
        k -= 4;
    } else {
        if (k == 0) { f->crc = wd1772_crc16(0xFFFF, dam); push_raw(f, fm_raw(0xC7, dam)); return; }
        k -= 1;
    }
    if (k < len) {
        uint8_t b = k == 0 ? f->dr : take(f);
        if (k < len - 1) f->drq = true;
        f->crc = wd1772_crc16(f->crc, b);
        put_byte(f, b, 0xFF);
        return;
    }
    if (k == len) { put_byte(f, (uint8_t)(f->crc >> 8), 0xFF); return; }
    if (k == len + 1) { put_byte(f, (uint8_t)f->crc, 0xFF); return; }
    if (k == len + 2) { put_byte(f, 0xFF, 0xFF); return; }
    f->wr_end = true;
}

static void produce_track_byte(wd279x_t *f) {
    bool mfm = f->in.mfm;
    if (f->wr_crc_left) {
        f->wr_crc_left = 0;
        uint8_t lo = f->wr_crc_lo;
        f->crc = wd1772_crc16(f->crc, lo);
        put_byte(f, lo, 0xFF);
        f->wr_after_crc = true;
        return;
    }
    if (f->index_seen) { f->wr_end = true; return; }   /* p.134: ends at the next index mark */
    uint8_t b = take(f);
    f->drq = true;
    if (b == 0xF7 && !f->wr_after_crc) {          /* two CRC bytes of the value at F7 */
        uint8_t hi = (uint8_t)(f->crc >> 8);
        f->wr_crc_lo = (uint8_t)f->crc;
        f->crc = wd1772_crc16(f->crc, hi);
        put_byte(f, hi, 0xFF);
        f->wr_crc_left = 1;
        return;
    }
    f->wr_after_crc = false;
    if (mfm) {
        switch (b) {
        case 0xF5: put_mfm(f, 0xA1, 0x0020); f->crc = crc_after_a1(); return;
        case 0xF6: put_mfm(f, 0xC2, 0x0080); f->crc = wd1772_crc16(f->crc, 0xC2); return;
        default: put_mfm(f, b, 0); f->crc = wd1772_crc16(f->crc, b); return;
        }
    }
    uint8_t clock = 0xFF;
    if ((b >= 0xF8 && b <= 0xFB) || b == 0xFE) { clock = 0xC7; f->crc = 0xFFFF; }
    else if (b == 0xFC) clock = 0xD7;
    f->crc = wd1772_crc16(f->crc, b);
    push_raw(f, fm_raw(clock, b));
}

static void fill(wd279x_t *f) {
    while (f->wc_n < 6 && !f->wr_end) {
        if (f->op == OP_WRITE) produce_sector_byte(f);
        else produce_track_byte(f);
        if (f->op == OP_NONE) return;
    }
}

static void writer_start(wd279x_t *f) {
    f->wg = true;
    f->wc_head = f->wc_n = 0;
    f->wr_ht = 0;
    f->wr_end = false;
    f->wr_prev = false;
    f->wr_since_one = 8;
    f->wr_crc_left = 0;
    f->wr_after_crc = false;
    f->wr_k = 0;
    f->nwq = 0;
    f->wd_left = 0;
    fill(f);
}

static void writer_done(wd279x_t *f) {
    stop_writer(f);
    if (f->op == OP_WRITE && (f->exec & 0x10)) { f->sr++; t2_entry4(f); return; }
    finish(f, 0);
}

/* One internal half cycle with WG high. A cell's pulse is decided one cell ahead, so a pulse
 * written early can go out before its cell starts. */
static void writer_htick(wd279x_t *f) {
    if (f->wd_left > 0) f->wd_left--;
    for (int i = 0; i < f->nwq; i++) {
        if (f->wq[i].at != f->hticks) continue;
        f->wd_left = f->wq[i].width;
        f->wd_pulse_ns = f->wq[i].ns;
        f->wd_pulses++;
        f->wq[i] = f->wq[--f->nwq];
        i--;
    }
    f->wd = f->wd_left > 0;
    bool mfm = f->in.mfm;
    int cell_ht = mfm ? 4 : 8;
    if (f->wr_ht == 0) {
        if (f->wc_n == 0) {
            if (f->wr_end && f->nwq == 0 && f->wd_left == 0) { writer_done(f); return; }
        } else {
            uint8_t c = f->wcell[f->wc_head];
            f->wc_head = (f->wc_head + 1) & 63;
            f->wc_n--;
            fill(f);
            if (f->op == OP_NONE) return;
            if (c) {
                double shift = 0;
                int width = mfm ? 1 : 2;
                if (mfm && f->in.enp) {
                    int prev = f->wr_since_one + 1, next = 99;
                    for (int i = 0; i < f->wc_n && i < 4; i++)
                        if (f->wcell[(f->wc_head + i) & 63]) { next = i + 1; break; }
                    if (prev < next) shift = -f->an.precomp_ns;
                    else if (next < prev) shift = f->an.precomp_ns;
                    width = (int)lround(3 * f->an.precomp_ns / f->half_ns);
                    if (width < 1) width = 1;
                }
                if (f->nwq < 4) {
                    long sh = lround(shift / f->half_ns);
                    f->wq[f->nwq].at = f->hticks + (uint64_t)((long)cell_ht + sh);
                    f->wq[f->nwq].width = width;
                    f->wq[f->nwq].ns = f->t_ns + cell_ht * f->half_ns + shift;
                    f->nwq++;
                }
                f->wr_since_one = 0;
            } else {
                f->wr_since_one++;
            }
        }
    }
    f->wr_ht = (f->wr_ht + 1) % cell_ht;
}

/* ---- read side ---- */

static void id_complete(wd279x_t *f) {
    uint16_t c = f->crc;
    for (int i = 0; i < 4; i++) c = wd1772_crc16(c, f->idf[i]);
    bool ok = c == (uint16_t)(f->idf[4] << 8 | f->idf[5]);
    switch (f->op) {
    case OP_TYPE1:
        if (f->idf[0] == f->tr) {
            if (ok) { f->status &= (uint8_t)~WD279X_S_CRC; finish(f, 0); return; }
            f->status |= WD279X_S_CRC;
        }
        f->phase = PH_FIND_ID;
        return;
    case OP_READ_ADDR:
        f->sr = f->idf[0];
        f->status = (uint8_t)((f->status & ~WD279X_S_CRC) | (ok ? 0 : WD279X_S_CRC));
        finish(f, 0);
        return;
    default: {
        bool side_ok = true;
        if (sso_part(f)) side_ok = (f->idf[1] & 1) == (f->sso ? 1 : 0);
        else if (f->exec & 0x02) side_ok = (f->idf[1] & 1) == ((f->exec >> 3) & 1);
        if (f->idf[0] != f->tr || f->idf[2] != f->sr || !side_ok) { f->phase = PH_FIND_ID; return; }
        if (!ok) { f->status |= WD279X_S_CRC; f->phase = PH_FIND_ID; return; }
        f->status &= (uint8_t)~WD279X_S_CRC;
        f->field_len = wd279x_sector_length(f, f->exec, f->idf[3]);
        f->byte_count = 0;
        if (f->op == OP_READ) { f->phase = PH_FIND_DAM; f->dam_cells = 0; f->am_count = 0; return; }
        f->phase = PH_WR_GAP;
        f->stage = 0;
        f->wait = 2 * byte_cycles(f);
        return;
    }
    }
}

static void address_mark(wd279x_t *f, uint8_t b) {
    uint16_t c = f->in.mfm ? wd1772_crc16(crc_after_a1(), b) : wd1772_crc16(0xFFFF, b);
    if (f->phase == PH_FIND_ID && b == 0xFE) {
        f->phase = PH_ID;
        f->id_pos = 0;
        f->crc = c;
    } else if (f->phase == PH_FIND_DAM && (b & 0xFC) == 0xF8) {
        f->status = (uint8_t)((f->status & ~WD279X_S_RECTYPE) | ((b & 2) ? 0 : WD279X_S_RECTYPE));
        f->crc = c;
        f->phase = PH_DATA;
        f->byte_count = 0;
    }
}

static void field_byte(wd279x_t *f, uint8_t b) {
    switch (f->phase) {
    case PH_ID:
        f->idf[f->id_pos++] = b;
        if (f->op == OP_READ_ADDR) deliver(f, b);
        if (f->id_pos == 6) id_complete(f);
        return;
    case PH_DATA:
        deliver(f, b);
        f->crc = wd1772_crc16(f->crc, b);
        if (++f->byte_count == f->field_len) { f->phase = PH_CRC; f->byte_count = 0; }
        return;
    case PH_CRC:
        f->crcb[f->byte_count++] = b;
        if (f->byte_count < 2) return;
        if (f->crc != (uint16_t)(f->crcb[0] << 8 | f->crcb[1])) { finish(f, WD279X_S_CRC); return; }
        if (f->exec & 0x10) { f->sr++; t2_entry4(f); return; }
        finish(f, 0);
        return;
    default:
        return;
    }
}

static bool fm_mark(uint16_t raw) {
    switch (raw) {
    case 0xF57E:                                     /* FE, clock C7: ID address mark */
    case 0xF56A: case 0xF56B: case 0xF56E: case 0xF56F:   /* F8-FB, clock C7: data marks */
    case 0xF77A:                                     /* FC, clock D7: index mark */
        return true;
    default:
        return false;
    }
}

/* One cell from the data separator. */
static void cell(wd279x_t *f, bool bit) {
    f->raw = (uint16_t)(f->raw << 1 | bit);
    f->raw_bits++;
    if (f->op == OP_NONE || f->wg) return;
    bool track = f->phase == PH_TRACK_R;
    bool in_field = f->phase == PH_ID || f->phase == PH_DATA || f->phase == PH_CRC;
    if (f->phase == PH_FIND_DAM && ++f->dam_cells > (f->in.mfm ? 43 : 30) * 16) {
        f->phase = PH_FIND_ID;
        f->am_count = 0;
    }
    if (!in_field || track) {
        if (f->in.mfm) {
            if (f->raw == 0x4489 || f->raw == 0x5224) {
                uint8_t m = f->raw == 0x4489 ? 0xA1 : 0xC2;
                f->raw_bits = 0;
                if (track) { deliver(f, m); return; }
                f->am_count = m == 0xA1 ? f->am_count + 1 : 0;
                return;
            }
        } else if (fm_mark(f->raw)) {
            f->raw_bits = 0;
            uint8_t b = data_of(f->raw);
            if (track) { deliver(f, b); return; }
            address_mark(f, b);
            return;
        }
    }
    if (f->raw_bits < 16) return;
    f->raw_bits = 0;
    uint8_t b = data_of(f->raw);
    if (track) { deliver(f, b); return; }
    if (in_field) { field_byte(f, b); return; }
    if (f->in.mfm) {
        int marks = f->am_count;
        f->am_count = 0;
        if (marks >= 3) address_mark(f, b);
    }
}

/* ---- the PLL data separator ---- */

static int rclk_div(const wd279x_t *f) {      /* p.140 RCLK = VCO / 8, 16, 32 */
    if (f->in.mfm) return f->in.eight ? 8 : 16;
    return f->in.eight ? 16 : 32;
}

static double window_ns(const wd279x_t *f) {
    double hz = f->an.vco_hz * (1.0 + VCO_SWING * f->v);
    if (hz < 1.0) hz = 1.0;
    return rclk_div(f) / 2.0 / hz * 1e9;
}

static void pll_pulse(wd279x_t *f, double tp) {
    f->win_pulse = true;
    f->last_pulse_ns = tp;
    double nominal = rclk_div(f) / 2.0 / VCO_NOMINAL_HZ * 1e9;
    double w = f->an.rpw_ns * (f->in.mfm ? 1.0 : 2.0);
    double w0 = nominal / 4;                          /* 1/8 of the read clock (p.142) */
    double tc = f->win_end - f->win_len / 2;
    double e = (tp - tc) + (w - w0) / 2;              /* > 0: late, pump down */
    double pmax = f->win_len / 4;                     /* PU/PD time on (p.140) */
    double d = -e;
    if (d > pmax) d = pmax;
    if (d < -pmax) d = -pmax;
    f->pump = d > 0 ? 1 : d < 0 ? -1 : 0;
    f->pump_end = tp + fabs(d);
    if (d == 0) return;
    /* While PUMP is driven the VCO input (the same node, p.128) is at the pump's rail: the VCO
     * runs at the end of its swing for the pulse and gains or loses that much phase. */
    double rail = d > 0 ? 1.0 : -1.0;
    double ad = fabs(d);
    f->win_end -= ad * VCO_SWING * (rail - f->v) / (1.0 + VCO_SWING * f->v);
    if (f->win_end <= tp) f->win_end = tp + 1e-3;
    /* The loop filter's capacitor follows the rail through the filter's resistance. */
    f->v += (rail - f->v) * (1.0 - exp(-ad * f->an.loop_gain / PLL_TAU_NS));
}

static void pll_advance(wd279x_t *f, double t) {
    if (!f->pll_on) {
        f->pll_on = true;
        f->win_len = window_ns(f);
        f->win_end = t + f->win_len;
    }
    if (f->ext_vco) { f->npq = 0; return; }
    for (;;) {
        double tp = f->npq ? f->pq[0] : INFINITY;
        if (tp <= t && tp < f->win_end) {
            double ws = f->win_end - f->win_len;
            if (tp < ws) tp = ws;
            if (!f->wg) pll_pulse(f, tp);
            memmove(f->pq, f->pq + 1, (size_t)(--f->npq) * sizeof f->pq[0]);
            continue;
        }
        if (f->win_end <= t) {
            bool bit = f->win_pulse;
            f->win_pulse = false;
            f->rclk = !f->rclk;
            f->cells++;
            f->win_len = window_ns(f);
            f->win_end += f->win_len;
            cell(f, bit);
            continue;
        }
        break;
    }
}

void wd279x_raw_read(wd279x_t *f, double t_ns) {
    if (f->npq < WD279X_PULSES) f->pq[f->npq++] = t_ns;
}

/* ---- events ---- */

static void on_timer(wd279x_t *f) {
    switch (f->phase) {
    case PH_SYNC: begin(f); break;
    case PH_DIRC: step_pulse(f); break;
    case PH_STEP_WAIT:
        if (t1_kind(f) != 0) t1_D(f);
        else t1_A(f);
        break;
    case PH_SETTLE: f->phase = PH_HLT; break;
    case PH_WR_GAP:
        if (f->stage == 0) { f->drq = true; f->stage = 1; f->wait = 8 * byte_cycles(f); break; }
        if (f->stage == 1) {
            if (f->drq) { finish(f, WD279X_S_LOST); break; }
            f->stage = 2;
            f->wait = (f->in.mfm ? 12 : 1) * byte_cycles(f);
            break;
        }
        f->phase = PH_WRITING;
        writer_start(f);
        break;
    case PH_WT_FIRST:
        if (f->drq) { finish(f, WD279X_S_LOST); break; }
        f->phase = PH_WAIT_INDEX;
        break;
    default: break;
    }
}

static void on_index(wd279x_t *f) {
    switch (f->phase) {
    case PH_FIND_ID: case PH_ID: case PH_FIND_DAM: {
        int limit = f->op == OP_READ_ADDR ? WD279X_ADDRESS_INDEX : WD279X_VERIFY_INDEX;
        if (++f->index_count >= limit) finish(f, f->op == OP_TYPE1 ? WD279X_S_SEEK : WD279X_S_RNF);
        break;
    }
    case PH_WAIT_INDEX:
        if (f->op == OP_READ_TRACK) { f->phase = PH_TRACK_R; f->raw_bits = 0; break; }
        f->phase = PH_TRACK_W;
        f->index_seen = false;
        writer_start(f);
        break;
    case PH_TRACK_R: finish(f, 0); break;
    case PH_TRACK_W: f->index_seen = true; break;
    default: break;
    }
}

/* One internal clock cycle (its rising edge). */
static void cycle(wd279x_t *f) {
    if (f->step_hi > 0 && --f->step_hi == 0) f->step = false;
    bool idx = f->in.ip && !f->ip_prev;
    f->ip_prev = f->in.ip;
    if (f->in.ready != f->ready_prev) {
        if (f->in.ready && (f->irq_cond & 0x01)) f->intrq = true;
        if (!f->in.ready && (f->irq_cond & 0x02)) f->intrq = true;
        f->ready_prev = f->in.ready;
    }
    if (idx) {
        if (f->irq_cond & 0x04) f->intrq = true;
        if (f->op == OP_NONE) {
            if (f->hld && ++f->idle_index >= WD279X_UNLOAD_INDEX) f->hld = false;
        } else {
            on_index(f);
        }
    }
    if (f->op == OP_NONE) return;
    if (f->phase == PH_HLT) { if (f->in.hlt) after_hlt(f); return; }
    if (f->wait > 0 && --f->wait == 0) on_timer(f);
}

/* ---- registers ---- */

uint8_t wd279x_peek(const wd279x_t *f, const wd279x_in_t *in, int reg) {
    switch (reg & 3) {
    case 1: return f->tr;
    case 2: return f->sr;
    case 3: return f->dr;
    default: break;
    }
    uint8_t s = f->status;
    if (f->type1) {
        s &= (uint8_t)~(WD279X_S_INDEX | WD279X_S_TRACK0 | WD279X_S_HEAD | WD279X_S_WPROT);
        if (in->ip) s |= WD279X_S_INDEX;
        if (in->tr00) s |= WD279X_S_TRACK0;
        if (f->hld && in->hlt) s |= WD279X_S_HEAD;
        if (in->wprt) s |= WD279X_S_WPROT;
    } else {
        s = (uint8_t)((s & ~WD279X_S_DRQ) | (f->drq ? WD279X_S_DRQ : 0));
    }
    s &= (uint8_t)~WD279X_S_NOTREADY;
    if (!in->mr && !in->ready) s |= WD279X_S_NOTREADY;
    return s;
}

void wd279x_read(wd279x_t *f, int reg) {
    if ((reg & 3) == 0 && !f->intrq_hold) f->intrq = false;
    if ((reg & 3) == 3) f->drq = false;
}

void wd279x_write(wd279x_t *f, int reg, uint8_t val) {
    if (f->in.mr) return;                         /* held in reset */
    switch (reg & 3) {
    case 1: f->tr = val; return;
    case 2: f->sr = val; return;
    case 3: f->dr = val; f->drq = false; return;
    default: break;
    }
    if (!f->intrq_hold) f->intrq = false;
    if ((val & 0xF0) == 0xD0) {                    /* Type IV */
        if (f->op != OP_NONE) {
            f->status &= (uint8_t)~WD279X_S_BUSY;
            f->op = OP_NONE;
            f->phase = PH_IDLE;
            f->wait = 0;
            stop_writer(f);
            f->idle_index = 0;
        } else {
            f->status = 0;
            f->type1 = true;
        }
        f->cr = f->exec = val;
        f->irq_cond = val & 0x0F;
        if (val & 0x08) { f->intrq = true; f->intrq_hold = true; }
        else if (!(val & 0x0F)) f->intrq_hold = false;
        return;
    }
    f->cr = val;
    if (f->op != OP_NONE) return;
    f->exec = val;
    f->irq_cond = 0;
    f->idle_index = 0;
    if (!(val & 0x80)) f->op = OP_TYPE1;
    else switch (val >> 4) {
        case 0x8: case 0x9: f->op = OP_READ; break;
        case 0xA: case 0xB: f->op = OP_WRITE; break;
        case 0xC: f->op = OP_READ_ADDR; break;
        case 0xE: f->op = OP_READ_TRACK; break;
        default: f->op = OP_WRITE_TRACK; break;
    }
    f->phase = PH_SYNC;
    f->wait = f->in.mfm ? WD279X_SYNC_MFM : WD279X_SYNC_FM;
}

/* ---- the clock ---- */

void wd279x_clk(wd279x_t *f, const wd279x_in_t *in, bool rising, double t_ns) {
    f->in = *in;
    pll_advance(f, t_ns);
    f->t_ns = t_ns;
    f->have_t = true;

    if (in->mr) {
        if (!f->mr_prev) mr_reset(f);
        f->mr_prev = true;
    } else {
        if (f->mr_prev) {                           /* "When MR is brought to a logic high a RESTORE
                                                       Command is executed" (p.122) */
            f->mr_prev = false;
            f->ext_vco = in->test;
            f->exec = f->cr = 0x03;
            f->op = OP_TYPE1;
            f->phase = PH_SYNC;
            f->wait = in->mfm ? WD279X_SYNC_MFM : WD279X_SYNC_FM;
        }
        bool htick = true, irise = rising;
        if (divides(f)) {
            htick = rising;
            if (rising) { f->div_phase = !f->div_phase; irise = f->div_phase; }
        }
        if (htick) {
            if (f->last_ht_ns > 0 && t_ns > f->last_ht_ns) f->half_ns = t_ns - f->last_ht_ns;
            f->last_ht_ns = t_ns;
            f->hticks++;
            if (f->wg) writer_htick(f);
            if (irise) cycle(f);
        }
    }

    /* the pins (TEST low: the adjustment outputs, p.126) */
    if (t_ns >= f->pump_end) f->pump = 0;
    f->pin_dirc = in->test ? f->rclk : f->dirc;
    f->pin_tg43 = in->test ? (t_ns < f->last_pulse_ns + f->an.rpw_ns * (in->mfm ? 1 : 2) && f->last_pulse_ns > 0)
                           : f->tg43;
    f->pin_wg = in->test ? false : f->wg;
    f->pin_wd = in->test ? (f->hticks % 4) == 0 : f->wd;
}
