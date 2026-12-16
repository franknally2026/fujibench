/* wd1772.c - Western Digital WD1772 floppy disk controller (see wd1772.h).
 *
 * The command engine follows the data sheet's flow charts:
 *   Type I   (p. 49-50): optional spin-up (h = 0 and MO low: MO high, wait 6 index pulses), then
 *            the seek loop A/B/C: Restore loads FF into TR and 0 into DR and seeks to 0; each
 *            pass compares TR with DR, sets the direction, updates TR, checks TR00 when stepping
 *            out, issues one STEP pulse and waits the step rate. Then the verify sequence D:
 *            with V = 1, the head settle (30 ms WD1770, 15 ms WD1772), then the first ID field
 *            with TR's track number and a good CRC ends the command; 5 index pulses without one
 *            set Seek Error.
 *   Type II  (p. 51-53): spin-up, the E delay (30 ms WD1770, 15 ms WD1772), write protect check,
 *            ID search for 5 revolutions, data mark within 43 bytes of the ID CRC (MFM), data
 *            and CRC; for a write, DRQ after 2 bytes, WG on after 22 bytes if DRQ was serviced,
 *            12 bytes of 00, the mark, the data, two CRC bytes and one FF.
 *   Type III (p. 53-55): Read Address, Read Track (index to index), Write Track (DRQ at once,
 *            3 byte times for the first byte, index to index, F5/F6/F7 as in the table).
 *   Type IV  (p. 55): force interrupt, conditions I2 (every index pulse) and I3 (immediate).
 *
 * Single density (/DDEN high), from the 1986 handbook's WD177X-00 sheet ("HB p. N" = PDF page,
 * see wd1772.h); the WD1772-02 sheet (HB pp. 52-75) says the same in each point used here:
 *   - Cells of 4 us (32 CLK), a byte 64 us (512 CLK): 125 kbit/s at the 8 MHz CLK (HB p. 26),
 *     the CLK staying at 8 MHz in both densities (HB p. 30). Every time is a CLK count, so a
 *     faster CLK shortens them all in proportion.
 *   - STEP pulse 8 us and DIRC 48 us before the first step in FM, 4 us and 24 us in MFM
 *     (HB p. 31 text, HB p. 48 table).
 *   - Read sector: the data mark within 30 bytes of the ID CRC in FM, 43 in MFM (HB p. 34).
 *   - Write sector (HB p. 34-35, flow chart HB p. 37): DRQ after 2 bytes, WG on after 11 bytes in
 *     FM (22 in MFM), then 6 bytes of 00 in FM (12 in MFM), the data mark, data, CRC, one FF.
 *     The flow chart turns WG on one byte later than the text (DRQ checked after 2 + 9 bytes,
 *     WG after one more); the model follows the text's count, as it does in MFM.
 *   - Write track in FM (table HB p. 38, flow chart HB p. 40): F7 writes the two CRC bytes with
 *     clock FF; F8-FB and FE are written with clock C7 and preset the CRC; FC with clock D7;
 *     everything else with clock FF. The table says F5 and F6 are "Not Allowed" in FM; the flow
 *     chart's FM branch has no test for them, so they go out as data with clock FF. The flow
 *     chart puts FD with the C7 marks; the table here, the WD1772-02 table (HB p. 64) and the
 *     FD179X tables in the same handbook all write FD with clock FF, as the model does.
 *     FC (clock D7) is counted into the CRC like a data byte: neither source says otherwise.
 *   - Read side: the marks recognised are FE (ID) and FB/F8 (data/deleted) with clock C7, as in
 *     MFM after the three A1 marks; F9 and FA, which write track also writes with clock C7, are
 *     not taken as data marks (no source on the read side for them).
 *   - Write data pulses 1.38 us wide in FM (HB p. 47): 11 CLK.
 *
 * WD1770 (HB p. 26, r1r0 table HB p. 31): step rates 6, 12, 20, 30 ms for r1r0 = 00..11; the
 * WD1772 column in the same table is 6, 12, 2, 3 ms, Atari's table below.
 *
 * Numbers that are not in the data sheet on disk, or where it disagrees with Atari:
 *   - Step rates. The data sheet's WD1772 column reads 2, 3, 5, 6 ms for r1r0 = 00..11. Atari's
 *     documents give the times for the same bits as TOS writes them into the command (TOS ORs
 *     the seekrate word straight into r1r0, ST Internals p. 248 and its BIOS listing; Atari
 *     Compendium Floprate()): 0 = 6 ms, 1 = 12 ms, 2 = 2 ms, 3 = 3 ms. The model uses Atari's
 *     table, the one for the chip as it is on the ST. The 1986 handbook's WD177X-00 table
 *     (HB p. 31) and WD1772-02 table (HB p. 57) give the same 6, 12, 2, 3 ms.
 *   - Head settle. 30 ms on the WD1770, 15 ms on the WD1772: the 1986 handbook gives the
 *     family's 30 ms with the WD1772's exception (HB p. 31: "E = 1, Add 30ms Delay (1772 Add
 *     15ms Delay"), and the WD1772-02 sheet says 15 ms throughout (HB p. 57). The model waited
 *     30 ms for both parts before.
 *   - Motor off. Both 1986 sheets say MO drops after the device "remains idle for 9
 *     revolutions" (HB p. 33 and p. 59), as Hatari does; the edition first used here said 10.
 *     The model counts 9 index pulses (WD_MOTOR_OFF_INDEX). Which a real chip does can be timed
 *     on a working drive with a logic analyzer (MO against IP).
 *   - Restore without TR00. The flow chart's loop ends after 255 steps with TR = DR = 0 and
 *     goes to the verify sequence; the text says the chip "terminates operation, interrupts,
 *     and sets the Seek error status bit, providing the V flag is set". The model does what the
 *     text says: 255 steps, then INTRQ, Seek Error only when V = 1.
 *   - Type I spin-up bit with h = 1: the data sheet only says S5 is set when spin-up has
 *     completed; like Hatari, the model sets it when the command goes on without spin-up.
 *   - The data separator's design (a ring counter with a data window) is not given beyond its
 *     name; this one is a digital phase follower: each pulse pulls the 16-CLK cell window half
 *     way towards centering on it.
 *   - /MR clears CR and STR and loads 1 into SR as Hatari's reset does (TR and DR are kept);
 *     whether the 1772 runs a Restore after /MR as the 179X does is not documented, so it
 *     does not. */
#include "wd1772.h"
#include <string.h>

enum { OP_NONE = 0, OP_TYPE1, OP_READ, OP_WRITE, OP_READ_ADDR, OP_READ_TRACK, OP_WRITE_TRACK };

enum {
    PH_IDLE = 0,
    PH_START,        /* the command was loaded; it starts on the next CLK */
    PH_SPINUP,       /* waiting for 6 index pulses */
    PH_DIRC,         /* DIRC set, waiting before the first STEP pulse */
    PH_STEP_WAIT,    /* STEP pulse issued, waiting out the step rate */
    PH_SETTLE,       /* type I: head settle (15 ms WD1772, 30 ms WD1770) before verifying */
    PH_EDELAY,       /* type II/III: the E delay, as PH_SETTLE (E flag) */
    PH_FIND_ID,      /* looking for A1 A1 A1 FE (also the verify search) */
    PH_ID,           /* the 6 bytes after FE */
    PH_FIND_DAM,     /* looking for A1 A1 A1 FB/F8 */
    PH_DATA,
    PH_CRC,
    PH_WR_GAP,       /* write sector: counting 22 bytes after the ID */
    PH_WRITING,      /* write sector: WG on */
    PH_WT_FIRST,     /* write track: 3 byte times for the first DRQ to be served */
    PH_WAIT_INDEX,   /* read/write track: waiting for the index pulse */
    PH_TRACK,        /* read track: index to index */
    PH_TRACK_W,      /* write track: index to index, WG on */
};

/* r1r0 in ms: the WD1772 (Atari's table, see above) and the WD1770 (HB p. 31). */
static const int32_t step_ms[2][4] = { { 6, 12, 2, 3 }, { 6, 12, 20, 30 } };

/* Head settle (V in type I, E in type II/III), by part: see the notes at the top. */
static int32_t wd_settle_clks(const wd1772_t *f) {
    return f->part == WD_PART_1770 ? WD_SETTLE_1770_CLKS : WD_SETTLE_1772_CLKS;
}

uint16_t wd1772_crc16(uint16_t crc, uint8_t byte) {
    crc ^= (uint16_t)byte << 8;
    for (int i = 0; i < 8; i++)
        crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    return crc;
}

uint16_t wd1772_mfm(uint8_t byte, bool prev, uint16_t missing) {
    uint16_t raw = 0;
    for (int i = 7; i >= 0; i--) {
        bool d = (byte >> i) & 1;
        bool c = !(prev || d);
        raw = (uint16_t)(raw << 2 | (unsigned)c << 1 | (unsigned)d);
        prev = d;
    }
    return (uint16_t)(raw & ~missing);
}

uint16_t wd1772_fm(uint8_t byte, uint8_t clock) {
    uint16_t raw = 0;
    for (int i = 7; i >= 0; i--) raw = (uint16_t)(raw << 2 | (unsigned)((clock >> i) & 1) << 1 | ((byte >> i) & 1));
    return raw;
}

/* The CRC after the address mark: in MFM the three A1 and the mark, in FM the mark alone. */
static uint16_t crc_marks(const wd1772_t *f, uint8_t mark) {
    uint16_t c = 0xFFFF;
    if (f->fm) return wd1772_crc16(c, mark);
    for (int i = 0; i < 3; i++) c = wd1772_crc16(c, 0xA1);
    return wd1772_crc16(c, mark);
}

void wd1772_power_on(wd1772_t *f) {
    int part = f->part;
    memset(f, 0, sizeof *f);
    f->part = part;
    f->type1 = true;
    f->dir_in = true;
}

void wd1772_master_reset(wd1772_t *f) {
    f->op = OP_NONE;
    f->phase = PH_IDLE;
    f->wait = 0;
    f->command = 0;
    f->status = 0;
    f->sector = 1;
    f->drq = f->intrq = f->intrq_hold = false;
    f->irq_cond = 0;
    f->type1 = true;
    f->mo = f->step = f->wg = f->wd = false;
    f->step_hi = 0;
    f->dir_in = true;
    f->idle_index = 0;
}

static void finish(wd1772_t *f, uint8_t flags) {
    f->status = (uint8_t)((f->status & ~WDS_BUSY) | flags);
    f->op = OP_NONE;
    f->phase = PH_IDLE;
    f->wait = 0;
    f->wg = f->wd = false;
    f->intrq = true;
    f->idle_index = 0;
}

static int cmd_kind(const wd1772_t *f) { return f->command >> 5; }    /* type I: 0 = restore/seek */

/* ---- type I ---- */

static void type1_iterate(wd1772_t *f);

static void type1_verify(wd1772_t *f) {
    if (!(f->command & 0x04)) { finish(f, 0); return; }
    f->phase = PH_SETTLE;
    f->wait = wd_settle_clks(f);
}

static void step_pulse(wd1772_t *f) {
    f->step = true;
    f->step_hi = f->fm ? WD_FM_STEP_PULSE_CLKS : WD_STEP_PULSE_CLKS;
    f->steps++;
    f->phase = PH_STEP_WAIT;
    f->wait = step_ms[f->part == WD_PART_1770][f->command & 3] * WD_CLK_PER_MS;
}

static void type1_iterate(wd1772_t *f) {
    uint8_t cmd = f->command;
    bool seek_kind = cmd_kind(f) == 0;
    if (seek_kind) {
        if (f->track == f->dsr) {
            if (!(cmd & 0x10)) { finish(f, (cmd & 0x04) ? WDS_SEEK : 0); return; } /* restore: 255 steps, no TR00 */
            type1_verify(f);
            return;
        }
        f->dir_in = f->dsr > f->track;
    }
    if (seek_kind || (cmd & 0x10)) f->track = (uint8_t)(f->track + (f->dir_in ? 1 : -1));
    if (f->in_tr00 && !f->dir_in) { f->track = 0; type1_verify(f); return; }
    f->dirc = f->dir_in;
    if (f->first_step) {
        f->first_step = false;
        f->phase = PH_DIRC;
        f->wait = f->fm ? WD_FM_DIRC_LEAD_CLKS : WD_DIRC_LEAD_CLKS;
        return;
    }
    step_pulse(f);
}

static void type1_begin(wd1772_t *f) {
    f->status |= WDS_SPINUP;
    switch (cmd_kind(f)) {
    case 0:
        if (!(f->command & 0x10)) { f->track = 0xFF; f->data = 0; }
        f->dsr = f->data;
        break;
    case 2: f->dir_in = true; break;
    case 3: f->dir_in = false; break;
    default: break;
    }
    f->first_step = true;
    type1_iterate(f);
}

/* ---- type II / III ---- */

static void search_start(wd1772_t *f) {
    f->phase = PH_FIND_ID;
    f->index_count = 0;
    f->am_count = 0;
}

static void after_delay(wd1772_t *f) {
    if ((f->op == OP_WRITE || f->op == OP_WRITE_TRACK) && f->in_wprt) { finish(f, WDS_WPROT); return; }
    switch (f->op) {
    case OP_READ_TRACK: f->phase = PH_WAIT_INDEX; break;
    case OP_WRITE_TRACK:
        f->drq = true;                                /* "DRQ is activated immediately" */
        f->phase = PH_WT_FIRST;
        f->wait = 3 * (f->fm ? WD_FM_BYTE_CLKS : WD_BYTE_CLKS);
        break;
    default: search_start(f); break;
    }
}

static void begin(wd1772_t *f) {
    if (f->op == OP_TYPE1) { type1_begin(f); return; }
    if (f->command & 0x04) { f->phase = PH_EDELAY; f->wait = wd_settle_clks(f); return; }
    after_delay(f);
}

static void deliver(wd1772_t *f, uint8_t b) {
    if (f->drq) f->status |= WDS_LOST;
    f->data = b;
    f->drq = true;
}

/* The byte the CPU loaded; a byte not loaded in time is written as 00 with Lost Data. */
static uint8_t take(wd1772_t *f) {
    if (f->drq) { f->status |= WDS_LOST; return 0; }
    return f->data;
}

/* ---- write side ---- */

/* The next byte out: in MFM with the clock rule (`missing` takes the clock out of a mark), in
 * FM with clock FF. */
static void wr_load(wd1772_t *f, uint8_t b, uint16_t missing) {
    f->wr_raw = f->fm ? wd1772_fm(b, 0xFF) : wd1772_mfm(b, f->wr_last_data, missing);
    f->wr_last_data = b & 1;
}

/* An FM mark: the byte with clock C7 or D7. */
static void wr_load_fm(wd1772_t *f, uint8_t b, uint8_t clock) {
    f->wr_raw = wd1772_fm(b, clock);
    f->wr_last_data = b & 1;
}

static void next_write_byte(wd1772_t *f) {
    if (f->op == OP_WRITE) {
        /* 12 x 00, A1 A1 A1, the mark in MFM; 6 x 00, the mark (clock C7) in FM (HB p. 37) */
        int k = f->byte_count++, len = f->field_len;
        int zeros = f->fm ? 6 : 12, dam = f->fm ? 6 : 15, d0 = dam + 1;
        if (k < zeros) { wr_load(f, 0x00, 0); return; }
        if (k < dam) {
            if (k == zeros) f->crc = 0xFFFF;
            f->crc = wd1772_crc16(f->crc, 0xA1);
            wr_load(f, 0xA1, 0x0020);
            return;
        }
        if (k == dam) {
            uint8_t m = (f->command & 1) ? 0xF8 : 0xFB;
            if (f->fm) { f->crc = wd1772_crc16(0xFFFF, m); wr_load_fm(f, m, 0xC7); return; }
            f->crc = wd1772_crc16(f->crc, m);
            wr_load(f, m, 0);
            return;
        }
        if (k < d0 + len) {
            uint8_t b = take(f);
            if (k - d0 < len - 1) f->drq = true;
            f->crc = wd1772_crc16(f->crc, b);
            wr_load(f, b, 0);
            return;
        }
        if (k == d0 + len) { wr_load(f, (uint8_t)(f->crc >> 8), 0); return; }
        if (k == d0 + 1 + len) { wr_load(f, (uint8_t)f->crc, 0); return; }
        if (k == d0 + 2 + len) { wr_load(f, 0xFF, 0); return; }
        finish(f, 0);
        return;
    }
    /* write track */
    if (f->wr_crc_pending) { f->wr_crc_pending = 0; wr_load(f, (uint8_t)f->crc, 0); return; }
    uint8_t b = take(f);
    f->drq = true;
    if (f->fm) {
        /* the FM branch of the flow chart, HB p. 40 (see the notes at the top) */
        switch (b) {
        case 0xF7: wr_load(f, (uint8_t)(f->crc >> 8), 0); f->wr_crc_pending = 1; break;
        case 0xFC: f->crc = wd1772_crc16(f->crc, b); wr_load_fm(f, b, 0xD7); break;
        case 0xF8: case 0xF9: case 0xFA: case 0xFB: case 0xFE:
            f->crc = wd1772_crc16(0xFFFF, b);
            wr_load_fm(f, b, 0xC7);
            break;
        default: f->crc = wd1772_crc16(f->crc, b); wr_load(f, b, 0); break;
        }
        return;
    }
    switch (b) {
    case 0xF5:
        /* "initialized ... by receipt of F5 in MFM": a format writes F5 three times before a
         * mark, and the field's CRC covers the three A1 (as the read side checks it), so the
         * preset leaves the generator as FFFF followed by A1 A1 A1 leaves it. */
        f->crc = 0xFFFF;
        for (int i = 0; i < 3; i++) f->crc = wd1772_crc16(f->crc, 0xA1);
        wr_load(f, 0xA1, 0x0020);
        break;
    case 0xF6: wr_load(f, 0xC2, 0x0080); break;
    case 0xF7: wr_load(f, (uint8_t)(f->crc >> 8), 0); f->wr_crc_pending = 1; break;
    default: f->crc = wd1772_crc16(f->crc, b); wr_load(f, b, 0); break;
    }
}

static void writer_start(wd1772_t *f) {
    f->wg = true;
    f->wr_clk = 0;
    f->wr_cell = 0;
    f->wr_last_data = false;
    f->wr_crc_pending = 0;
    next_write_byte(f);
}

static void writer_tick(wd1772_t *f) {
    f->wd = (f->wr_raw & 0x8000) && f->wr_clk < (f->fm ? WD_FM_WRITE_PULSE_CLKS : WD_WRITE_PULSE_CLKS);
    if (++f->wr_clk < (f->fm ? WD_FM_CELL_CLKS : WD_CELL_CLKS)) return;
    f->wr_clk = 0;
    f->wr_raw = (uint16_t)(f->wr_raw << 1);
    if (++f->wr_cell < 16) return;
    f->wr_cell = 0;
    next_write_byte(f);
}

/* ---- read side ---- */

static void on_mark_byte(wd1772_t *f, uint8_t b) {
    if (f->phase == PH_FIND_ID && b == 0xFE) {
        f->phase = PH_ID;
        f->id_pos = 0;
        f->crc = crc_marks(f, 0xFE);
    } else if (f->phase == PH_FIND_DAM && (b == 0xFB || b == 0xF8)) {
        f->status = (uint8_t)((f->status & ~WDS_RECTYPE) | (b == 0xF8 ? WDS_RECTYPE : 0));
        f->crc = crc_marks(f, b);
        f->phase = PH_DATA;
        f->byte_count = 0;
    }
}

static void id_complete(wd1772_t *f) {
    uint16_t c = f->crc;
    for (int i = 0; i < 4; i++) c = wd1772_crc16(c, f->idfield[i]);
    bool ok = c == (uint16_t)(f->idfield[4] << 8 | f->idfield[5]);
    switch (f->op) {
    case OP_TYPE1:
        if (f->idfield[0] == f->track) {
            if (ok) { f->status &= (uint8_t)~WDS_CRC; finish(f, 0); return; }
            f->status |= WDS_CRC;
        }
        f->phase = PH_FIND_ID;
        return;
    case OP_READ_ADDR:
        f->sector = f->idfield[0];
        finish(f, ok ? 0 : WDS_CRC);
        return;
    default:
        if (f->idfield[0] != f->track || f->idfield[2] != f->sector) { f->phase = PH_FIND_ID; return; }
        if (!ok) { f->status |= WDS_CRC; f->phase = PH_FIND_ID; return; }
        f->status &= (uint8_t)~WDS_CRC;
        f->field_len = 128 << (f->idfield[3] & 3);
        f->byte_count = 0;
        f->phase = f->op == OP_READ ? PH_FIND_DAM : PH_WR_GAP;
        return;
    }
}

static void on_byte(wd1772_t *f, uint8_t b, bool mark) {
    if (f->op == OP_NONE) return;
    switch (f->phase) {
    case PH_FIND_ID:
    case PH_FIND_DAM: {
        if (f->phase == PH_FIND_DAM && ++f->byte_count > (f->fm ? 30 : 43)) { f->phase = PH_FIND_ID; f->am_count = 0; }
        if (f->fm) { if (mark) on_mark_byte(f, b); return; }   /* in FM the mark is the AM */
        if (mark && b == 0xA1) { f->am_count++; return; }
        int marks = f->am_count;
        f->am_count = 0;
        if (marks >= 3) on_mark_byte(f, b);
        return;
    }
    case PH_ID:
        f->idfield[f->id_pos++] = b;
        if (f->op == OP_READ_ADDR) deliver(f, b);
        if (f->id_pos == 6) id_complete(f);
        return;
    case PH_DATA:
        deliver(f, b);
        f->crc = wd1772_crc16(f->crc, b);
        if (++f->byte_count == f->field_len) { f->phase = PH_CRC; f->byte_count = 0; }
        return;
    case PH_CRC:
        f->crcbuf[f->byte_count++] = b;
        if (f->byte_count < 2) return;
        if (f->crc != (uint16_t)(f->crcbuf[0] << 8 | f->crcbuf[1])) { finish(f, WDS_CRC); return; }
        if (f->command & 0x10) { f->sector++; search_start(f); return; }
        finish(f, 0);
        return;
    case PH_WR_GAP:
        f->byte_count++;
        if (f->byte_count == 2) f->drq = true;
        if (f->byte_count == (f->fm ? 11 : 22)) {
            if (f->drq) { finish(f, WDS_LOST); return; }
            f->phase = PH_WRITING;
            f->byte_count = 0;
            writer_start(f);
        }
        return;
    case PH_TRACK:
        deliver(f, b);
        return;
    default:
        return;
    }
}

/* An FM address mark in the last 16 cells: data FE or F8-FB with clock C7, FC with clock D7
 * (HB p. 38). Returns the data byte, or -1. */
static int fm_mark(uint16_t raw) {
    uint8_t c = 0, d = 0;
    for (int i = 7; i >= 0; i--) {
        c = (uint8_t)(c << 1 | ((raw >> (2 * i + 1)) & 1));
        d = (uint8_t)(d << 1 | ((raw >> (2 * i)) & 1));
    }
    if (c == 0xC7 && (d == 0xFE || (d >= 0xF8 && d <= 0xFB))) return d;
    if (c == 0xD7 && d == 0xFC) return d;
    return -1;
}

/* One cell (MFM or FM) from the data separator into the address mark detector. */
static void cell(wd1772_t *f, bool bit) {
    f->raw = (uint16_t)(f->raw << 1 | bit);
    f->raw_bits++;
    /* inside a field the bytes are counted, not searched for: the mark detector is off */
    bool in_field = f->phase == PH_ID || f->phase == PH_DATA || f->phase == PH_CRC;
    if (in_field) {
        if (f->raw_bits < 16) return;
        f->raw_bits = 0;
        uint8_t b = 0;
        for (int i = 7; i >= 0; i--) b = (uint8_t)(b << 1 | ((f->raw >> (2 * i)) & 1));
        on_byte(f, b, false);
        return;
    }
    if (f->fm) {
        int m = fm_mark(f->raw);
        if (m >= 0) { f->raw_bits = 0; on_byte(f, (uint8_t)m, true); return; }
    } else {
        if (f->raw == 0x4489) { f->raw_bits = 0; on_byte(f, 0xA1, true); return; }
        if (f->raw == 0x5224) { f->raw_bits = 0; on_byte(f, 0xC2, true); return; }
    }
    if (f->raw_bits < 16) return;
    f->raw_bits = 0;
    uint8_t b = 0;
    for (int i = 7; i >= 0; i--) b = (uint8_t)(b << 1 | ((f->raw >> (2 * i)) & 1));
    on_byte(f, b, false);
}

static void separator_tick(wd1772_t *f, bool rd) {
    int len = f->fm ? WD_FM_CELL_CLKS : WD_CELL_CLKS;
    if (rd && !f->rd_prev) {
        f->sep_pulse = true;
        int err = f->sep_phase - len / 2;
        f->sep_phase -= err / 2;
    }
    f->rd_prev = rd;
    if (++f->sep_phase >= len) {
        f->sep_phase -= len;
        bool bit = f->sep_pulse;
        f->sep_pulse = false;
        cell(f, bit);
    }
}

/* ---- events ---- */

static void on_timer(wd1772_t *f) {
    switch (f->phase) {
    case PH_DIRC:      step_pulse(f); break;
    case PH_STEP_WAIT:
        if (cmd_kind(f) != 0) type1_verify(f);
        else type1_iterate(f);
        break;
    case PH_SETTLE:    search_start(f); break;
    case PH_EDELAY:    after_delay(f); break;
    case PH_WT_FIRST:
        if (f->drq) { finish(f, WDS_LOST); break; }
        f->phase = PH_WAIT_INDEX;
        break;
    default: break;
    }
}

static void on_index(wd1772_t *f) {
    switch (f->phase) {
    case PH_SPINUP:
        if (++f->index_count >= WD_SPINUP_INDEX) begin(f);
        break;
    case PH_FIND_ID: case PH_ID: case PH_FIND_DAM:
        if (++f->index_count >= WD_VERIFY_INDEX) finish(f, f->op == OP_TYPE1 ? WDS_SEEK : WDS_RNF);
        break;
    case PH_WAIT_INDEX:
        if (f->op == OP_READ_TRACK) { f->phase = PH_TRACK; break; }
        f->phase = PH_TRACK_W;
        writer_start(f);
        break;
    case PH_TRACK: case PH_TRACK_W:
        finish(f, 0);
        break;
    default: break;
    }
}

/* ---- registers ---- */

uint8_t wd1772_peek(const wd1772_t *f, const wd1772_in_t *in, int reg) {
    switch (reg & 3) {
    case 1: return f->track;
    case 2: return f->sector;
    case 3: return f->data;
    default: break;
    }
    uint8_t s = (uint8_t)((f->status & ~WDS_MOTOR) | (f->mo ? WDS_MOTOR : 0));
    if (f->type1) {
        s &= (uint8_t)~(WDS_INDEX | WDS_TRACK0 | WDS_WPROT);
        if (in->ip) s |= WDS_INDEX;
        if (in->tr00) s |= WDS_TRACK0;
        if (in->wprt) s |= WDS_WPROT;
    } else {
        s = (uint8_t)((s & ~WDS_DRQ) | (f->drq ? WDS_DRQ : 0));
    }
    return s;
}

void wd1772_read(wd1772_t *f, int reg) {
    if ((reg & 3) == 0 && !f->intrq_hold) f->intrq = false;
    if ((reg & 3) == 3) f->drq = false;
}

void wd1772_write(wd1772_t *f, int reg, uint8_t val) {
    switch (reg & 3) {
    case 1: f->track = val; return;
    case 2: f->sector = val; return;
    case 3: f->data = val; f->drq = false; return;
    default: break;
    }
    if (!f->intrq_hold) f->intrq = false;

    if ((val & 0xF0) == 0xD0) {                         /* type IV */
        if (f->op != OP_NONE) {
            f->status &= (uint8_t)~WDS_BUSY;            /* the rest unchanged */
            f->op = OP_NONE;
            f->phase = PH_IDLE;
            f->wait = 0;
            f->wg = f->wd = false;
            f->idle_index = 0;
        } else {
            f->status = f->type1 ? (uint8_t)(f->status & WDS_SPINUP) : 0;
            f->type1 = true;
        }
        f->command = val;
        f->irq_cond = val & 0x0C;
        if (val & 0x08) { f->intrq = true; f->intrq_hold = true; }
        else if (val == 0xD0) f->intrq_hold = false;
        return;
    }
    if (f->op != OP_NONE) return;                       /* busy: only force interrupt */

    f->command = val;
    f->irq_cond = 0;
    f->drq = false;
    f->steps = 0;
    f->idle_index = 0;
    bool spin = !(val & 0x08) && !f->mo;
    f->mo = true;
    if (!(val & 0x80)) {
        f->op = OP_TYPE1;
        f->type1 = true;
        f->status = (uint8_t)(WDS_BUSY | (f->status & WDS_SPINUP));
        if (spin) f->status &= (uint8_t)~WDS_SPINUP;
    } else {
        f->type1 = false;
        f->status = WDS_BUSY;
        switch (val >> 4) {
        case 0x8: case 0x9: f->op = OP_READ; break;
        case 0xA: case 0xB: f->op = OP_WRITE; break;
        case 0xC:           f->op = OP_READ_ADDR; break;
        case 0xE:           f->op = OP_READ_TRACK; break;
        default:            f->op = OP_WRITE_TRACK; break;
        }
    }
    f->index_count = 0;
    f->phase = spin ? PH_SPINUP : PH_START;
}

void wd1772_clock(wd1772_t *f, const wd1772_in_t *in) {
    f->in_tr00 = in->tr00;
    f->in_wprt = in->wprt;
    f->fm = !in->mfm;
    bool index_edge = in->ip && !f->ip_prev;
    f->ip_prev = in->ip;

    if (f->step_hi > 0 && --f->step_hi == 0) f->step = false;

    if (index_edge) {
        if (f->op == OP_NONE) {
            if (f->irq_cond & 0x04) f->intrq = true;
            if (f->mo && ++f->idle_index >= WD_MOTOR_OFF_INDEX) f->mo = false;
        } else {
            on_index(f);
        }
    }
    if (f->op != OP_NONE && f->phase == PH_START) begin(f);
    else if (f->op != OP_NONE && f->wait > 0 && --f->wait == 0) on_timer(f);

    if (f->wg) writer_tick(f);
    else separator_tick(f, in->rd);
}
