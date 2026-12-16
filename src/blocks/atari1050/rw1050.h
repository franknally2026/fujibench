/* rw1050.h - the Atari 1050 board's read chain and write/erase chain (FSM sheet 1 and the U15
 * corner of sheet 3), as a section the 1050 board block holds. It is not a block: it is part of
 * the 1050's board, with that board's chips seated in it as chip blocks and its discrete parts in
 * its own analog circuits, and the board block gives it its J6 head connector port.
 *
 * Parts (designators and nets as a1050_dev/netlist_official/circuit.json; values per NOTES.md):
 *   chip blocks: U22 uA733 (blocks/ua733), U23 NE592 (blocks/ne592), U24 LM311 (blocks/lm311),
 *     U19 74LS86 (blocks/ttl, TTL_74LS86), U20 74LS221 (blocks/sn74221), U18 74LS74
 *     (blocks/sn7474), U17 7406 (blocks/ttl7400, TTL_7406), U15 74LS123 (blocks/sn74123);
 *   in the circuits: U21 CA3086 (chips/ca3086_analog), Q1/Q3 2N4403, Q2 2N4124, CR1-CR11, CR23,
 *     R1-R40 (less R34), R53-R55, C2-C23, C38, C39, L1-L3, and the head on J6.
 * U11 (74LS02), whose gate on pins 1-3 makes ERASE from N INT WRT BUSY and U15's 2Q, belongs to
 * the rest of the board: ERASE comes in, N_INT_WRT_BUSY and N_U15_5 go out (nets below).
 *
 * The nets it shares with the rest of the board (rw1050_drive sets what the rest drives on them):
 *   in:  NWRT (U16 pin 10, write gate inverted; a 74LS04 output), WRITE_DATA (U13 WD, pin 31),
 *        N_RESET (U4 pin 3, the 555), ERASE (U11 pin 1); the +5 V and +12VF rails (rw1050_power)
 *   out: N_READ_DATA (to U13 RAW READ, pin 27), N_INT_WRT_BUSY, INT_WRT_BUSY, N_U15_5 (U15 2Q)
 *
 * Time: the section steps 10 ns at a time (RW1050_DT); its head circuit (the head, the read
 * diode switch, the write current switches, the +6 V and +12VS supplies) every 50 ns. Each chip
 * answers one step after its inputs change, close to an LS gate's delay. The board block calls
 * rw1050_run with the time its own step has reached. The section reads the head's EMF off the J6
 * runs at its own step's time (the mechanism's runs hold its last 4 us, links/tm50.h), and puts
 * on J6 the levels of its last head-circuit step, so call it at least every few microseconds.
 *
 * Faults (rw1050_fault): "U23:removed", "U22.10:open" (a lifted pin: an open supply pin leaves
 * the chip unpowered), "R39:open", "C17:short", "C17=330p" (a wrong value), "REF:ok" (restored).
 * The head unplugged is the J6 link pulled. */
#ifndef BLOCKS_ATARI1050_RW1050_H
#define BLOCKS_ATARI1050_RW1050_H

#include <stdbool.h>
#include "graph/block.h"

#define RW1050_DT      10000    /* ps */
#define RW1050_HW_DIV  5        /* the head circuit steps every 5 RW1050_DT */

typedef struct rw1050 rw1050_t;

/* Where the readings of the schematic disagree (NOTES.md "open items"); zero is the default. */
typedef struct {
    bool cr5_on_5v;     /* CR5's anode on +5 V (Sams) instead of +6 V (Atari sheet 1) */
    bool c2_68pf;       /* C2 68 pF (Atari sheet 1 as read) instead of .68 uF (Sams) */
} rw1050_variant_t;

/* j6: the board block's J6 port (family "tm50-head", links/tm50.h, 5 pins, with runs), which this section reads
 * and drives. NULL on failure. */
rw1050_t *rw1050_create(port_t *j6, const rw1050_variant_t *v);
void      rw1050_destroy(rw1050_t *rw);

/* The rails as the board's regulators hold them (volts; 0 = off). */
void        rw1050_power(rw1050_t *rw, double v5, double v12f);
/* What the rest of the board drives on one of the shared nets (see above). */
const char *rw1050_drive(rw1050_t *rw, const char *net, drive_t d);
/* Brings every part to its operating point with the rails, inputs and faults as they stand (the
 * capacitors charged as after a long time powered): the start of a run. False when a circuit has
 * no operating point. */
bool        rw1050_start(rw1050_t *rw);
void        rw1050_run(rw1050_t *rw, ps_t until);
ps_t        rw1050_now(const rw1050_t *rw);
const char *rw1050_fault(rw1050_t *rw, const char *spec);

/* Probing: a net by name (any net of the section, e.g. "TP1", "TP5", "TP16", "READ_DATA",
 * "HEAD_CT", "+12VS"), its voltage (NAN for a net with no analog node) and its logic level. */
int    rw1050_net(const rw1050_t *rw, const char *name);
double rw1050_volts(const rw1050_t *rw, int net);
int    rw1050_level(const rw1050_t *rw, int net);
/* The head currents at the last head-circuit step, amperes out of the head into the board through
 * J6-1 (a), J6-3 (b) and J6-4 (erase). On J6 itself (links/tm50.h) they go out as the levels
 * the mechanism reads: an end or the erase pin pulled low while its current flows. */
void   rw1050_head_currents(const rw1050_t *rw, double *ia, double *ib, double *ie);
/* Called after every step (for instruments and tests). */
typedef void (*rw1050_probe_fn)(void *ctx, const rw1050_t *rw, ps_t t);
void   rw1050_set_probe(rw1050_t *rw, rw1050_probe_fn fn, void *ctx);

/* The one-shot widths the board's parts give as they now stand, by the data sheets' formulas
 * (U20: ln2 R39 C17; U15: K R55 C39 and K R54 C38, K = SN74123_K), in seconds: for a fast path
 * that does not step the section, and for checking it. */
void   rw1050_nominal_widths(const rw1050_t *rw, double *read_window, double *wrt_busy, double *erase_delay);

#endif
