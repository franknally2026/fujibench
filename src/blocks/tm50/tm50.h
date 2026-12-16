/* tm50.h - the Tandon TM50-1 drive mechanism of an Atari 1050 (Atari FA100514) as a block.
 *
 * Single sided, 40 tracks at 48 tpi, driven directly by the 1050's main board: no Shugart
 * interface, no index sensor (the 1050's firmware makes the index from the 6532 timer). The
 * mechanism is what the FSM (FD100330 p. 1-6) lists: the head carriage (read/write and erase
 * head, pressure pad), the four phase stepper motor and its band, the write protect sensor, the
 * track 00 sensor and the diskette enable switch; the disk turns on a hub driven by a belt from
 * the spindle motor. Ports, by the board's connector each lead plugs into (links/tm50.h):
 *   "J6"   tm50-head      the head: EMF out as analog runs, write and erase current in
 *   "J10"  tm50-track00   track 00 photo interrupter (LED + photo transistor)
 *   "J11"  tm50-wprot     write protect photo sensor (LED + photo transistor)
 *   "J14"  tm50-enable    diskette enable switch (N.O., COM, N.C.)
 *   "J15"  tm50-stepper   four unipolar phases and two centre taps
 *   "HUB"  spindle-belt   the belt from the spindle motor (links/spindle_belt.h, proposed)
 * The mechanism has no electronics of its own: every sensor and coil works only with what its own
 * lead brings, and a lead unplugged takes that part out.
 *
 * Behaviour (sources and assumptions in tm50.c):
 *   - Stepper: phase k (J15 pin k) energized pulls the rotor to half tracks k-1, k+3, ... ; one
 *     phase on = one half track, two adjacent phases on = between them, opposite phases = no
 *     pull. The carriage is a damped second-order system: a single half step reaches the next
 *     position in "step_ms" and rings down within 5 % in "settle_ms". Stops at half track 0 and
 *     at "stop". With HRM table 69's ordering (NS01 -> NS02 -> NS03 -> NS04 steps inward), J15-1
 *     holds half track 0.
 *   - Track 00: a flag on the carriage interrupts the J10 light path while the head is below
 *     "t00_edge" half tracks (track 0 and 0.5); "t00_flag" = "blocks" (default, HRM 10.16) or
 *     "passes" (the FSM p. 4-11 waveform labels) chooses which way round.
 *   - Faults a repair meets: "t00_fault" = "dark" (dead LED, dirty or open photo transistor: the
 *     sensor never sees light) or "lit" (the flag bent out of the light path: it always does);
 *     "t00_edge" moved = a misaligned sensor; "friction" = dry, sticky rails (old grease);
 *     "head_mv" lowered = a dirty or worn head (a weaker signal into the read chain).
 *   - Write protect: the J11 light passes through the disk's notch; a tab over it (or a disk
 *     without a notch) blocks it. No disk: the light passes.
 *   - Diskette enable lever ("lever" down/up): down clamps a disk in on the hub and loads the
 *     head; the J14 switch has COM on N.C. with the lever down (FSM p. 4-11: enabled = U6 pin 10
 *     at 0 V) and on N.O. with it up.
 *   - Disk: one surface per half track position (0..stop), each one revolution of 0.25 us samples
 *     at 288 RPM (833,333), allocated when first written. The head reads and writes the slot it
 *     is within a quarter of a half track of, and nothing while further off.
 *   - Head EMF: a Lorentzian pulse per flux reversal, alternating in sign with the reversal's
 *     direction, height "head_mv" (an isolated pulse at track 0 and 288 RPM) scaled by the
 *     linear speed under the head, width from flux.h's outer/inner track values.
 *
 * Parameters (set): "lever" down/up, "t00_flag" blocks/passes, "t00_fault" none/dark/lit,
 * "t00_edge" (half tracks),
 * "stop" (half tracks), "step_ms", "settle_ms", "friction" (half tracks/s^2, 0 = clean rails),
 * "head_mv", "head" (put the carriage at a half track by hand). */
#ifndef BLOCKS_TM50_H
#define BLOCKS_TM50_H

#include <stdbool.h>
#include <stdint.h>

#include "graph/block.h"
#include "flux.h"
#include "links/tm50.h"
#include "links/spindle_belt.h"

#define TM50_REV_SAMPLES 833333         /* 208.333 ms (288 RPM) at FLUX_SAMPLE_US */
#define TM50_NOMINAL_RPM 288.0
#define TM50_SLOTS       100            /* half track positions a surface can hold (stop <= 99) */

enum { TM50_J6, TM50_J10, TM50_J11, TM50_J14, TM50_J15, TM50_HUB, TM50_NPORTS };

extern const block_class_t TM50_BLOCK;
block_t *tm50_create(void);

/* The diskette: a blank one has nothing recorded. Inserting replaces what was in; the lever is
 * the "lever" parameter (or tm50_set_lever). */
bool tm50_insert_blank(block_t *b, bool write_protect_tab);
void tm50_eject(block_t *b);
void tm50_set_write_protect_tab(block_t *b, bool on);
void tm50_set_lever(block_t *b, bool down);
/* Records nbits bit cells (first in bit 7 of bits[0], a reversal at each 1) evenly around one
 * revolution of half track position ht, replacing what was there. */
bool tm50_load_track(block_t *b, int ht, const uint8_t *bits, int nbits);
const flux_track_t *tm50_surface(const block_t *b, int ht);     /* NULL: nothing recorded */

/* Inspection */
double tm50_head_position(const block_t *b);    /* half tracks, continuous */
int    tm50_halftrack(const block_t *b);        /* nearest half track */
double tm50_disk_rpm(const block_t *b);         /* 0 unless clamped on a turning hub */
bool   tm50_clamped(const block_t *b);
bool   tm50_writing(const block_t *b);
bool   tm50_erasing(const block_t *b);
bool   tm50_written(const block_t *b);          /* the surface was written since the disk went in */
bool   tm50_t00_lit(const block_t *b);          /* the track 00 photo transistor sees light */
bool   tm50_wp_lit(const block_t *b);           /* the write protect photo transistor sees light */

#endif
