/* floppy525.h - a double sided 5.25 inch minifloppy drive mechanism as a block.
 *
 * A Shugart-interface drive of the SA455 / TEAC FD-55B class (48 tpi, 40 cylinders, two heads,
 * 300 RPM), as fitted to controller boards such as the Atari XF551's (Mitsumi D503 or Chinon
 * there). Two ports:
 *   "J1"  the 34 pin signal connector, family "floppy-34" (links/floppy34.h), to the controller's
 *         ribbon;
 *   "J2"  the 4 pin power connector, family "floppy-power-4" (links/floppy_power.h).
 * Everything it does comes from those two: its logic runs from +5 V, its spindle motor and
 * stepper from +12 V. Unpowered it drives nothing.
 *
 * Behavior, from the TEAC FD-55BV specification (section 1-8-3, pp. 115-123) and the Shugart
 * SA455/SA465 Reference Manual (sections 1.6, 2.2):
 *   - Only the DRIVE SELECT line named by the "ds" strap selects it. Every input and output except
 *     MOTOR ON (and IN USE) is effective only while it is selected; unselected, its outputs are
 *     released (open collector, nothing driven).
 *   - MOTOR ON low runs the spindle; with the "ml" strap on, the spindle also runs while the
 *     front indicator is lit, which here (indicator condition 1: DRIVE SELECT) means while the
 *     drive is selected. The spindle comes up to speed in "spinup_ms" (TEAC: within 400 ms;
 *     SA455: 300 ms typical, 500 ms worst case).
 *   - READY: a disk in, the door closed, the motor commanded on, the disk above 50 % of rated
 *     speed, two index pulses counted since, and the index interval within +-6 % of 200 ms.
 *     Lost at once when MOTOR ON goes false. INDEX and READ DATA come out only while ready.
 *   - INDEX: one pulse a revolution from the index hole, "index_ms" wide at rated speed (TEAC
 *     figure 106: 2-5.5 ms). The flux surface's sample 0 lies at the leading edge of the hole.
 *   - STEP moves the head one track on the trailing (rising) edge, in toward the spindle while
 *     DIRECTION is low; a step out with TRACK 00 true and any step while writing are ignored.
 *     The carriage takes MOVE_MS per track (see floppy525.c); step timing outside the data
 *     sheet's limits is counted (floppy525_step_violations) but not punished, as the real
 *     margin of the stepper is not documented.
 *   - TRACK 00: the carriage is at cylinder 0 (an optical sensor on the FD-55).
 *   - SIDE ONE SELECT low selects head 1, high head 0.
 *   - WRITE GATE low with the drive selected and the disk not protected puts the drive in write
 *     mode: each falling edge of WRITE DATA reverses the write current, and the surface under the
 *     head takes its direction. WRITE PROTECT reports the tab over the disk's notch.
 *   - READ DATA: a 1 us low pulse for each flux reversal out of the read chain (flux.h).
 *   - The "terminator" network (MOTOR ON, DIR, STEP, WRITE DATA, WRITE GATE, SIDE, IN USE) and the
 *     soldered terminator on the strapped DRIVE SELECT line pull those inputs up while +5 V is on.
 *
 * The disk is a magnetic surface per side and cylinder (flux.h), each 800,000 samples of 0.25 us
 * (one revolution at 300 RPM), sample 0 at the index hole. A slot with nothing recorded reads as
 * silence. Disk images (ATR) are loaded by a later step through the track API below.
 *
 * Parameters (set): "ds" 0-3, "ml" on/off, "pin34" open/ready, "terminator" on/off, "tracks" 40/80,
 * "rpm" (rated speed of this unit, nominal 300), "spinup_ms", "spindown_ms", "index_ms",
 * "door" closed/open.
 * Faults (the common ones of real drives; healthy by default): "t00_fault" none/stuck-on/stuck-off
 * (the track 00 sensor), "t00_cyl" -1..3 (where it reports: 0 aligned, -1 never reached before
 * the stop), "rails_drag" 1-100 (travel time per track, times the healthy 5.8 ms: hardened grease),
 * "rails_seized" on/off, "head_gain" 0.05-2 and "head_noise" 0-50 (the read chain, 1 = a clean head:
 * a dirty or worn head reads lower and noisier, flux.h). */
#ifndef BLOCKS_FLOPPY525_H
#define BLOCKS_FLOPPY525_H

#include <stdbool.h>
#include <stdint.h>

#include "graph/block.h"
#include "flux.h"
#include "links/floppy34.h"
#include "links/floppy_power.h"

#define FLOPPY525_REV_SAMPLES 800000    /* 200 ms at FLUX_SAMPLE_US */
#define FLOPPY525_SLOTS       84        /* head positions a disk side can hold (80 tracks + the inner stop) */

enum { FLOPPY525_J1 = 0, FLOPPY525_J2 = 1 };

extern const block_class_t FLOPPY525_BLOCK;
block_t *floppy525_create(void);

/* The disk. A blank disk has nothing recorded on it (a new, never formatted disk). Inserting
 * replaces whatever disk was in. The write protect tab and the index hole are the disk's: a
 * single sided disk turned over shows the drive no index hole. */
bool floppy525_insert_blank(block_t *b, bool write_protect_tab);
void floppy525_eject(block_t *b);
void floppy525_set_write_protect_tab(block_t *b, bool on);
void floppy525_set_index_hole(block_t *b, bool seen);
/* Records `nbits` bit cells (first in bit 7 of bits[0], a reversal at each 1) evenly around one
 * revolution of side `side`, position `track`, replacing what was there (flux_write_cells). */
bool floppy525_load_track(block_t *b, int side, int track, const uint8_t *bits, int nbits);
/* Copies a surface (its sample count must be FLOPPY525_REV_SAMPLES). */
bool floppy525_load_flux(block_t *b, int side, int track, const flux_track_t *src);

/* Inspection */
const flux_track_t *floppy525_surface(const block_t *b, int side, int track);  /* NULL: nothing recorded */
bool     floppy525_disk_in(const block_t *b);
bool     floppy525_written(const block_t *b);      /* written since the disk went in */
double   floppy525_speed(const block_t *b);        /* spindle, fraction of 300 RPM */
int      floppy525_cylinder(const block_t *b);     /* where the carriage is */
int      floppy525_head(const block_t *b);         /* 0 or 1 */
bool     floppy525_ready(const block_t *b);
bool     floppy525_led(const block_t *b);
uint32_t floppy525_step_violations(const block_t *b);

#endif
