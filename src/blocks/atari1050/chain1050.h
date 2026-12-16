/* chain1050.h - the 1050's head side part by part, for the drive's "read_chain analog" setting:
 * the Tandon TM50-1 block (blocks/tm50: carriage, sensors, the head's EMF, the surface) and the
 * board's read chain and write/erase chain (rw1050: U22 uA733, U23 NE592, U24 LM311, U19, U20,
 * U18, U17, U15, U21 and the discrete parts), with U11's ERASE gate (blocks/sn7402) between them,
 * joined as the board joins them: rw1050's J6 linked to the mechanism's J6.
 *
 * It stands in for the behavioural head and carriage of drive1050.c while selected; the 6507,
 * the 6532, the WD2793 and the spindle stay where they are. RAW READ is the falling edge of the
 * section's N_READ_DATA at the time the section gives it. The write data pulses (WD) of one
 * drive clock go into the section in the next (a fixed 1 us delay), 250 ns wide each.
 *
 * It is slow (rw1050 steps every 10 ns: some 0.6 s of CPU for every ms of drive time while the
 * disk turns), so it is meant for looking at the read and write chain, not for running programs.
 * Both are stepped on every drive clock while it is selected. */
#ifndef BLOCKS_ATARI1050_CHAIN1050_H
#define BLOCKS_ATARI1050_CHAIN1050_H

#include "drive1050.h"

typedef struct chain1050 chain1050_t;

/* Built from the drive as it stands: the carriage at the drive's position, the diskette's
 * surfaces copied onto the mechanism's, the lever. NULL when a part cannot be made. */
chain1050_t *chain1050_create(const drive1050_t *d);
/* Hands the carriage and the surfaces back to the drive and frees it. */
void chain1050_destroy(chain1050_t *c, drive1050_t *d);
/* The diskette changed in the drive: copy it onto the mechanism. */
void chain1050_reload(chain1050_t *c, const drive1050_t *d);

/* One drive clock starting at t_ns: phases (bit k = NS0k+1 energized), WG, the WD pulse times of
 * the clock before, N RESET, the hub's speed. Puts the RAW READ edges (ns) of this clock in raw,
 * returns how many. */
int  chain1050_clock(chain1050_t *c, double t_ns, uint8_t phases, bool wg, const double *wd, int nwd,
                     bool reset, double rpm, bool lever_down, double *raw, int max);

double chain1050_head(const chain1050_t *c);        /* half tracks */
bool   chain1050_t00_lit(const chain1050_t *c);
bool   chain1050_wp_lit(const chain1050_t *c);
/* For probing: the section's voltage and level on a net ("TP1", "TP5", "TP16", "N_READ_DATA"). */
double chain1050_volts(const chain1050_t *c, const char *net);

#endif
