/* atari_9vac.h - Atari's 9 V AC wall transformer (C017945, "9 V AC 31 VA"), as a block.
 *
 * The external transformer of the 1050 (and of the 400/800, 810, 850, XF551: links/ac_power_9v.h).
 * The 1050 Field Service Manual (FD100330 Rev. 03): "The 120VAC which comes into the system is
 * stepped down to 9VAC by an external transformer ... An internal 2 amp fuse in the AC adaptor
 * provides current limiting protection" (p. 1-3), and "Consult the Atari 31 VA AC Power Adapter
 * Specification (#C017945)" (p. 6A-2). The Atari 8-bit FAQ (section 6.2) gives the C017945 as
 * "Input: 120V 60Hz 50W, Output: 9V AC 31 VA" (another listing of it: "120 VAC 60 Hz 40 Watts,
 * 9 VAC 3.4 AMP").
 *
 * One port, "PLUG" (family atari-9vac): the end of its cord. It puts the winding's open-circuit
 * voltage on the plug as a run and offers the winding's resistance as the port's parts, so the
 * load sees the output sag with its own current, as a real transformer's does.
 *
 * The winding is a sine EMF behind a resistance. The rating gives one point on its load line
 * (vac volts at va / vac amperes into a resistive load) and the open-circuit voltage the other:
 *   r = (v_open - vac) / (va / vac).
 * With the defaults, 12.0 V open and 9.0 V at 3.44 A, r = 0.87 ohm and the short-circuit current
 * is 13.8 A rms. v_open is an ASSUMPTION: no Atari document gives it; 11.96 V AC off load is one
 * owner's reading of a 1050 adapter on AtariAge (search snippet; the forum refuses automated
 * readers, unverified), and Sams measured 10.9 V AC at the pack with the 1050 running.
 * Leakage inductance, core saturation and the mains' own impedance are not modelled.
 *
 * Parameters:
 *   "mains"     on (default) or off: plugged into a live wall outlet. Off: no output.
 *   "hz"        60 (default; the C017945 is the North American version) or 50 (an International
 *               version is "TBD" in the FSM: the 50 Hz adapter's ratings are not known).
 *   "vac"       rated output, V rms (default 9.0, the label)
 *   "va"        rating, VA (default 31, the label): sets the rated current va / vac
 *   "v_open"    open-circuit output, V rms (default 12.0, ASSUMPTION, see above)
 *   "fault"     none (default), open-winding (no output at all: a burnt primary or secondary or a
 *               blown internal fuse look the same from the plug), or low-output (the EMF scaled by
 *               low_ratio: shorted turns or a sagging mains)
 *   "low_ratio" the EMF left with fault=low-output, 0..1 (default 0.5; a fault level the user
 *               picks, no real-world value behind it)
 *
 * Not modelled: the internal 2 A fuse's blowing (the FSM does not say whether it is in the
 * primary or the secondary, nor its type; its open state is fault=open-winding), heating.
 *
 * Its "power" hook is the wall plug (mains on or off). */
#ifndef BLOCKS_ATARI_9VAC_H
#define BLOCKS_ATARI_9VAC_H

#include "graph/block.h"

extern const block_class_t ATARI_9VAC_BLOCK;
block_t *atari_9vac_create(void);

/* Samples per second of the run on the plug: 25 us apart, a whole number of picoseconds. */
#define ATARI_9VAC_RATE 40000.0

#endif
