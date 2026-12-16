/* ac_power_9v.h - port family "atari-9vac": the 9 V AC power plug of Atari's wall transformer and
 * the jack it goes into.
 *
 * One plug for a whole family of devices. The Atari C017945 adapter (9 V AC, 31 VA) is listed for
 * use with the 400, 800, 810, 822, 850, 1200XL, 1010, 1020, 1050, XF551 and PCF554 [Atari 8-bit
 * FAQ, section 6.2, "Atari#: C017945 ... Use with: ..."]; the 1050's Field Service Manual
 * (FD100330 Rev. 03, 1985, spec page 6A-2) asks for "the Atari 31 VA AC Power Adapter
 * Specification (#C017945)". So this is the family of the 1050's J13, the XF551's AC input jack
 * J1, the 810's and the 800's power jacks alike: an adapter's plug fits any of them, as on the
 * real machines.
 *
 * The plug is a coaxial barrel with two contacts (the jack on the 1050 has three lugs, the third
 * unconnected: J13 pin 3 in Atari's drawing, pin 2 in Sams'):
 *     1  PIN     the centre contact (Sams: "J13 tip", AC1 on the 1050)
 *     2  SLEEVE  the outer contact (on the 1050 to S1, then AC2)
 * The winding is floating and AC has no polarity, so neither contact is "ground".
 *
 * What crosses the link:
 * - Levels. While the winding is live, the source drives pin 1 DRIVE(S_SUPPLY, 1) and pin 2
 *   DRIVE(S_SUPPLY, 0), so a board read at the level of nets (the fast "is power present" path
 *   the 810 uses) sees a supply; with no mains, an open winding or nothing plugged in, both are
 *   DRV_Z.
 * - The waveform. Pin 1 carries an analog run (graph/wire.h, port_init_runs): the instantaneous
 *   open-circuit voltage of the winding, pin 1 minus pin 2, in volts. A run holds AC9V_SPAN
 *   samples before the source's current time and AC9V_SPAN after it, so a load stepping on the
 *   same span reads the samples for its own step whether the source has stepped first or not
 *   (ac9v_sample). No run while the winding is dead.
 * - The winding's source resistance, the one electrical part of the plug's line that a load
 *   must know to see the output sag under its own current: the source port's `parts` is an
 *   ac9v_source_t (as an SIO jack offers sio_jack_parts_t). The load reads it with ac9v_source.
 *
 * A load solves its own circuit against that Thevenin source (EMF from the run, R from parts).
 * The load's current does not go back over the link: nothing in the adapter depends on it
 * (its fuse is not modelled; see the adapter's header). */
#ifndef LINKS_AC_POWER_9V_H
#define LINKS_AC_POWER_9V_H

#include <stdbool.h>
#include <stddef.h>
#include "graph/block.h"

#define AC9V_FAMILY "atari-9vac"
enum { AC9V_PIN = 1, AC9V_SLEEVE = 2, AC9V_PINS = 2 };

/* Samples on each side of the source's current time in one run: 2 * AC9V_SPAN <= PIN_RUN_MAX. */
#define AC9V_SPAN 16

/* The source's side of the plug, offered on its port's `parts`. */
typedef struct {
    double r_ohm;       /* the winding's resistance seen at the plug (secondary + reflected primary + cord) */
} ac9v_source_t;

static inline const char *ac9v_pin_name(int pin) {
    static const char *const names[AC9V_PINS + 1] = { "", "PIN", "SLEEVE" };
    return pin >= 1 && pin <= AC9V_PINS ? names[pin] : "";
}

/* For a load: the source at the far end of its jack's link, or NULL when nothing is plugged in
 * or what is plugged in offers none (a dead winding still offers its resistance; whether it is
 * live is the run). */
static inline const ac9v_source_t *ac9v_source(const port_t *jack) {
    const link_t *l = jack->link;
    if (!l) return NULL;
    const port_t *far = l->a == jack ? l->b : l->a;
    return far->parts;
}

/* For a load: the open-circuit voltage at bench time t (picoseconds) from the run r on pin 1, by
 * linear interpolation between samples; false when r is NULL or does not cover t. */
static inline bool ac9v_sample(const pin_run_t *r, uint64_t t, double *v) {
    if (!r || r->n < 2 || r->rate <= 0 || t < r->at) return false;
    double k = (double)(t - r->at) * 1e-12 * r->rate;
    int i = (int)(k + 1e-6);                     /* a time on the sample grid is that sample */
    double f = k - i;
    if (f < 1e-6) f = 0;
    if (i > r->n - 1 || (i == r->n - 1 && f > 0)) return false;
    if (f == 0) { *v = r->v[i]; return true; }
    *v = r->v[i] + (r->v[i + 1] - r->v[i]) * f;
    return true;
}

#endif
