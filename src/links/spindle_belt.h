/* spindle_belt.h - port family "spindle-belt": the drive belt from a spindle motor's pulley to a
 * drive mechanism's flywheel/hub (Atari 1050: "a DC motor which indirectly drives the diskette.
 * It is attached by a drive belt to a flywheel which rotates the disk", FSM FD100330 p. 1-6).
 *
 * PROPOSED interface (not yet agreed with the spindle block's author). Two pins:
 *   1 HUB SPEED  spindle -> mechanism: an analog run (graph/wire.h) of the hub's speed in RPM
 *                as the belt turns it (after the motor, the belt's slip and the flywheel's
 *                inertia, which are the spindle block's business). The mechanism takes the last
 *                sample of the latest run; no run, or no cable, is a hub at rest.
 *   2 CLAMPED    mechanism -> spindle: high while a diskette is clamped on the hub (lever down
 *                with a disk in), low otherwise: the extra drag the motor sees. How much drag
 *                a clamped disk adds is the spindle block's parameter (no source gives it).
 * The 1050 has no index sensor; the hub carries no angle. */
#ifndef LINKS_SPINDLE_BELT_H
#define LINKS_SPINDLE_BELT_H

#define SPINDLE_BELT_FAMILY "spindle-belt"
enum { BELT_SPEED = 1, BELT_CLAMPED = 2, BELT_PINS = 2 };

static inline const char *belt_pin_name(int pin) {
    static const char *const names[BELT_PINS + 1] = { "", "HUB SPEED", "CLAMPED" };
    return pin >= 1 && pin <= BELT_PINS ? names[pin] : "";
}

#endif
