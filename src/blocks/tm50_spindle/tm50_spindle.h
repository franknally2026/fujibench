/* tm50_spindle.h - the spindle drive of a Tandon TM50 mechanism as a block: the DC drive motor
 * with its built-in AC tachometer, the belt, and the spindle pulley (the flywheel) with the hub.
 *
 * Ports:
 *   P1   family "tm50-motor" (links/tm50_motor.h): the motor's four-wire lead, onto J1 of the
 *        board that runs the speed servo (the Atari 1050 main board, or the TM50's own).
 *   HUB  family "spindle-belt" (links/spindle_belt.h, the TM50 mechanism block's interface): this
 *        block puts the hub's speed in RPM on pin 1 (after the belt and the flywheel); the
 *        mechanism holds pin 2 (CLAMPED) high while a diskette is clamped, which adds the
 *        parameter disk_drag to the hub's friction.
 *
 * Sources: Tandon "TM50 OEM Operating and Service Manual" 1983 (bitsavers): p.2-3 spec table
 * (300 RPM +-1.5 %, motor start time one second maximum), 4-13/4-14 (belt drive, "D.C. motor
 * with a built in integral tachometer", tach "12 volts A.C."), drawing 210439 sheet 2 (PDF p.92,
 * J1 pinout and the LM2917 servo). Sams Computerfacts CD13 (1987) p.6: motor 11 ohm between P1-1
 * and P1-2, tach 186 ohm between P1-3 and P1-4; schematic voltages Q4 B 0.2 V, Q6 E 7.0 V
 * running. Atari 1050 FSM: 288 RPM +-3 %.
 *
 * The model (every number a parameter, see tm50_spindle.c for the defaults and their marks):
 *   - Armature: L dI/dt = V - Ke w_m - R I, with V = V(P1-1) - V(P1-2) as the board presents
 *     them; the current is put back on P1-1/P1-2 as runs (sum). Torque Ke I. Open winding (or a
 *     missing voltage): no current.
 *   - Tachometer: an AC voltage on P1-3 (above P1-4) of tach_cycles cycles per motor turn and an
 *     amplitude in proportion to the speed (tach_vpk at 300 spindle RPM). Fault "open": no run on
 *     P1-3; "short": 0 V.
 *   - Belt: motor pulley to spindle pulley, ratio `ratio`. It grips (both turn together) while the
 *     torque it must carry is within its grip; beyond, it slips, carrying a sliding torque (0.8 of
 *     the grip, plus a part growing with the slip speed). `belt_slip` (0 healthy .. 1 no grip)
 *     takes grip away, as a worn, stretched or oily belt does; `belt` = off has none fitted.
 *   - Inertias: motor rotor and spindle with its pulley (the flywheel). Friction: motor brushes
 *     and bearings, spindle bearings (Coulomb, rounded off within 0.2 rad/s of standstill), and
 *     the DRAG the mechanism puts on the hub.
 * The block steps every 5 us of its own. */
#ifndef BLOCKS_TM50_SPINDLE_H
#define BLOCKS_TM50_SPINDLE_H

#include "graph/block.h"

extern const block_class_t TM50_SPINDLE_BLOCK;
block_t *tm50_spindle_create(void);

/* For instruments and tests: the hub's and the motor's speed in RPM, the armature current (A). */
double tm50_spindle_rpm(const block_t *b);
double tm50_spindle_motor_rpm(const block_t *b);
double tm50_spindle_current(const block_t *b);
/* The hub's angle in turns (0 .. 1), for tests: the port carries no angle (the 1050 has no index
 * sensor). */
double tm50_spindle_angle(const block_t *b);

#endif
