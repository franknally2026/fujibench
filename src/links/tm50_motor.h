/* tm50_motor.h - port family "tm50-motor": the four-wire lead of a Tandon TM50 spindle motor.
 *
 * The DC spindle motor with its built-in AC tachometer ends in plug P1, which goes onto header J1
 * of whatever board runs the speed servo: the TM50's own motor control board (Tandon drawing
 * 210439 sheet 2) or the Atari 1050 main board. Both print the same pins:
 *
 *   1 +MOTOR (red)     2 MOTOR RET (blue)     3 -TACH (gray)     4 +TACH (yellow)
 *
 * The wires carry analog runs (graph/wire.h) beside their levels:
 *   - The board puts the voltage of its nets on every pin it is wired to (volts, from ground).
 *   - The motor puts the current of its armature on pins 1 and 2 as runs marked sum: amperes into
 *     the board's net, so pin 1 is minus and pin 2 plus the current through the winding while it
 *     is driven.
 *   - The tachometer winding puts its voltage on pin 3 (volts, from pin 4 as the board holds it):
 *     an AC signal whose frequency and size follow the motor's speed. An open winding puts no run
 *     at all; the board's net then carries only what the board's own parts give it.
 *
 * A pulled plug carries nothing: the motor gets no current, the board sees no tachometer. */
#ifndef LINKS_TM50_MOTOR_H
#define LINKS_TM50_MOTOR_H

#define TM50_MOTOR_FAMILY "tm50-motor"
enum { TM50_MOTOR_P = 1, TM50_MOTOR_RET = 2, TM50_TACH_N = 3, TM50_TACH_P = 4, TM50_MOTOR_PINS = 4 };

#endif
