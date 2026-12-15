/* spindle_rig.h - a test rig for the Atari 1050's spindle speed servo: the part of the 1050 main
 * board around U5, as a block that seats an LM2917 block and has J1 (family "tm50-motor") for the
 * TM50 spindle block's lead, plus a stand-in for the TM50 mechanism's hub (family "spindle-belt")
 * that clamps a diskette or not.
 *
 * Only the servo's parts are on the rig's board, solved by the bench's circuit solver
 * (src/analog.c) at 5 us steps, with U5's pins as sources: a pin U5 feeds a current into is a
 * current source, a pin it holds at a voltage a voltage source, and the rig presents the other
 * quantity back (lm2917.h). Values are the net list readings', a1050_dev/netlist_sams and
 * netlist_official (both circuit.json); where they differ the rig follows Sams and says so:
 *
 *   R61 470 (+12V to U5-9)  C51 1uF  R66 402 1%  VR2 2K  CR22 1N4446  R68 1M  R69 20K  C50 .01
 *   C47 .01  R81 150K (Sams; official 130K 1%)  C72 .022  R71 1M  C46 .1  R65 470  C48 .01
 *   C49 150pF to +12VS  R62 1K (Sams: +12VS to the Q6 base; official: ground. OPEN ITEM)
 *   Q4 2N4124  R63 4.7K (from MOTOR CONTROL)  R64 4.7K (from MOTOR RET)  Q6 TIP110  L6 3.3uH
 *   C43 47uF  C44 2.2uF  C45 .1  CR14 1N4446  R80 1 ohm  R79 360 + activity LED (J12).
 *
 * Stand-ins (ASSUMPTIONS, rig only): +12V an ideal 12.0 V (Q8, TP14); +12VS 11.9 V (Q3 2N4403
 * saturated); MOTOR CONTROL (U7 pin 11, PA3) an ideal 0.1 V when on and 3.2 V when off (Sams'
 * measured levels under that load); 2N4124 as the solver's 2N3904 model; 1N4446 as its 1N4148
 * model; TIP110 as two NPN dies with the data sheet's 8K and 120 ohm base-emitter resistors
 * (onsemi TIP110/D fig. 1), dies sized for its typical hFE 2500 at 1 A (about 2200 here); L6 with
 * 0.05 ohm. */
#ifndef SPINDLE_RIG_H
#define SPINDLE_RIG_H

#include <stdbool.h>
#include "graph/block.h"

typedef struct {
    double vr2;              /* VR2 wiper, 0 (CR22 end) .. 1 (R66 end) */
    double r81;              /* ohms */
    bool   r62_to_gnd;       /* the official reading: R62 from the Q6 base to ground */
    bool   q6_open, q6_short;/* Q6 collector-emitter open, or shorted */
    bool   clamped;          /* a diskette clamped on the hub */
} rig_cfg_t;

typedef struct rig rig_t;

rig_t   *rig_new(const rig_cfg_t *cfg);
void     rig_free(rig_t *r);
block_t *rig_spindle(rig_t *r);          /* the TM50 spindle block, for block_set */
void     rig_motor(rig_t *r, bool on);   /* N MOTOR CONTROL low (on) or high */
void     rig_clamp(rig_t *r, bool clamped);
void     rig_run(rig_t *r, double seconds);
double   rig_time(const rig_t *r);
/* The hub's mean speed over the next `seconds` (from its angle), in RPM. */
double   rig_measure_rpm(rig_t *r, double seconds);
double   rig_hub_rpm(const rig_t *r);    /* what the HUB port's pin 1 carries now */
double   rig_motor_rpm(const rig_t *r);
double   rig_v(const rig_t *r, const char *node);   /* a board node's voltage */
double   rig_motor_current(const rig_t *r);

#endif
