/* tm50.h - the cable families between an Atari 1050's main board and its Tandon TM50-1 drive
 * mechanism, one per connector, named and numbered as Atari's official schematic (FSM FD100330,
 * sheets 1 and 3, "1050 Schematic (Tandon)") prints them. A cable joins one family only, so the
 * board's J6 takes the mechanism's head lead and nothing else.
 *
 * "tm50-head" (J6, sheet 1): the read/write head. A centre-tapped read/write winding between
 *   pins 1 and 3 (centre tap pin 2) and an erase coil between pins 2 and 4. The sheet prints the
 *   ground pin as "0"; fujibench numbers pins from 1, so printed pin 0 is port pin 5.
 *   Mechanism -> board: the head's EMF as analog runs (graph/wire.h) on pins 1 and 3, volts
 *     relative to the centre tap (pin 1 = +e/2, pin 3 = -e/2), 0.25 us apart; each run holds the
 *     last TM50_EMF_HISTORY samples up to the mechanism's step, v[0] at `at`, so a reader that
 *     steps more slowly than the mechanism takes every sample newer than the last one it used.
 *     The EMF is 0 V while the head is unloaded, off track, over a blank surface or the disk is
 *     still; there is no run (n = 0) while write current flows (the board drives the coil then).
 *     The pins carry no logic level from the mechanism (it is a coil).
 *   Board -> mechanism: write and erase current, as levels. Write current flows in one half of
 *     the winding while the board holds the centre tap high (any strength from S_RES up: the
 *     1050 puts +12VS through Q1, or +6V through CR5) and pulls that end (pin 1 or pin 3) low
 *     with at least S_STRONG (U21's collector through CR3/CR4). Pin 1 low magnetizes the surface
 *     one way (recorded as 1), pin 3 low the other (0); both ends low cancel. Erase current: pin
 *     4 pulled low (S_STRONG, U17 through R2) with the centre tap high.
 *
 * "tm50-track00" (J10, sheet 3, "TM50 TRACK 00 SENSOR"): 1 LED anode (board: R57 150 to +5V),
 *   2 LED cathode (GND), 3 photo transistor collector (+5V), 4 photo transistor emitter (board:
 *   R58 100 to the Q5 base, R60 10K to GND). The mechanism puts the collector's level on pin 4
 *   at S_RES while the transistor is lit, nothing while dark.
 *
 * "tm50-wprot" (J11, sheet 3, "WRITE PROTECT PHOTO TRANSISTOR"): 1 PINK LED anode (board: JP5,
 *   R82 150 to +5V), 2 COM BLUE photo transistor emitter (GND), 3 WHT photo transistor
 *   collector (board: JP7 to the sense node, R51 20K to +5V), 4 BLACK LED cathode (GND). Lit, the
 *   mechanism puts pin 2's level on pin 3 at S_RES; dark, nothing.
 *
 * "tm50-enable" (J14, sheet 3, the diskette enable switch): 1 N.O., 2 COM, 3 N.C. A changeover
 *   contact: the mechanism passes what the board puts on COM to the contact that is closed, and
 *   that contact's level back to COM.
 *
 * "tm50-stepper" (J15/P15, sheet 3, "TM 50 STEPPER MOTOR"): 1 YELLOW, 2 BROWN, 3 ORANGE,
 *   4 BLACK (the four phase ends: U2-3, U2-6, U3-3, U3-6 = NS01..NS04), 5 RED, 6 RED (centre
 *   taps, +12V). A phase is energized while its end is pulled low (S_STRONG) and its centre tap
 *   is held high (S_STRONG). Which red wire feeds which windings comes from the Sams interconnect
 *   diagram (P15-6 windings 1 and 3, P15-5 windings 2 and 4); the board ties both to +12V. */
#ifndef LINKS_TM50_H
#define LINKS_TM50_H

#include <string.h>

#define TM50_HEAD_FAMILY    "tm50-head"
#define TM50_T00_FAMILY     "tm50-track00"
#define TM50_WPROT_FAMILY   "tm50-wprot"
#define TM50_ENABLE_FAMILY  "tm50-enable"
#define TM50_STEPPER_FAMILY "tm50-stepper"

enum { J6_HEAD_1 = 1, J6_CT = 2, J6_HEAD_3 = 3, J6_ERASE = 4, J6_GND = 5, J6_PINS = 5 };
enum { J10_LED_A = 1, J10_LED_K = 2, J10_PT_C = 3, J10_PT_E = 4, J10_PINS = 4 };
enum { J11_LED_A = 1, J11_PT_E = 2, J11_PT_C = 3, J11_LED_K = 4, J11_PINS = 4 };
enum { J14_NO = 1, J14_COM = 2, J14_NC = 3, J14_PINS = 3 };
enum { J15_PH1 = 1, J15_PH2 = 2, J15_PH3 = 3, J15_PH4 = 4, J15_CT24 = 5, J15_CT13 = 6, J15_PINS = 6 };

#define TM50_EMF_HISTORY 16             /* samples in each head run (4 us) */
#define TM50_EMF_RATE    4e6            /* head run samples per second */

static inline const char *tm50_pin_name(const char *family, int pin) {
    static const char *const j6[] = { "", "HEAD 1", "HEAD CT", "HEAD 3", "ERASE", "0 GND" };
    static const char *const j10[] = { "", "LED A", "GND", "+5V", "PT E" };
    static const char *const j11[] = { "", "PINK LED A", "COM BLUE", "WHT PT C", "BLACK" };
    static const char *const j14[] = { "", "N.O.", "COM", "N.C." };
    static const char *const j15[] = { "", "YELLOW", "BROWN", "ORANGE", "BLACK", "RED", "RED" };
    if (!family || pin < 1) return "";
    if (!strcmp(family, TM50_HEAD_FAMILY) && pin <= J6_PINS) return j6[pin];
    if (!strcmp(family, TM50_T00_FAMILY) && pin <= J10_PINS) return j10[pin];
    if (!strcmp(family, TM50_WPROT_FAMILY) && pin <= J11_PINS) return j11[pin];
    if (!strcmp(family, TM50_ENABLE_FAMILY) && pin <= J14_PINS) return j14[pin];
    if (!strcmp(family, TM50_STEPPER_FAMILY) && pin <= J15_PINS) return j15[pin];
    return "";
}

#endif
