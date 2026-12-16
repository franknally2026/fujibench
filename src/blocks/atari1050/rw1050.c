/* rw1050.c - the 1050's read chain and write/erase chain: see rw1050.h.
 *
 * How the section works, one step (RW1050_DT) at a time:
 *   1. Every seated chip block is given its pins as the last step left them: logic levels from the
 *      nets, analog runs from the circuits (a node's voltage, or the current out of a pin the chip
 *      drives behind a resistance), its supply pins as levels and runs; then it settles.
 *   2. The logic nets are resolved from what the chips, the rest of the board (rw1050_drive) and
 *      the pull-up resistors drive, as net_sim does (drive_join; a TTL input on a net nothing
 *      drives reads high).
 *   3. The analog circuits (analog.h, backward Euler) take what the chips now drive as sources:
 *      a chip's analog run behind its pin's resistance, and a logic output into an analog node as
 *      the output stage it is (an LS totem pole, an open collector, the LM311's output). The head
 *      circuit "hw" steps every RW1050_HW_DIV steps, the others every step.
 *   4. Nets whose level an LS input takes from a voltage (TP5, and the two RC delay nodes) get
 *      their level from their node's voltage against LS_VTH.
 *
 * Electrical assumptions are marked "assumption" where they are made. Values of the parts are as
 * NOTES.md lists them, with their sources. */
#include "rw1050.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "analog.h"
#include "chips/ca3086_analog.h"
#include "links/chip_pins.h"
#include "links/tm50.h"
#include "blocks/ua733/ua733.h"
#include "blocks/ne592/ne592.h"
#include "blocks/lm311/lm311.h"
#include "blocks/ttl/ttl.h"
#include "blocks/ttl7400/ttl7400.h"
#include "blocks/sn7474/sn7474.h"
#include "blocks/sn74221/sn74221.h"
#include "blocks/sn74123/sn74123.h"

/* ------------------------------------------------------------------------ */
/* Pins' and parts' electrical models                                        */
/* ------------------------------------------------------------------------ */

#define LS_VTH    1.3     /* an LS input's switching point, V: typical, between VIL 0.8 and VIH 2.0 (assumption) */
#define LS_VOH    3.4     /* LS output high: typical VOH (TI SDLS213B p.8) */
#define LS_ROH    120.0   /* behind its "120 ohm NOM" pull-up (SDLS213B p.4) */
#define LS_VOL    0.1     /* LS output low: 0.1 V behind 35 ohm, the typical 0.25 V at 4 mA (p.8) (assumption) */
#define LS_ROL    35.0
#define OC_VOL    0.1     /* 7406 output low: 0.1 V behind 12 ohm, about 0.4 V at 25 mA (assumption) */
#define OC_ROL    12.0
#define CMP_VOL   0.1     /* LM311 output low: 0.1 V behind 20 ohm (assumption) */
#define CMP_ROL   20.0
#define T555_VOH  4.3     /* U4 pin 3 high, as Sams CD13 measured it on this board */
#define T555_ROH  50.0    /* assumption */
#define T555_VOL  0.1     /* assumption */
#define T555_ROL  10.0    /* assumption */
#define V5_MIN    4.5     /* +5 V counts as on for a TTL chip */
#define V12_MIN   9.0     /* +12VF counts as on for the LM311's level-read supply pin */

/* The head on J6 (links/tm50.h): the TM50's read/write winding, 7.3 + 7.3 ohm about its centre
 * tap, and its erase coil, 1.5 ohm (Sams CD13 p.6). The mechanism offers no electrical parts on
 * its port, so the board puts these in its head circuit while the J6 link is in. Its inductance
 * is not given anywhere that was read, so it is left out. */
#define HEAD_R_HALF   7.3
#define HEAD_R_ERASE  1.5
/* What the J6 levels tell the mechanism (links/tm50.h): an end of the winding counts as pulled low
 * (S_STRONG) while more than HEAD_I_ON flows out of the head through it, the erase pin likewise,
 * and the centre tap as held high (S_STRONG) while it is above HEAD_V_CT. Assumptions, set between
 * what the read switch draws through each end (about 1 mA, both ends alike, which the mechanism
 * takes as no write current) and the write current (about 3.9 mA, one end) and erase current
 * (tens of mA). */
#define HEAD_I_ON     2e-3
#define HEAD_V_CT     3.0

/* 2N4403 (Q1, Q3): is from a VBE of about 0.78 V at 80 mA, bf between the data sheet's hFE
 * limits (100-300 at 150 mA, onsemi 2N4403/D p.2), cje/cjc its Ceb/Ccb maxima (30, 8.5 pF);
 * br and vaf are assumptions. */
static const an_bjt_model_t BJT_2N4403 = { 1e-14, 150.0, 2.0, 100.0, 30e-12, 8.5e-12 };

/* the circuits: the head ("hw": head, read diode switch, write current switches, +6 V, +12VS),
 * the read amplifiers ("rd"), and the pulse shaping with the one-shots' timing ("dl") */
enum { CK_HW, CK_RD, CK_DL, CK_N };

/* ------------------------------------------------------------------------ */
/* The nets                                                                  */
/* ------------------------------------------------------------------------ */

typedef struct {
    const char *name;
    int  ck;            /* the circuit holding its node, or -1 */
    bool a2d;           /* an LS input reads its voltage */
    const char *pull;   /* a pull-up resistor to +5 V on a logic net */
} netdef_t;

static const netdef_t NETS[] = {
    { "GND", -1, false, NULL },
    /* the head circuit */
    { "+5V", CK_HW, false, NULL }, { "+12VF", CK_HW, false, NULL }, { "+12VS", CK_HW, false, NULL },
    { "+6V", CK_HW, false, NULL }, { "N_Q2_B", CK_HW, false, NULL }, { "N_Q2_C", CK_HW, false, NULL },
    { "N_Q2_E", CK_HW, false, NULL }, { "N_CR9_A", CK_HW, false, NULL },
    { "HEAD_1", CK_HW, false, NULL }, { "HEAD_CT", CK_HW, false, NULL }, { "HEAD_3", CK_HW, false, NULL },
    { "ERASE_COIL", CK_HW, false, NULL }, { "N_CR6_K", CK_HW, false, NULL }, { "N_CR7_K", CK_HW, false, NULL },
    { "N_U22_1", CK_HW, false, NULL }, { "N_U22_14", CK_HW, false, NULL }, { "N_U17_8", CK_HW, false, NULL },
    { "N_U21_1", CK_HW, false, NULL }, { "N_U21_5", CK_HW, false, NULL }, { "N_R25_1", CK_HW, false, NULL },
    { "N_U21_2", CK_HW, false, NULL }, { "N_U21_4", CK_HW, false, NULL }, { "N_CR8_K", CK_HW, false, NULL },
    { "N_U21_3", CK_HW, false, NULL }, { "N_U21_14", CK_HW, false, NULL }, { "N_U21_12", CK_HW, false, NULL },
    { "N_U21_9", CK_HW, false, NULL }, { "N_U21_6", CK_HW, false, NULL }, { "N_U21_8", CK_HW, false, NULL },
    { "N_Q1_B", CK_HW, false, NULL }, { "INT_WRT_BUSY", CK_HW, false, "R1" }, { "NWRT", CK_HW, false, NULL },
    { "N_U17_10", CK_HW, false, NULL }, { "N_RESET", CK_HW, false, NULL },
    /* the read amplifiers */
    { "N_U22_4", CK_RD, false, NULL }, { "N_U22_11", CK_RD, false, NULL }, { "N_U22_7", CK_RD, false, NULL },
    { "N_U22_8", CK_RD, false, NULL }, { "N_L1_1", CK_RD, false, NULL }, { "N_L2_1", CK_RD, false, NULL },
    { "N_C7_1", CK_RD, false, NULL }, { "N_C8_1", CK_RD, false, NULL }, { "TP1", CK_RD, false, NULL },
    { "TP2", CK_RD, false, NULL }, { "N_U23_4", CK_RD, false, NULL }, { "N_U23_11", CK_RD, false, NULL },
    { "N_R16_2", CK_RD, false, NULL }, { "N_L3_2", CK_RD, false, NULL }, { "N_U23_7", CK_RD, false, NULL },
    { "N_U23_8", CK_RD, false, NULL }, { "TP3", CK_RD, false, NULL }, { "TP4", CK_RD, false, NULL },
    /* the pulse shaping and the one-shots' timing */
    { "TP5", CK_DL, true, NULL }, { "N_U19_13", CK_DL, true, NULL }, { "N_U18_5", CK_DL, false, NULL },
    { "N_U19_1", CK_DL, true, NULL }, { "N_U20_14", CK_DL, false, NULL }, { "N_U20_15", CK_DL, false, NULL },
    { "N_U15_6", CK_DL, false, NULL }, { "N_U15_7", CK_DL, false, NULL }, { "N_U15_14", CK_DL, false, NULL },
    { "N_U15_15", CK_DL, false, NULL },
    /* logic only */
    { "WRITE_DATA", -1, false, NULL }, { "ERASE", -1, false, NULL }, { "N_U17_2", -1, false, "R30" },
    { "N_U18_8", -1, false, NULL }, { "WRITE_TRANS", -1, false, NULL }, { "N_INT_WRT_BUSY", -1, false, NULL },
    { "N_U15_5", -1, false, NULL }, { "N_U15_10", -1, false, "R53" }, { "N_U19_11", -1, false, NULL },
    { "TP16", -1, false, NULL }, { "N_U18_4", -1, false, "R38" }, { "READ_DATA", -1, false, NULL },
    { "N_READ_DATA", -1, false, NULL },
};
#define NNETS ((int)(sizeof NETS / sizeof NETS[0]))

/* the nets the rest of the board drives, and the output stage each is (for the circuits) */
enum { DRV_LS, DRV_OC, DRV_CMP, DRV_555, DRV_LOGIC };
static const struct { const char *net; int stage; } EXTERNAL[] = {
    { "NWRT", DRV_LS },          /* U16 pin 10, 74LS04 */
    { "N_RESET", DRV_555 },      /* U4 pin 3, LM555 */
    { "WRITE_DATA", DRV_LOGIC }, /* U13 pin 31 */
    { "ERASE", DRV_LOGIC },      /* U11 pin 1 */
};
#define NEXT ((int)(sizeof EXTERNAL / sizeof EXTERNAL[0]))

/* ------------------------------------------------------------------------ */
/* The discrete parts                                                        */
/* ------------------------------------------------------------------------ */

enum { M_NONE, M_1N4446, M_Z47, M_Z62, M_Z33, M_2N4403, M_2N4124 };

typedef struct {
    const char *ref;
    int kind;           /* AN_R, AN_C, AN_L, AN_D, AN_Z, AN_NPN, AN_PNP; -1: a pull-up on a logic net */
    int ck;
    const char *n[3];   /* R/C/L/D/Z: a, b (diode: anode, cathode); BJT: C, B, E */
    double value;
    int model;
} partdef_t;

/* Values: Atari sheet 1 / sheet 3 as read (netlist_official), except where NOTES.md says why not. */
static const partdef_t PARTS[] = {
    { "R1",  AN_R, CK_HW, { "+5V", "INT_WRT_BUSY" }, 4.7e3, 0 },
    { "R2",  AN_R, CK_HW, { "ERASE_COIL", "N_U17_10" }, 150, 0 },
    { "R3",  AN_R, CK_HW, { "HEAD_CT", "GND" }, 8.25e3, 0 },
    { "R4",  AN_R, CK_HW, { "N_Q1_B", "N_U21_8" }, 4.3e3, 0 },
    { "R5",  AN_R, CK_HW, { "N_Q1_B", "+12VS" }, 2.2e3, 0 },
    { "R6",  AN_R, CK_HW, { "+12VS", "+6V" }, 360, 0 },
    { "R7",  AN_R, CK_HW, { "N_U17_8", "N_CR6_K" }, 4.75e3, 0 },
    { "R8",  AN_R, CK_HW, { "N_U17_8", "N_CR7_K" }, 4.75e3, 0 },
    { "R9",  AN_R, CK_HW, { "+12VF", "N_U22_14" }, 15.0e3, 0 },
    { "R10", AN_R, CK_HW, { "N_U17_8", "+12VF" }, 8.25e3, 0 },
    { "R11", AN_R, CK_HW, { "+12VF", "N_U22_1" }, 15.0e3, 0 },
    { "R20", AN_R, CK_HW, { "INT_WRT_BUSY", "N_U21_6" }, 22e3, 0 },
    { "R21", AN_R, CK_HW, { "N_U21_9", "GND" }, 10e3, 0 },
    { "R22", AN_R, CK_HW, { "NWRT", "N_U21_9" }, 22e3, 0 },
    { "R23", AN_R, CK_HW, { "N_U21_1", "N_R25_1" }, 2.2e3, 0 },
    { "R24", AN_R, CK_HW, { "N_U21_5", "N_R25_1" }, 2.2e3, 0 },
    { "R25", AN_R, CK_HW, { "N_R25_1", "+12VF" }, 47e3, 0 },
    { "R26", AN_R, CK_HW, { "N_U21_12", "+12VS" }, 22e3, 0 },
    { "R27", AN_R, CK_HW, { "N_U21_4", "N_CR8_K" }, 750, 0 },
    { "R28", AN_R, CK_HW, { "N_U21_2", "N_CR8_K" }, 750, 0 },
    { "R29", AN_R, CK_HW, { "N_CR8_K", "+12VS" }, 270, 0 },
    { "R31", AN_R, CK_HW, { "+12VF", "N_Q2_C" }, 180, 0 },
    { "R32", AN_R, CK_HW, { "+5V", "N_Q2_B" }, 1e3, 0 },
    { "R33", AN_R, CK_HW, { "N_CR9_A", "GND" }, 100, 0 },
    { "R35", AN_R, CK_HW, { "+12VS", "GND" }, 1e3, 0 },
    { "R40", AN_R, CK_HW, { "N_U21_3", "N_U21_14" }, 1.0e3, 0 },
    { "C3",  AN_C, CK_HW, { "N_CR6_K", "N_CR7_K" }, 47e-12, 0 },
    { "C6",  AN_C, CK_HW, { "+6V", "GND" }, 0.01e-6, 0 },
    { "C13", AN_C, CK_HW, { "+6V", "GND" }, 0.01e-6, 0 },
    { "C22", AN_C, CK_HW, { "+6V", "GND" }, 0.01e-6, 0 },
    { "C23", AN_C, CK_HW, { "+12VS", "GND" }, 0.01e-6, 0 },
    { "CR1", AN_D, CK_HW, { "HEAD_1", "N_CR6_K" }, 0, M_1N4446 },
    { "CR2", AN_D, CK_HW, { "HEAD_3", "N_CR7_K" }, 0, M_1N4446 },
    { "CR3", AN_D, CK_HW, { "HEAD_1", "N_U21_1" }, 0, M_1N4446 },
    { "CR4", AN_D, CK_HW, { "HEAD_3", "N_U21_5" }, 0, M_1N4446 },
    { "CR5", AN_D, CK_HW, { "+6V", "HEAD_CT" }, 0, M_1N4446 },        /* anode: see rw1050_variant_t */
    { "CR6", AN_D, CK_HW, { "N_U22_1", "N_CR6_K" }, 0, M_1N4446 },
    { "CR7", AN_D, CK_HW, { "N_U22_14", "N_CR7_K" }, 0, M_1N4446 },
    { "CR8", AN_Z, CK_HW, { "GND", "N_CR8_K" }, 0, M_Z47 },
    { "CR9", AN_Z, CK_HW, { "N_CR9_A", "N_Q2_E" }, 0, M_Z33 },
    { "CR10", AN_D, CK_HW, { "ERASE_COIL", "HEAD_CT" }, 0, M_1N4446 },
    { "CR11", AN_Z, CK_HW, { "GND", "+6V" }, 0, M_Z62 },
    { "CR23", AN_D, CK_HW, { "N_Q2_B", "N_RESET" }, 0, M_1N4446 },
    { "Q1",  AN_PNP, CK_HW, { "HEAD_CT", "N_Q1_B", "+12VS" }, 0, M_2N4403 },
    { "Q2",  AN_NPN, CK_HW, { "N_Q2_C", "N_Q2_B", "N_Q2_E" }, 0, M_2N4124 },
    { "Q3",  AN_PNP, CK_HW, { "+12VS", "N_Q2_C", "+12VF" }, 0, M_2N4403 },

    { "C2",  AN_C, CK_RD, { "N_U22_4", "N_U22_11" }, 0.68e-6, 0 },    /* Sams; see rw1050_variant_t */
    { "R12", AN_R, CK_RD, { "N_U22_7", "N_L1_1" }, 1e3, 0 },
    { "R13", AN_R, CK_RD, { "N_U22_8", "N_L2_1" }, 1e3, 0 },
    { "C4",  AN_C, CK_RD, { "N_L1_1", "N_L2_1" }, 470e-12, 0 },
    { "L1",  AN_L, CK_RD, { "N_L1_1", "N_C7_1" }, 390e-6, 0 },
    { "L2",  AN_L, CK_RD, { "N_L2_1", "N_C8_1" }, 390e-6, 0 },
    { "C5",  AN_C, CK_RD, { "N_C7_1", "N_C8_1" }, 68e-12, 0 },
    { "C7",  AN_C, CK_RD, { "N_C7_1", "TP1" }, 0.47e-6, 0 },
    { "C8",  AN_C, CK_RD, { "N_C8_1", "TP2" }, 0.47e-6, 0 },
    { "R14", AN_R, CK_RD, { "TP1", "+6V" }, 1e3, 0 },
    { "R15", AN_R, CK_RD, { "+6V", "TP2" }, 1e3, 0 },
    { "R16", AN_R, CK_RD, { "N_U23_4", "N_R16_2" }, 1.8e3, 0 },
    { "L3",  AN_L, CK_RD, { "N_R16_2", "N_L3_2" }, 270e-6, 0 },
    { "C9",  AN_C, CK_RD, { "N_L3_2", "N_U23_11" }, 330e-12, 0 },
    { "C11", AN_C, CK_RD, { "N_U23_7", "TP3" }, 0.47e-6, 0 },
    { "C10", AN_C, CK_RD, { "N_U23_8", "TP4" }, 0.47e-6, 0 },
    { "R17", AN_R, CK_RD, { "TP3", "+6V" }, 1e3, 0 },
    { "R18", AN_R, CK_RD, { "+6V", "TP4" }, 1e3, 0 },

    { "R19", AN_R, CK_DL, { "+5V", "TP5" }, 1e3, 0 },
    { "R36", AN_R, CK_DL, { "TP5", "N_U19_13" }, 390, 0 },
    { "C16", AN_C, CK_DL, { "N_U19_13", "GND" }, 470e-12, 0 },
    { "R37", AN_R, CK_DL, { "N_U18_5", "N_U19_1" }, 270, 0 },
    { "C18", AN_C, CK_DL, { "N_U19_1", "GND" }, 1000e-12, 0 },
    { "R39", AN_R, CK_DL, { "+5V", "N_U20_15" }, 10e3, 0 },
    { "C17", AN_C, CK_DL, { "N_U20_14", "N_U20_15" }, 270e-12, 0 },
    { "R54", AN_R, CK_DL, { "+5V", "N_U15_7" }, 13.3e3, 0 },
    { "C38", AN_C, CK_DL, { "N_U15_6", "N_U15_7" }, 0.1e-6, 0 },
    { "R55", AN_R, CK_DL, { "+5V", "N_U15_15" }, 28.7e3, 0 },
    { "C39", AN_C, CK_DL, { "N_U15_14", "N_U15_15" }, 0.1e-6, 0 },

    /* pull-ups on logic nets: they matter only as there or not there */
    { "R30", -1, -1, { "+5V", "N_U17_2" }, 1e3, 0 },
    { "R38", -1, -1, { "+5V", "N_U18_4" }, 1e3, 0 },
    { "R53", -1, -1, { "+5V", "N_U15_10" }, 1e3, 0 },
};
#define NPARTS ((int)(sizeof PARTS / sizeof PARTS[0]))

/* ------------------------------------------------------------------------ */
/* The chips                                                                 */
/* ------------------------------------------------------------------------ */

/* pin kinds: i logic input; o LS totem-pole output; c 7406 open collector; k LM311 open collector;
 * p supply (level and run); a analog input (the node's voltage); e emitter (a voltage behind re,
 * presented the current out of it); q amplifier output (a voltage behind ro); v timing pin (a
 * voltage behind the chip's pin resistance while the chip puts one out; presented its node's
 * voltage). Pins not listed are not connected. */
typedef struct { int pin; char kind; const char *net; } pm_t;
enum { MK_733, MK_592, MK_311, MK_86, MK_221, MK_74, MK_06, MK_123 };

static const pm_t MAP_U22[] = { {1,'a',"N_U22_1"}, {4,'e',"N_U22_4"}, {5,'p',"GND"}, {7,'q',"N_U22_7"},
    {8,'q',"N_U22_8"}, {10,'p',"+12VF"}, {11,'e',"N_U22_11"}, {14,'a',"N_U22_14"}, {0,0,NULL} };
static const pm_t MAP_U23[] = { {1,'a',"TP1"}, {4,'e',"N_U23_4"}, {5,'p',"GND"}, {7,'q',"N_U23_7"},
    {8,'q',"N_U23_8"}, {10,'p',"+12VF"}, {11,'e',"N_U23_11"}, {14,'a',"TP2"}, {0,0,NULL} };
static const pm_t MAP_U24[] = { {1,'p',"GND"}, {2,'a',"TP3"}, {3,'a',"TP4"}, {4,'p',"GND"}, {5,'p',"+12VF"},
    {6,'p',"+12VF"}, {7,'k',"TP5"}, {8,'p',"+12VF"}, {0,0,NULL} };
static const pm_t MAP_U19[] = { {1,'i',"N_U19_1"}, {2,'i',"N_U18_5"}, {3,'o',"READ_DATA"}, {7,'p',"GND"},
    {8,'o',"N_READ_DATA"}, {9,'i',"READ_DATA"}, {10,'i',"N_U18_4"}, {11,'o',"N_U19_11"}, {12,'i',"TP5"},
    {13,'i',"N_U19_13"}, {14,'p',"+5V"}, {0,0,NULL} };
static const pm_t MAP_U20[] = { {1,'i',"GND"}, {2,'i',"N_U19_11"}, {3,'i',"N_INT_WRT_BUSY"}, {4,'o',"TP16"},
    {8,'p',"GND"}, {14,'v',"N_U20_14"}, {15,'v',"N_U20_15"}, {16,'p',"+5V"}, {0,0,NULL} };
static const pm_t MAP_U18[] = { {1,'i',"N_INT_WRT_BUSY"}, {2,'i',"TP5"}, {3,'i',"TP16"}, {4,'i',"N_U18_4"},
    {5,'o',"N_U18_5"}, {7,'p',"GND"}, {8,'o',"N_U18_8"}, {9,'o',"WRITE_TRANS"}, {10,'i',"N_U17_2"},
    {11,'i',"WRITE_DATA"}, {12,'i',"N_U18_8"}, {13,'i',"N_U17_2"}, {14,'p',"+5V"}, {0,0,NULL} };
static const pm_t MAP_U17[] = { {1,'i',"NWRT"}, {2,'c',"N_U17_2"}, {3,'i',"N_U18_8"}, {4,'c',"N_U21_4"},
    {5,'i',"WRITE_TRANS"}, {6,'c',"N_U21_2"}, {7,'p',"GND"}, {8,'c',"N_U17_8"}, {9,'i',"NWRT"},
    {10,'c',"N_U17_10"}, {11,'i',"ERASE"}, {12,'c',"N_U17_10"}, {13,'i',"ERASE"}, {14,'p',"+5V"}, {0,0,NULL} };
static const pm_t MAP_U15[] = { {1,'i',"NWRT"}, {2,'i',"WRITE_TRANS"}, {3,'i',"N_RESET"}, {4,'o',"N_INT_WRT_BUSY"},
    {5,'o',"N_U15_5"}, {6,'v',"N_U15_6"}, {7,'v',"N_U15_7"}, {8,'p',"GND"}, {9,'i',"NWRT"}, {10,'i',"N_U15_10"},
    {11,'i',"N_U15_10"}, {13,'o',"INT_WRT_BUSY"}, {14,'v',"N_U15_14"}, {15,'v',"N_U15_15"}, {16,'p',"+5V"},
    {0,0,NULL} };

static const struct { const char *ref; int maker; const pm_t *map; } CHIPS[] = {
    { "U22", MK_733, MAP_U22 }, { "U23", MK_592, MAP_U23 }, { "U24", MK_311, MAP_U24 },
    { "U19", MK_86, MAP_U19 }, { "U20", MK_221, MAP_U20 }, { "U18", MK_74, MAP_U18 },
    { "U17", MK_06, MAP_U17 }, { "U15", MK_123, MAP_U15 },
};
#define NCHIPS ((int)(sizeof CHIPS / sizeof CHIPS[0]))

static block_t *make_chip(int maker) {
    switch (maker) {
    case MK_733: return ua733_create();
    case MK_592: return ne592_create();
    case MK_311: return lm311_create();
    case MK_86:  return ttl_create(TTL_74LS86);
    case MK_221: return sn74221_create();
    case MK_74:  return sn7474_create();
    case MK_06:  return ttl7400_create(TTL_7406);
    case MK_123: return sn74123_create();
    }
    return NULL;
}

/* ------------------------------------------------------------------------ */
/* State                                                                     */
/* ------------------------------------------------------------------------ */

/* a source in a circuit: an output stage, a chip's analog run, a rail */
typedef struct {
    int  ck, elem;
    bool on;
    double v, r;
} src_t;

typedef struct {
    int  k;             /* package pin */
    char kind;
    int  net;
    bool open;          /* lifted */
    int  src;           /* index into rw->src, or -1 */
    double r;           /* the resistance behind the chip's run on this pin */
    pin_run_t in;       /* what the board presents on it */
} spin_t;

typedef struct {
    const char *ref;
    block_t *chip;
    bool removed;
    int  n;
    spin_t pin[16];
} seat_t;

typedef struct {
    const netdef_t *def;
    int  node;          /* in def->ck's circuit */
    drive_t ext;        /* the rest of the board */
    int  ext_stage, ext_src;
    bool level;
    double v;
    int  pull_part;     /* index into PARTS, or -1 */
    int  mirror_ck[CK_N], mirror_src[CK_N];   /* a rail repeated in another circuit as a source */
} net_t;

#define MAX_SRC 48

struct rw1050 {
    port_t   *j6;
    rw1050_variant_t var;
    an_ckt_t  ck[CK_N];
    double    ck_dt[CK_N];
    ps_t      ck_at[CK_N];
    bool      ck_ok[CK_N];
    net_t     net[NNETS];
    seat_t    seat[NCHIPS];
    src_t     src[MAX_SRC];
    int       nsrc;
    char      names[MAX_SRC][20];
    int       part_elem[NPARTS];       /* element index in its circuit, or -1 */
    int       part_fault[NPARTS];      /* AN_OK... for the pull-ups */
    double    part_value0[NPARTS];     /* each part's value as built */
    double    v5, v12f;
    int       rail5_src, rail12_src;
    int       u21_elem;                /* U21's Q1 in the head circuit (Q2..Q5 follow) */
    /* the head */
    int       e_head_a, e_head_b, e_head_e;
    bool      head_in;
    double    emf_a, emf_b, ia, ib, ie;
    ps_t      t;
    uint64_t  steps;
    rw1050_probe_fn probe;
    void     *probe_ctx;
};

/* ------------------------------------------------------------------------ */
/* Building                                                                  */
/* ------------------------------------------------------------------------ */

static int net_index(const rw1050_t *rw, const char *name) {
    (void)rw;
    for (int i = 0; i < NNETS; i++) if (!strcmp(NETS[i].name, name)) return i;
    return -1;
}

static int node_in(rw1050_t *rw, int ck, const char *name) {
    if (!strcmp(name, "GND")) return 0;
    return an_node(&rw->ck[ck], name);
}

/* A source from `node` to ground: ideal (r = 0, with its current as an unknown) or behind r. */
static int add_src(rw1050_t *rw, int ck, int node, double r, const char *name) {
    if (rw->nsrc >= MAX_SRC) return -1;
    int i = rw->nsrc++;
    snprintf(rw->names[i], sizeof rw->names[i], "%s", name);
    src_t *s = &rw->src[i];
    s->ck = ck;
    s->elem = an_add(&rw->ck[ck], AN_V, rw->names[i], node, 0, 0, 0.0);
    if (s->elem < 0) return -1;
    rw->ck[ck].e[s->elem].p[0] = r;
    rw->ck[ck].e[s->elem].fault = AN_OPEN;
    s->on = false;
    s->v = 0;
    s->r = r;
    return i;
}

static void set_src(rw1050_t *rw, int i, bool on, double v, double r) {
    if (i < 0) return;
    src_t *s = &rw->src[i];
    an_ckt_t *c = &rw->ck[s->ck];
    an_elem_t *e = &c->e[s->elem];
    if (!on) {
        if (s->on) { e->fault = AN_OPEN; s->on = false; an_changed(c); }
        return;
    }
    if (!s->on) { e->fault = AN_OK; s->on = true; an_changed(c); }
    if (r != s->r) { e->p[0] = r; s->r = r; an_changed(c); }
    e->value = v;
    s->v = v;
}

/* An output stage's drive into a node. */
static void set_stage(rw1050_t *rw, int src, int stage, drive_t d) {
    if (src < 0) return;
    bool strong = DRV_STRENGTH(d) >= S_STRONG, hi = DRV_LEVEL(d);
    switch (stage) {
    case DRV_LS:  set_src(rw, src, strong, hi ? LS_VOH : LS_VOL, hi ? LS_ROH : LS_ROL); break;
    case DRV_OC:  set_src(rw, src, strong && !hi, OC_VOL, OC_ROL); break;
    case DRV_CMP: set_src(rw, src, strong && !hi, CMP_VOL, CMP_ROL); break;
    case DRV_555: set_src(rw, src, strong, hi ? T555_VOH : T555_VOL, hi ? T555_ROH : T555_ROL); break;
    default: break;
    }
}

static bool build_circuits(rw1050_t *rw) {
    for (int c = 0; c < CK_N; c++) {
        an_init(&rw->ck[c]);
        rw->ck[c].be = true;
        rw->ck_dt[c] = RW1050_DT * 1e-12 * (c == CK_HW ? RW1050_HW_DIV : 1);
    }
    for (int i = 0; i < NNETS; i++) {
        net_t *n = &rw->net[i];
        n->def = &NETS[i];
        n->node = n->def->ck >= 0 ? node_in(rw, n->def->ck, n->def->name) : -1;
        n->ext = DRV_Z;
        n->ext_src = -1;
        n->ext_stage = DRV_LOGIC;
        n->pull_part = -1;
        n->level = true;
        n->v = NAN;
        for (int c = 0; c < CK_N; c++) n->mirror_ck[c] = n->mirror_src[c] = -1;
    }
    /* the parts */
    for (int p = 0; p < NPARTS; p++) {
        const partdef_t *d = &PARTS[p];
        rw->part_elem[p] = -1;
        rw->part_fault[p] = AN_OK;
        if (d->kind < 0) {
            int ni = net_index(rw, d->n[1]);
            if (ni >= 0) rw->net[ni].pull_part = p;
            continue;
        }
        an_ckt_t *c = &rw->ck[d->ck];
        int a = node_in(rw, d->ck, d->n[0]), b = node_in(rw, d->ck, d->n[1]);
        int k = d->n[2] ? node_in(rw, d->ck, d->n[2]) : 0;
        if (a < 0 || b < 0 || k < 0) return false;
        const char *n0 = d->n[0];
        if (!strcmp(d->ref, "CR5") && rw->var.cr5_on_5v) { n0 = "+5V"; a = node_in(rw, d->ck, n0); }
        double value = d->value;
        if (!strcmp(d->ref, "C2") && rw->var.c2_68pf) value = 68e-12;
        int e = an_add(c, d->kind, d->ref, a, b, k, value);
        if (e < 0) return false;
        rw->part_elem[p] = e;
        rw->part_value0[p] = value;
        switch (d->model) {
        case M_1N4446: c->e[e].dio = AN_1N4148; break;    /* the 1N4148 family; assumption */
        case M_Z47:    c->e[e].dio = an_zener(4.7); break;
        case M_Z62:    c->e[e].dio = an_zener(6.2); break;
        case M_Z33:    c->e[e].dio = an_zener(3.3); break;
        case M_2N4403: c->e[e].bjt = BJT_2N4403; break;
        case M_2N4124: c->e[e].bjt = AN_2N3904; break;    /* a like small NPN; assumption */
        default: break;
        }
        if (d->kind == AN_R) {
            int ni = net_index(rw, d->n[1]);
            if (!strcmp(d->n[0], "+5V") && ni >= 0 && NETS[ni].pull && !strcmp(NETS[ni].pull, d->ref))
                rw->net[ni].pull_part = p;
        }
    }
    /* U21, the transistor array: pins as sheet 1 has them (11 and 12 joined, 7, 10, 13 grounded) */
    {
        static const char *const u21_net[15] = { NULL, "N_U21_1", "N_U21_2", "N_U21_3", "N_U21_4", "N_U21_5",
            "N_U21_6", "GND", "N_U21_8", "N_U21_9", "GND", "N_U21_12", "N_U21_12", "GND", "N_U21_14" };
        static const char *const u21_ref[5] = { "U21.Q1", "U21.Q2", "U21.Q3", "U21.Q4", "U21.Q5" };
        int node[15] = { 0 };
        for (int k = 1; k <= 14; k++) node[k] = node_in(rw, CK_HW, u21_net[k]);
        rw->u21_elem = ca3086_stamp(&rw->ck[CK_HW], node, u21_ref);
        if (rw->u21_elem < 0) return false;
    }
    /* the head on J6 */
    {
        an_ckt_t *c = &rw->ck[CK_HW];
        int h1 = node_in(rw, CK_HW, "HEAD_1"), ct = node_in(rw, CK_HW, "HEAD_CT");
        int h3 = node_in(rw, CK_HW, "HEAD_3"), er = node_in(rw, CK_HW, "ERASE_COIL");
        rw->e_head_a = an_add(c, AN_V, "J6.A", h1, ct, 0, 0.0);
        rw->e_head_b = an_add(c, AN_V, "J6.B", h3, ct, 0, 0.0);
        rw->e_head_e = an_add(c, AN_R, "J6.E", ct, er, 0, HEAD_R_ERASE);
        if (rw->e_head_a < 0 || rw->e_head_b < 0 || rw->e_head_e < 0) return false;
        c->e[rw->e_head_a].p[0] = c->e[rw->e_head_b].p[0] = HEAD_R_HALF;
        c->e[rw->e_head_e].value = HEAD_R_ERASE;
        c->e[rw->e_head_a].fault = c->e[rw->e_head_b].fault = c->e[rw->e_head_e].fault = AN_OPEN;
        rw->head_in = false;
    }
    /* the rails */
    rw->rail5_src = add_src(rw, CK_HW, node_in(rw, CK_HW, "+5V"), 0, "+5V");
    rw->rail12_src = add_src(rw, CK_HW, node_in(rw, CK_HW, "+12VF"), 0, "+12VF");
    int i5 = net_index(rw, "+5V"), i6 = net_index(rw, "+6V");
    rw->net[i5].mirror_ck[CK_DL] = CK_DL;
    rw->net[i5].mirror_src[CK_DL] = add_src(rw, CK_DL, node_in(rw, CK_DL, "+5V"), 0, "DL.+5V");
    rw->net[i6].mirror_ck[CK_RD] = CK_RD;
    rw->net[i6].mirror_src[CK_RD] = add_src(rw, CK_RD, node_in(rw, CK_RD, "+6V"), 0, "RD.+6V");
    /* the rest of the board's drivers into the head circuit */
    for (int x = 0; x < NEXT; x++) {
        int ni = net_index(rw, EXTERNAL[x].net);
        net_t *n = &rw->net[ni];
        n->ext_stage = EXTERNAL[x].stage;
        if (n->def->ck >= 0 && EXTERNAL[x].stage != DRV_LOGIC) {
            char nm[20];
            snprintf(nm, sizeof nm, "%s.ext", EXTERNAL[x].net);
            n->ext_src = add_src(rw, n->def->ck, n->node, 1.0, nm);
        }
    }
    return rw->rail5_src >= 0 && rw->rail12_src >= 0;
}

static bool seat_chips(rw1050_t *rw) {
    for (int s = 0; s < NCHIPS; s++) {
        seat_t *st = &rw->seat[s];
        st->ref = CHIPS[s].ref;
        st->chip = make_chip(CHIPS[s].maker);
        if (!st->chip) return false;
        snprintf(st->chip->name, sizeof st->chip->name, "%s", st->ref);
        port_t *p = &st->chip->ports[0];
        for (int k = 1; k <= p->npins; k++) p->in[k] = DRIVE(S_Z, 1);   /* not connected: a TTL input floats high */
        st->n = 0;
        for (const pm_t *m = CHIPS[s].map; m->pin; m++) {
            spin_t *sp = &st->pin[st->n++];
            memset(sp, 0, sizeof *sp);
            sp->k = m->pin;
            sp->kind = m->kind;
            sp->net = net_index(rw, m->net);
            sp->src = -1;
            if (sp->net < 0) return false;
            const net_t *n = &rw->net[sp->net];
            char nm[20];
            snprintf(nm, sizeof nm, "%s.%d", st->ref, m->pin);
            switch (m->kind) {
            case 'e': case 'q': case 'v':
                if (n->def->ck < 0) return false;
                sp->r = m->kind == 'q' ? VIDAMP_RO_OHMS
                      : m->kind == 'e' ? vidamp_re_ohms(CHIPS[s].maker == MK_733 ? &VIDAMP_UA733 : &VIDAMP_NE592)
                      : CHIPS[s].maker == MK_221 ? SN74221_R_PIN : SN74123_R_PIN;
                sp->src = add_src(rw, n->def->ck, n->node, sp->r, nm);
                if (sp->src < 0) return false;
                break;
            case 'o': case 'c': case 'k':
                if (n->def->ck >= 0) {
                    sp->src = add_src(rw, n->def->ck, n->node, 1.0, nm);
                    if (sp->src < 0) return false;
                }
                break;
            default: break;
            }
            sp->in.rate = 1e9;
        }
    }
    return true;
}

rw1050_t *rw1050_create(port_t *j6, const rw1050_variant_t *v) {
    rw1050_t *rw = calloc(1, sizeof *rw);
    if (!rw) return NULL;
    rw->j6 = j6;
    if (v) rw->var = *v;
    if (!build_circuits(rw) || !seat_chips(rw)) { rw1050_destroy(rw); return NULL; }
    rw->v5 = 5.0;
    rw->v12f = 12.0;
    for (int i = 0; i < NNETS; i++) {
        const char *nm = NETS[i].name;
        if (!strcmp(nm, "NWRT") || !strcmp(nm, "N_RESET")) rw->net[i].ext = DRV_HI;
        if (!strcmp(nm, "WRITE_DATA") || !strcmp(nm, "ERASE")) rw->net[i].ext = DRV_LO;
    }
    return rw;
}

void rw1050_destroy(rw1050_t *rw) {
    if (!rw) return;
    for (int s = 0; s < NCHIPS; s++)
        if (rw->seat[s].chip) rw->seat[s].chip->cls->destroy(rw->seat[s].chip);
    for (int c = 0; c < CK_N; c++) an_free(&rw->ck[c]);
    free(rw);
}

/* ------------------------------------------------------------------------ */
/* One step                                                                  */
/* ------------------------------------------------------------------------ */

static bool rail_on(const rw1050_t *rw, const char *net) {
    if (!strcmp(net, "+5V")) return rw->v5 >= V5_MIN;
    if (!strcmp(net, "+12VF")) return rw->v12f >= V12_MIN;
    return false;
}

static double rail_v(const rw1050_t *rw, const char *net) {
    if (!strcmp(net, "+5V")) return rw->v5;
    if (!strcmp(net, "+12VF")) return rw->v12f;
    return 0.0;
}

static void present(rw1050_t *rw, seat_t *st) {
    port_t *p = &st->chip->ports[0];
    for (int i = 0; i < st->n; i++) {
        spin_t *sp = &st->pin[i];
        const net_t *n = &rw->net[sp->net];
        pin_run_t *r = &sp->in;
        r->n = 0;
        r->sum = 0;
        if (sp->open) {
            /* a lifted pin: a TTL input floats high, a lifted ground floats up to the supply */
            p->in[sp->k] = (sp->kind == 'p' && !strcmp(n->def->name, "GND")) || sp->kind == 'i' ? DRIVE(S_Z, 1) : DRV_Z;
            port_present_run(p, sp->k, r);
            continue;
        }
        switch (sp->kind) {
        case 'i':
            p->in[sp->k] = DRIVE(S_STRONG, n->level);
            break;
        case 'p':
            if (!strcmp(n->def->name, "GND")) { p->in[sp->k] = DRIVE(S_SUPPLY, 0); r->v[0] = 0; r->n = 1; }
            else {
                bool on = rail_on(rw, n->def->name);
                p->in[sp->k] = on ? DRIVE(S_SUPPLY, 1) : DRV_Z;
                if (rail_v(rw, n->def->name) > 0.1) { r->v[0] = (float)rail_v(rw, n->def->name); r->n = 1; }
            }
            r->at = rw->t;
            break;
        case 'a': case 'v': case 'q':
            p->in[sp->k] = DRV_Z;
            if (n->def->ck >= 0 && rw->ck_ok[n->def->ck] && !isnan(n->v)) {
                r->v[0] = (float)n->v;
                r->n = 1;
                r->at = rw->ck_at[n->def->ck];
            }
            break;
        case 'e':
            p->in[sp->k] = DRV_Z;
            if (sp->src >= 0 && rw->src[sp->src].on && rw->ck_ok[n->def->ck]) {
                double i_out = (rw->src[sp->src].v - n->v) / sp->r;
                r->v[0] = (float)i_out;
                r->n = 1;
                r->sum = 1;
                r->at = rw->ck_at[n->def->ck];
            }
            break;
        default:
            p->in[sp->k] = DRV_Z;
            break;
        }
        port_present_run(p, sp->k, r);
    }
}

/* What the chip now puts out on its analog pins and its outputs into analog nodes. */
static void take_outputs(rw1050_t *rw, seat_t *st) {
    port_t *p = &st->chip->ports[0];
    for (int i = 0; i < st->n; i++) {
        spin_t *sp = &st->pin[i];
        if (sp->src < 0) continue;
        bool gone = st->removed || sp->open;
        switch (sp->kind) {
        case 'e': case 'q': case 'v': {
            const pin_run_t *r = p->run ? &p->run[sp->k] : NULL;
            bool on = !gone && r && r->n > 0 && !r->sum;
            set_src(rw, sp->src, on, on ? r->v[r->n - 1] : 0.0, sp->r);
        } break;
        case 'o': set_stage(rw, sp->src, DRV_LS, gone ? DRV_Z : p->out[sp->k]); break;
        case 'c': set_stage(rw, sp->src, DRV_OC, gone ? DRV_Z : p->out[sp->k]); break;
        case 'k': set_stage(rw, sp->src, DRV_CMP, gone ? DRV_Z : p->out[sp->k]); break;
        default: break;
        }
    }
}

static bool pull_ok(const rw1050_t *rw, const net_t *n) {
    if (n->pull_part < 0 || rw->v5 < V5_MIN) return false;
    int p = n->pull_part;
    if (PARTS[p].kind < 0) return rw->part_fault[p] == AN_OK;
    const an_elem_t *e = &rw->ck[PARTS[p].ck].e[rw->part_elem[p]];
    return e->fault == AN_OK || e->fault == AN_SHORT;
}

static void resolve_nets(rw1050_t *rw) {
    static drive_t d[NNETS];
    for (int i = 0; i < NNETS; i++) d[i] = rw->net[i].ext;
    for (int s = 0; s < NCHIPS; s++) {
        seat_t *st = &rw->seat[s];
        if (st->removed) continue;
        const port_t *p = &st->chip->ports[0];
        for (int i = 0; i < st->n; i++) {
            const spin_t *sp = &st->pin[i];
            if (sp->open || (sp->kind != 'o' && sp->kind != 'c' && sp->kind != 'k')) continue;
            d[sp->net] = drive_join(d[sp->net], p->out[sp->k]);
        }
    }
    for (int i = 0; i < NNETS; i++) {
        net_t *n = &rw->net[i];
        if (!strcmp(n->def->name, "GND")) { n->level = false; continue; }
        if (n->def->a2d) continue;
        drive_t x = d[i];
        if (pull_ok(rw, n)) x = drive_join(x, DRV_PULLUP);
        n->level = DRV_STRENGTH(x) > S_Z ? DRV_LEVEL(x) : true;
    }
    /* the output stages of the rest of the board into the head circuit */
    for (int i = 0; i < NNETS; i++)
        if (rw->net[i].ext_src >= 0) set_stage(rw, rw->net[i].ext_src, rw->net[i].ext_stage, rw->net[i].ext);
}

static void head_inputs(rw1050_t *rw) {
    an_ckt_t *c = &rw->ck[CK_HW];
    bool in = rw->j6 && rw->j6->link;
    an_elem_t *ea = &c->e[rw->e_head_a], *eb = &c->e[rw->e_head_b], *ee = &c->e[rw->e_head_e];
    if (in != rw->head_in) {
        int f = in ? AN_OK : AN_OPEN;
        ea->fault = eb->fault = ee->fault = f;
        rw->head_in = in;
        an_changed(c);
    }
    if (!in) { rw->emf_a = rw->emf_b = 0; return; }
    double e[2] = { 0, 0 };
    static const int pins[2] = { J6_HEAD_1, J6_HEAD_3 };
    for (int j = 0; j < 2; j++) {
        const pin_run_t *r = port_in_run(rw->j6, pins[j]);
        if (!r || !r->n || r->sum || r->rate <= 0) continue;
        /* the sample nearest this step's time; before the run, its first; after it, its last */
        double x = ((double)rw->t - (double)r->at) * r->rate * 1e-12;
        long i = x <= 0 ? 0 : lround(x);
        if (i >= r->n) i = r->n - 1;
        e[j] = r->v[i];
    }
    ea->value = rw->emf_a = e[0];
    eb->value = rw->emf_b = e[1];
}

/* The head currents from the head circuit, and the J6 levels they amount to (links/tm50.h). */
static void head_outputs(rw1050_t *rw) {
    an_ckt_t *c = &rw->ck[CK_HW];
    double vct = 0;
    if (!rw->head_in) { rw->ia = rw->ib = rw->ie = 0; }
    else {
        const an_elem_t *ea = &c->e[rw->e_head_a], *ee = &c->e[rw->e_head_e];
        vct = an_v(c, ea->n[1]);
        rw->ia = (rw->emf_a - (an_v(c, ea->n[0]) - vct)) / ea->p[0];
        rw->ib = (rw->emf_b - (an_v(c, c->e[rw->e_head_b].n[0]) - vct)) / ea->p[0];
        rw->ie = (vct - an_v(c, ee->n[1])) / ee->value;
    }
    if (!rw->j6) return;
    drive_t *o = rw->j6->out;
    for (int k = 1; k <= J6_PINS; k++) o[k] = DRV_Z;
    if (!rw->head_in) return;
    o[J6_GND] = DRIVE(S_SUPPLY, 0);
    if (vct > HEAD_V_CT) o[J6_CT] = DRV_HI;
    if (rw->ia > HEAD_I_ON) o[J6_HEAD_1] = DRV_LO;
    if (rw->ib > HEAD_I_ON) o[J6_HEAD_3] = DRV_LO;
    if (rw->ie > HEAD_I_ON) o[J6_ERASE] = DRV_LO;
}

static void rails(rw1050_t *rw) {
    set_src(rw, rw->rail5_src, rw->v5 > 0.05, rw->v5, 0);
    set_src(rw, rw->rail12_src, rw->v12f > 0.05, rw->v12f, 0);
    for (int i = 0; i < NNETS; i++) {
        net_t *n = &rw->net[i];
        for (int c = 0; c < CK_N; c++) {
            if (n->mirror_src[c] < 0) continue;
            double v = !strcmp(n->def->name, "+5V") ? rw->v5 : n->v;
            set_src(rw, n->mirror_src[c], v > 0.05 && !isnan(v), isnan(v) ? 0 : v, 0);
        }
    }
}

static void read_back(rw1050_t *rw, int ck) {
    for (int i = 0; i < NNETS; i++) {
        net_t *n = &rw->net[i];
        if (n->def->ck != ck) continue;
        n->v = rw->ck_ok[ck] ? an_v(&rw->ck[ck], n->node) : NAN;
        if (n->def->a2d) n->level = !isnan(n->v) && n->v > LS_VTH;
    }
}

static void settle_chips(rw1050_t *rw) {
    for (int s = 0; s < NCHIPS; s++) {
        seat_t *st = &rw->seat[s];
        if (st->removed) continue;
        present(rw, st);
        st->chip->now = rw->t;
        st->chip->cls->settle(st->chip);
    }
    for (int s = 0; s < NCHIPS; s++) take_outputs(rw, &rw->seat[s]);
    resolve_nets(rw);
    rails(rw);
}

static void step(rw1050_t *rw) {
    rw->t += RW1050_DT;
    rw->steps++;
    bool hw = rw->steps % RW1050_HW_DIV == 0;
    settle_chips(rw);
    for (int c = 0; c < CK_N; c++) {
        if (c == CK_HW && !hw) continue;
        if (c == CK_HW) head_inputs(rw);
        rw->ck_ok[c] = an_tran_step(&rw->ck[c]);
        rw->ck_at[c] = rw->t;
        read_back(rw, c);
        if (c == CK_HW) head_outputs(rw);
    }
    if (rw->probe) rw->probe(rw->probe_ctx, rw, rw->t);
}

/* ------------------------------------------------------------------------ */
/* The board's calls                                                         */
/* ------------------------------------------------------------------------ */

void rw1050_power(rw1050_t *rw, double v5, double v12f) {
    rw->v5 = v5 > 0 ? v5 : 0;
    rw->v12f = v12f > 0 ? v12f : 0;
}

const char *rw1050_drive(rw1050_t *rw, const char *net, drive_t d) {
    for (int x = 0; x < NEXT; x++) {
        if (strcmp(EXTERNAL[x].net, net)) continue;
        rw->net[net_index(rw, net)].ext = d;
        return NULL;
    }
    return "the rest of the board does not drive that net";
}

bool rw1050_start(rw1050_t *rw) {
    for (int c = 0; c < CK_N; c++) rw->ck_ok[c] = false;
    bool ok = true;
    for (int it = 0; it < 4; it++) {
        settle_chips(rw);
        if (rw->head_in || (rw->j6 && rw->j6->link)) head_inputs(rw);
        ok = true;
        for (int c = 0; c < CK_N; c++) {
            rw->ck_ok[c] = an_dc(&rw->ck[c]);
            rw->ck_at[c] = rw->t;
            ok = ok && rw->ck_ok[c];
            read_back(rw, c);
        }
        rails(rw);
    }
    for (int c = 0; c < CK_N; c++) an_tran_begin(&rw->ck[c], rw->ck_dt[c]);
    return ok;
}

void rw1050_run(rw1050_t *rw, ps_t until) {
    while (rw->t + RW1050_DT <= until) step(rw);
}

ps_t rw1050_now(const rw1050_t *rw) { return rw->t; }

void rw1050_set_probe(rw1050_t *rw, rw1050_probe_fn fn, void *ctx) {
    rw->probe = fn;
    rw->probe_ctx = ctx;
}

int rw1050_net(const rw1050_t *rw, const char *name) { return net_index(rw, name); }

double rw1050_volts(const rw1050_t *rw, int net) {
    return net >= 0 && net < NNETS ? rw->net[net].v : NAN;
}

int rw1050_level(const rw1050_t *rw, int net) {
    return net >= 0 && net < NNETS ? rw->net[net].level : -1;
}

void rw1050_head_currents(const rw1050_t *rw, double *ia, double *ib, double *ie) {
    if (ia) *ia = rw->ia;
    if (ib) *ib = rw->ib;
    if (ie) *ie = rw->ie;
}

static int part_index(const char *ref) {
    for (int p = 0; p < NPARTS; p++) if (!strcmp(PARTS[p].ref, ref)) return p;
    return -1;
}

static double part_value(const rw1050_t *rw, const char *ref) {
    int p = part_index(ref);
    if (p < 0 || PARTS[p].kind < 0) return NAN;
    const an_elem_t *e = &rw->ck[PARTS[p].ck].e[rw->part_elem[p]];
    if (e->fault == AN_OPEN || e->fault == AN_REMOVED) return PARTS[p].kind == AN_C ? 0.0 : INFINITY;
    if (e->fault == AN_SHORT) return PARTS[p].kind == AN_C ? INFINITY : 0.0;
    return e->value;
}

void rw1050_nominal_widths(const rw1050_t *rw, double *read_window, double *wrt_busy, double *erase_delay) {
    if (read_window) *read_window = log(2.0) * part_value(rw, "R39") * part_value(rw, "C17");
    if (wrt_busy) *wrt_busy = SN74123_K * part_value(rw, "R55") * part_value(rw, "C39");
    if (erase_delay) *erase_delay = SN74123_K * part_value(rw, "R54") * part_value(rw, "C38");
}

/* "12k", "4.7K", "330p", "0.1u", ".68u", "390uH", "1M": a number with an SI prefix. */
static bool parse_value(const char *s, double *out) {
    char *end;
    double v = strtod(s, &end);
    if (end == s) return false;
    switch (*end) {
    case 'p': v *= 1e-12; break;
    case 'n': v *= 1e-9; break;
    case 'u': v *= 1e-6; break;
    case 'm': v *= 1e-3; break;
    case 'k': case 'K': v *= 1e3; break;
    case 'M': v *= 1e6; break;
    default: break;
    }
    *out = v;
    return v > 0;
}

const char *rw1050_fault(rw1050_t *rw, const char *spec) {
    char ref[16];
    const char *sep = strpbrk(spec, ":=");
    if (!sep || sep == spec || (size_t)(sep - spec) >= sizeof ref) return "a fault reads REF:what, REF.PIN:open or REF=value";
    memcpy(ref, spec, (size_t)(sep - spec));
    ref[sep - spec] = 0;
    const char *what = sep + 1;
    char *dot = strchr(ref, '.');
    int pin = 0;
    if (dot) { *dot = 0; pin = atoi(dot + 1); }

    for (int s = 0; s < NCHIPS; s++) {
        seat_t *st = &rw->seat[s];
        if (strcmp(st->ref, ref)) continue;
        if (*sep == '=') return "a chip has no value";
        if (pin) {
            for (int i = 0; i < st->n; i++) {
                if (st->pin[i].k != pin) continue;
                if (!strcmp(what, "open")) st->pin[i].open = true;
                else if (!strcmp(what, "ok")) st->pin[i].open = false;
                else return "a pin can be open or ok";
                return NULL;
            }
            return "that pin is not connected on this board";
        }
        if (!strcmp(what, "removed")) st->removed = true;
        else if (!strcmp(what, "ok")) st->removed = false;
        else return "a chip can be removed or ok";
        if (st->removed) {
            port_t *p = &st->chip->ports[0];
            for (int k = 1; k <= p->npins; k++) { p->out[k] = DRV_Z; pin_drive_no_samples(p, k); }
        }
        take_outputs(rw, st);
        return NULL;
    }
    if (!strcmp(ref, "U21")) {          /* the transistor array, in the head circuit */
        if (*sep == '=' || pin) return "U21 can be removed or ok";
        int f;
        if (!strcmp(what, "removed")) f = AN_REMOVED;
        else if (!strcmp(what, "ok")) f = AN_OK;
        else return "U21 can be removed or ok";
        an_ckt_t *c = &rw->ck[CK_HW];
        for (int q = 0; q < 5; q++) c->e[rw->u21_elem + q].fault = f;
        an_changed(c);
        return NULL;
    }
    int p = part_index(ref);
    if (p < 0) return "no such part in the read and write chains";
    if (pin) return "pin faults are for chips";
    if (PARTS[p].kind < 0) {
        if (!strcmp(what, "open") || !strcmp(what, "removed")) rw->part_fault[p] = AN_OPEN;
        else if (!strcmp(what, "ok")) rw->part_fault[p] = AN_OK;
        else return "a pull-up can be open, removed or ok";
        return NULL;
    }
    an_ckt_t *c = &rw->ck[PARTS[p].ck];
    an_elem_t *e = &c->e[rw->part_elem[p]];
    if (*sep == '=') {
        double v;
        if (!parse_value(what, &v)) return "not a value";
        e->value = v;
    } else if (!strcmp(what, "open")) e->fault = AN_OPEN;
    else if (!strcmp(what, "removed")) e->fault = AN_REMOVED;
    else if (!strcmp(what, "short")) e->fault = AN_SHORT;
    else if (!strcmp(what, "ok")) { e->fault = AN_OK; e->value = rw->part_value0[p]; }
    else return "a part can be open, short, removed, ok or =value";
    an_changed(c);
    return NULL;
}
