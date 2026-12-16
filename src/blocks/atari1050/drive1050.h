/* drive1050.h - the Atari 1050's main board and mechanism run as one closed box: the chips, the
 * head carriage, the spindle and the diskette, stepped one 1 MHz drive clock at a time.
 *
 * The parts, as the official schematic (FSM FD100330 sheets 1-4, read into a1050_dev's
 * netlist_official) wires them:
 *   U9  6507 (chips/m6502.h) at 1 MHz, 13 address lines (everything repeats every 8K)
 *   U10 4K ROM (2732 with JP2/JP4, or 2332 with JP1/JP3): /CE = /A12, so $1000-$1FFF
 *   U8  6810: CS0 = /A12, /CS1 = A7, /CS2 = A12, /CS4 = A9, /CS5 = A10: $0000-$007F (+ A8, A11)
 *   U7  6532 (chips/riot6532.h): CS1 = A7, /CS2 = U12 NAND(/A12, /A10), /RS = A9
 *       RAM $0080-$00FF, registers $0280-$029F (+ A8, A11 and the unused register bits)
 *   U13 WD2793 (chips/wd279x.h): /CS = U12 NAND(A10, /A12): $0400-$0403 (+ mirrors to $07FF)
 *   U4  555 power-on reset: N RESET low until C33 (0.47 uF) has discharged through R49 (100K)
 *       to a third of +5 V: RC ln 3 = 51.6 ms
 * RIOT ports (sheet 2 pin wiring; HRM table 69):
 *   PA0/PA1 drive select S2 (D1 = both open), PA3 N MOTOR CONTROL (0 = spindle on), PA4 ENP,
 *   PA5 /DDEN (1 = FM), PA6 = /IRQ = the FDC's /IP (the firmware's index pulse), PA7 = DRQ
 *   PB0 DATA OUT -> U1 -> SIO pin 3 (non-inverted), PB1 N VCC RDY (0 = computer on), PB2-PB5
 *   NS04..NS01 -> U3/U2 (UDN5713M: an output sinks while its input is low; strobe = /N RESET via
 *   U11), PB6 N DATA IN (SIO pin 5 inverted), PB7 N CMD (1 while SIO pin 7 is low)
 *
 * The mechanism is the Tandon TM50-1 as blocks/tm50 models it, run here in the same box:
 *   stepper    the same pull-and-damping model as tm50.c (step_ms, settle_ms, friction, stop),
 *              phase k (NS0k+1) holding half tracks k, k+4, ...; integrated every 10 us
 *   track 00   the flag blocks the light below t00_edge half tracks; lit, Q5 pulls /TR00 low
 *              (HRM 10.16: the FDC sees TR00 when the head is NOT on track 0 or 0.5)
 *   wprot      a tab over the notch blocks the light: /WPRT low
 *   lever      down: READY high, the disk clamped and turning with the hub, the head loaded
 *   head       on a half track position within a quarter of it; tracks lie at even positions
 * The spindle is behavioural: with PA3 low the hub approaches rpm_set (288) with a first-order
 * lag (spin_ms); off, it runs down with the same lag. The full servo (U5 LM2917, Q4, Q6, the
 * TM50 spindle motor, blocks/lm2917 and blocks/tm50_spindle) is not stepped here.
 *
 * Read chain (fast path): the surface under the head is read by flux.h's behavioural head (pulse
 * crowding, noise, a comparator slice; head_gain, head_noise); each pulse goes to the FDC's
 * RAW READ at its time. This stands for U22, U23, U24, U19, U20 and U18A, which
 * blocks/atari1050/rw1050.c models part by part; with those whole, every flux reversal gives
 * one RAW READ pulse a fixed 3.2 us later (rw1050's test), so only the constant delay differs.
 * While the write chain is busy (WG, and U15A's INT WRT BUSY for rw1050_nominal_widths' 918 us
 * after it) the read chain gives no pulses.
 *
 * Write chain (fast path): each WD pulse toggles U18B, which reverses the head current: the
 * surface under the head is magnetized one way or the other from the pulse's exact time on,
 * while WG is high. Erase (the tunnel erase on the sides of the track) has no effect on a
 * one-dimensional track and is not modelled.
 *
 * Time: drive clock n starts at n us; CLK (1 MHz) rises at n us and falls at n + 0.5 us. */
#ifndef BLOCKS_ATARI1050_DRIVE1050_H
#define BLOCKS_ATARI1050_DRIVE1050_H

#include <stdbool.h>
#include <stdint.h>

#include "m6502.h"
#include "riot6532.h"
#include "wd279x.h"
#include "flux.h"

#define D1050_CPU_HZ   1000000.0
#define D1050_SLOTS    91               /* half track positions 0..90 */
#define D1050_RESET_US 51600            /* U4: R49 C33 ln 3 */
#define D1050_HAND_US  50000            /* [?] a hand moving a diskette: 50 ms per stage */
#define D1050_MECH_US  10               /* the carriage is integrated every 10 us */

typedef struct {
    /* chips */
    m6502_t     cpu;
    uint64_t    pins;
    uint8_t     bus;                    /* the last byte on the data bus (an unselected read floats) */
    riot6532_t  riot;
    uint8_t     ram[128];               /* U8 6810 */
    uint8_t     rom[4096];              /* U10 */
    bool        rom_fitted;
    wd279x_t    fdc;
    wd279x_in_t fin;                    /* the FDC's inputs as last put to it */

    /* power and reset */
    bool        powered;
    uint32_t    reset_us;               /* N RESET held low for this many more clocks */

    /* switches and parameters */
    uint8_t     drive_code;             /* S2: 0 = D1 .. 3 = D4 */
    double      rpm_set, spin_ms;
    double      step_ms, settle_ms, friction, t00_edge;
    int         stop;
    float       head_gain, head_noise;

    /* the carriage */
    double      x, v, w2, sigma;        /* half tracks, half tracks/s; the stepper's dynamics */
    int         mech_div;

    /* the diskette */
    bool        disk_in, lever_down, wp_tab;
    flux_track_t surf[D1050_SLOTS];     /* each half track position's surface; mag NULL = blank */
    int         rev_samples;            /* samples per revolution (atr_flux's 288 RPM profile) */
    bool        written;                /* the drive wrote since the disk went in */
    /* the hand changing the diskette: 1 lever up, the old disk sliding out over the write
     * protect sensor; 2 nothing in; 3 the new disk sliding in over the sensor; then the lever
     * goes down. Each stage lasts D1050_HAND_US. */
    int         hand;
    uint32_t    hand_us;
    flux_track_t next_surf[D1050_SLOTS];
    bool        next_disk, next_wp;
    int         next_rev;

    /* the spindle and the disk under the head */
    double      rpm;
    double      disk_pos;               /* sample under the head at the start of this clock */
    flux_head_t fx;
    int         fx_slot;                /* the slot the read head last read, -1 none */
    uint32_t    pulses_given;           /* RAW READ pulses given to the FDC */

    /* the write chain */
    uint32_t    wd_seen;                /* the FDC's WD pulse count as last seen */
    double      wtog[8];                /* head current reversals (ns) in the clock just run */
    int         nwtog;
    bool        wpol;                   /* U18B: the head current's direction */
    bool        wg_was;                 /* WG high during the clock just run */
    double      wg_end_ns;              /* when WG last fell: INT WRT BUSY runs on after it */
    double      busy_ns;                /* U15A's width (rw1050_nominal_widths, K R55 C39) */
    double      wpos_prev;              /* disk_pos at the start of the clock just run */
    int         wslot_prev;             /* the slot under the head then, -1 none */

    /* the serial port */
    uint8_t     sio_tx;                 /* PB0: the level put on SIO DATA IN (1 = mark) */

    uint64_t    cycles;                 /* drive clocks since power on */

    /* "read_chain analog": the head side part by part (chain1050.h), NULL for the fast path */
    struct chain1050 *chain;
} drive1050_t;

void drive1050_init(drive1050_t *d);
void drive1050_free(drive1050_t *d);
/* The chip in U10: 4096 bytes. NULL (or len 0) takes it out: an empty socket, a floating bus. */
bool drive1050_fit_rom(drive1050_t *d, const uint8_t *rom, int len);
/* The supply comes up (power-on reset) or goes. */
void drive1050_power(drive1050_t *d, bool on);
/* Recomputes the carriage's dynamics after step_ms / settle_ms change. */
void drive1050_dynamics(drive1050_t *d);

/* One 1 MHz clock. cmd and data_out are the SIO lines (1 = high), ready the computer's +5 V on
 * pin 10. */
void drive1050_clock(drive1050_t *d, int cmd, int data_out, int ready);

/* The diskette: surfaces[] are taken over (each rev_samples long; mag NULL for a blank track).
 * While the drive runs the change takes the hand's time (lever up, out, in, lever down), so the
 * firmware sees the write protect sensor covered and uncovered as on the real drive; unpowered
 * it is done at once. */
void drive1050_insert(drive1050_t *d, flux_track_t *surfaces, int rev_samples, bool wp_tab);
void drive1050_eject(drive1050_t *d);
bool drive1050_changing(const drive1050_t *d);

/* The head side: false = the fast path above, true = the TM50-1 block and the board's read and
 * write chain part by part (chain1050.h). Switching carries the carriage and the surface over.
 * False when the parts cannot be made. */
bool drive1050_set_chain(drive1050_t *d, bool analog);

/* Inspection */
bool   drive1050_motor(const drive1050_t *d);           /* PA3 low: the spindle drive is on */
int    drive1050_halftrack(const drive1050_t *d);       /* nearest half track */
bool   drive1050_on_track(const drive1050_t *d);
bool   drive1050_in_reset(const drive1050_t *d);

#endif
