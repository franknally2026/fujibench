/* floppy34.h - port family "floppy-34": the 34 pin Shugart/PC floppy drive interface.
 *
 * The signal connector of a 5.25 inch minifloppy drive (a card edge, J1 on the drive) and the
 * 34 pin header on a controller board that its ribbon plugs into (the XF551's JP4, a PC's FDC
 * header). Pin numbers and names from two drive manuals, which agree on every signal pin:
 *   Shugart SA455/SA465 Reference Manual 39409-1 (Oct 1984), figure 2-1, PDF p. 21;
 *   TEAC FD-55BV specification, table 102 (p. 114 of the document, PDF p. 16).
 * Every odd pin is ground (0 V). On the even pins:
 *     2  reserved/spare (SA455 "spare signal line", TEAC "reserved, open"); on a PC AT this pin
 *        carries the controller's density select (/REDWC) [not in either manual: unconfirmed]
 *     4  IN USE (TEAC, an input used only with the drive's IU strap; SA455 "spare (in use)")
 *     6  DRIVE SELECT 3 (TEAC numbering; DRIVE SELECT 4 in Shugart's numbering 1-4)
 *     8  INDEX/SECTOR             10 DRIVE SELECT 0         12 DRIVE SELECT 1
 *    14  DRIVE SELECT 2           16 MOTOR ON               18 DIRECTION SELECT
 *    20  STEP                     22 WRITE DATA             24 WRITE GATE
 *    26  TRACK 00                 28 WRITE PROTECT          30 READ DATA
 *    32  SIDE ONE SELECT          34 READY (TEAC "READY/OPEN", by strap; on a PC AT the drive's
 *        /DISK CHANGE [not in either manual: unconfirmed])
 * Every signal is low true (TEAC 1-8-3: "LOW level of the signals is TRUE"). The controller
 * drives the inputs with open collector drivers; the drive terminates them (a 150 ohm pack on
 * the SA455, 330 ohm on the FD-55) to its +5 V. The drive's outputs are open collector (7438 on
 * the FD-55, figure 102), pulled up on the controller side. So both ends only ever pull a line
 * low; a released line is held high by the far end's resistors.
 *
 * Drives on one ribbon are told apart by which DRIVE SELECT line they answer (a strap on the
 * drive); a PC cable's twist between pins 10-16 is a property of a cable, not of this family. */
#ifndef LINKS_FLOPPY34_H
#define LINKS_FLOPPY34_H

#include <stdbool.h>

#define FLOPPY34_FAMILY "floppy-34"
#define FLOPPY34_PINS 34

enum {
    F34_RESERVED = 2, F34_IN_USE = 4, F34_DS3 = 6, F34_INDEX = 8, F34_DS0 = 10, F34_DS1 = 12,
    F34_DS2 = 14, F34_MOTOR_ON = 16, F34_DIR = 18, F34_STEP = 20, F34_WDATA = 22, F34_WGATE = 24,
    F34_TRK00 = 26, F34_WPT = 28, F34_RDATA = 30, F34_SIDE1 = 32, F34_READY = 34,
};

/* The pin of DRIVE SELECT n (0-3). */
static inline int f34_ds_pin(int n) {
    static const int pins[4] = { F34_DS0, F34_DS1, F34_DS2, F34_DS3 };
    return n >= 0 && n < 4 ? pins[n] : 0;
}

static inline bool f34_pin_ground(int pin) { return pin >= 1 && pin <= FLOPPY34_PINS && (pin & 1); }
/* Lines the controller drives toward the drive (the drive's inputs). */
static inline bool f34_pin_from_controller(int pin) {
    return pin == F34_IN_USE || pin == F34_DS3 || pin == F34_DS0 || pin == F34_DS1 || pin == F34_DS2 ||
           pin == F34_MOTOR_ON || pin == F34_DIR || pin == F34_STEP || pin == F34_WDATA ||
           pin == F34_WGATE || pin == F34_SIDE1;
}
/* Lines the drive pulls low toward the controller (the drive's outputs). */
static inline bool f34_pin_from_drive(int pin) {
    return pin == F34_INDEX || pin == F34_TRK00 || pin == F34_WPT || pin == F34_RDATA || pin == F34_READY;
}

static inline const char *f34_pin_name(int pin) {
    static const char *const names[FLOPPY34_PINS / 2 + 1] = {
        "", "RESERVED", "/IN USE", "/DS3", "/INDEX", "/DS0", "/DS1", "/DS2", "/MOTOR ON", "/DIR",
        "/STEP", "/WRITE DATA", "/WRITE GATE", "/TRACK 00", "/WRITE PROTECT", "/READ DATA",
        "/SIDE 1", "/READY" };
    if (pin < 1 || pin > FLOPPY34_PINS) return "";
    return pin & 1 ? "GND" : names[pin / 2];
}

#endif
