/* floppy_power.h - port family "floppy-power-4": the 4 pin DC power connector of a 5.25 inch
 * floppy drive (AMP Mate-N-Lok; the drive's J2).
 *
 * Pins from the TEAC FD-55BV specification, table 103 (p. 125, PDF p. 27): 1 +12 V, 2 0 V,
 * 3 0 V, 4 +5 V; the Shugart SA455/SA465 Reference Manual, table 2-1 (PDF p. 26) agrees: 1 +12 V,
 * 2 +12 V return, 3 +5 V return, 4 +5 V, the two returns tied together on the drive's board.
 * On the supply's side out[] is what each terminal holds up (DRIVE(S_SUPPLY, ...) while on,
 * nothing while off); the drive reads in[].
 *
 * The existing "supply-5-12" family (links/supply_leads.h) carries the same rails but is three
 * screw leads of a KIM-1 supply, not this connector; a cable joins one family only, so a drive's
 * J2 has a family of its own. */
#ifndef LINKS_FLOPPY_POWER_H
#define LINKS_FLOPPY_POWER_H

#define FLOPPY_POWER_FAMILY "floppy-power-4"
enum { FPWR_12V = 1, FPWR_GND_12 = 2, FPWR_GND_5 = 3, FPWR_5V = 4, FPWR_PINS = 4 };

static inline const char *fpwr_pin_name(int pin) {
    static const char *const names[FPWR_PINS + 1] = { "", "+12V", "GND", "GND", "+5V" };
    return pin >= 1 && pin <= FPWR_PINS ? names[pin] : "";
}

#endif
