/* reg78xx.h - the 78xx three-terminal positive regulator (7805, 7812) as an analog part.
 *
 *   1 IN   2 GND   3 OUT     (TO-220, ST L78 data sheet DS0422 Rev 38, figure 2)
 *
 * The numbers are the L7805C and L7812C columns of ST's L78 data sheet (tables 10 and 15, "Typ."
 * where given, else the limit named below). The 1050 carries a uA7805 and an L7812CV (Sams
 * Computerfacts CD13, Q7 and Q8); Atari's drawing says only "7805" and "7812". ST's table stands
 * in for the uA7805 too: the 7805 is the same part from every maker, the TI/Fairchild uA7805
 * sheet was not fetched.
 *
 * What it does, per sample:
 *   in regulation   out = vo + (in - vi_test) * 10^(-svr/20): the nominal output with the input's
 *                   ripple let through by the supply voltage rejection (SVR, 120 Hz, min.)
 *   in dropout      out = in - vd, once in - out falls below the dropout voltage (2 V at 1 A,
 *                   the only point the table gives; used at every current)
 *   overloaded      the output current held at the short-circuit peak (2.2 A): the output falls
 *                   to what the load takes at that current
 *   input current   the output current plus the quiescent current (8 mA, the table's maximum: no
 *                   typical value is printed for the C parts), while the input is above 0 V.
 * Not modelled: foldback to Isc at a large input-output difference (0.75 A / 0.35 A at VI = 35 V),
 * thermal shutdown, line and load regulation (within the tolerance), noise, the output's own
 * transient response. The 7812 and the 78M12 of the 810 differ (0.5 A part): this is not that. */
#ifndef CHIPS_REG78XX_H
#define CHIPS_REG78XX_H

typedef struct {
    const char *part;
    double vo;          /* output voltage, typ. (V) */
    double vo_min, vo_max;  /* over IO = 5 mA..1 A and the line range (V) */
    double vi_test;     /* the table's input voltage (V) */
    double vd;          /* dropout voltage at 1 A, typ. (V) */
    double iq;          /* quiescent current, max. (A) */
    double iscp;        /* short-circuit peak current, typ. (A) */
    double isc35;       /* short-circuit current at VI = 35 V, typ. (A): not used, see above */
    double svr_db;      /* supply voltage rejection at 120 Hz, min. (dB) */
} reg78xx_spec_t;

extern const reg78xx_spec_t REG_L7805C, REG_L7812C;

typedef struct {
    const reg78xx_spec_t *spec;
    double vout;        /* the last output (V above GND) */
    double iout;        /* the last output current (A) */
    double iin;         /* the last input current (A) */
    int    fault;       /* REG_OK, REG_OPEN_IN, REG_OPEN_GND, REG_REMOVED */
} reg78xx_t;

enum { REG_OK = 0, REG_OPEN_IN, REG_OPEN_GND, REG_REMOVED };

void reg78xx_init(reg78xx_t *r, const reg78xx_spec_t *spec);
/* The output voltage the part holds for an input of vin (V above its GND pin) and an output
 * current last seen of iout (A); also sets r->iin. A part with a lifted IN or GND or pulled out
 * holds nothing: returns a negative value (the output is let go). */
double reg78xx_eval(reg78xx_t *r, double vin, double iout);

#endif
