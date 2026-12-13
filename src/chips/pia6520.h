/* pia6520.h - Motorola/MOS 6520 Peripheral Interface Adapter (A102 on Atari 800).
 *
 * Pinout (40-pin DIP):
 *   1=VSS, 2..9=PA0..PA7, 10..17=PB0..PB7, 18=CB1, 19=CB2, 20=VCC,
 *   21=R/W, 22=CS0, 23=/CS2, 24=CS1, 25=ENABLE(PHI2), 26..33=D7..D0,
 *   34=/RESET, 35=RS1, 36=RS0, 37=/IRQB, 38=/IRQA, 39=CA2, 40=CA1. */
#ifndef PIA6520_H
#define PIA6520_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t ora, ddra, cra;
    uint8_t orb, ddrb, crb;
    uint8_t irqa1, irqa2;
    uint8_t irqb1, irqb2;
    uint8_t ca1_prev, cb1_prev;
    uint8_t ca2_in_prev, cb2_in_prev;
    uint8_t ca2_edge;       /* CA2 level the edge detector last took */
    uint8_t ca2_pulse, cb2_pulse;
    bool    out_en;
    uint8_t out_data;
} pia6520_t;

void    pia6520_reset(pia6520_t *pia);
uint8_t pia6520_read(pia6520_t *pia, uint8_t rs, uint8_t pa_pins, uint8_t pb_pins);
void    pia6520_write(pia6520_t *pia, uint8_t rs, uint8_t data);
void    pia6520_edges(pia6520_t *pia, int ca1, int ca2_in, int cb1, int cb2_in);

bool    pia6520_irqa(const pia6520_t *pia);
bool    pia6520_irqb(const pia6520_t *pia);
/* Returns -1 if CA2/CB2 is configured as input (Hi-Z), else 0 or 1. */
int     pia6520_ca2_out(const pia6520_t *pia);
int     pia6520_cb2_out(const pia6520_t *pia);

#endif
