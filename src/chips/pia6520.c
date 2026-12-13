/* pia6520.c - Motorola/MOS 6520 Peripheral Interface Adapter core. */
#include "pia6520.h"
#include <string.h>

void pia6520_reset(pia6520_t *p) {
    uint8_t ca1 = p->ca1_prev, cb1 = p->cb1_prev;
    memset(p, 0, sizeof(*p));
    p->ca1_prev = ca1;
    p->cb1_prev = cb1;
}

void pia6520_edges(pia6520_t *p, int ca1, int ca2_in, int cb1, int cb2_in) {
    /* CA1 edge detection: CRA bit 1 selects rising (1) or falling (0) edge. */
    int ca1_rise = (p->cra & 0x02) != 0;
    if ((ca1 != p->ca1_prev) && (ca1 == ca1_rise)) {
        p->irqa1 = 1;
        if ((p->cra & 0x38) == 0x20) p->ca2_pulse = 0; /* handshake restore */
    }
    p->ca1_prev = (uint8_t)ca1;

    /* CA2 edge detector, CRA bit 4 selects rising (1) or falling (0); ca2_edge is the level it last
     * took. While CA2 is an input it follows the line and an active edge sets IRQA2. While CA2 is
     * an output IRQA2 is held clear and the detector only takes changes away from the active level,
     * so an active edge stays pending and flags once CA2 is an input again with the line at the
     * selected level: 110, 111, 01x raises bit 6 (AHRM 2.5, spurious interrupts). */
    int ca2_active = (p->cra >> 4) & 1;
    if (!(p->cra & 0x20)) {
        if (ca2_in != p->ca2_edge) {
            if (ca2_in == ca2_active) p->irqa2 = 1;
            p->ca2_edge = (uint8_t)ca2_in;
        }
    } else if (ca2_in != p->ca2_in_prev && ca2_in != ca2_active) {
        p->ca2_edge = (uint8_t)ca2_in;
    }
    p->ca2_in_prev = (uint8_t)ca2_in;

    /* CB1 edge detection: CRB bit 1 selects rising (1) or falling (0). */
    int cb1_rise = (p->crb & 0x02) != 0;
    if ((cb1 != p->cb1_prev) && (cb1 == cb1_rise)) {
        p->irqb1 = 1;
        if ((p->crb & 0x38) == 0x20) p->cb2_pulse = 0;
    }
    p->cb1_prev = (uint8_t)cb1;

    /* CB2 edge detector, CRB bit 4 selects the edge. An active edge sets IRQB2 in every mode; while
     * CB2 is an output the flag is hidden and cleared whenever the line leaves the active level,
     * so a 110, 111 rise followed by any input mode raises bit 6 (AHRM 2.5, spurious interrupts). */
    if ((cb2_in != p->cb2_in_prev) && (cb2_in == ((p->crb >> 4) & 1)))
        p->irqb2 = 1;
    p->cb2_in_prev = (uint8_t)cb2_in;
    if ((p->crb & 0x20) && cb2_in != ((p->crb >> 4) & 1))
        p->irqb2 = 0;

    /* Clear single-cycle read/write pulses. */
    if ((p->cra & 0x38) == 0x28 && p->ca2_pulse) p->ca2_pulse = 0;
    if ((p->crb & 0x38) == 0x28 && p->cb2_pulse) p->cb2_pulse = 0;
}

uint8_t pia6520_read(pia6520_t *p, uint8_t rs, uint8_t pa_pins, uint8_t pb_pins) {
    switch (rs & 3) {
    case 0:
        if (p->cra & 0x04) {
            p->irqa1 = p->irqa2 = 0;
            if ((p->cra & 0x30) == 0x20) p->ca2_pulse = 1;
            return (p->ora & p->ddra) | (pa_pins & ~p->ddra);
        }
        return p->ddra;
    case 1:
        return (p->cra & 0x3F) | (p->irqa1 ? 0x80 : 0) | (p->irqa2 ? 0x40 : 0);
    case 2:
        if (p->crb & 0x04) {
            p->irqb1 = p->irqb2 = 0;
            /* Port B on 6520 reads output latch directly for output pins. */
            return (p->orb & p->ddrb) | (pb_pins & ~p->ddrb);
        }
        return p->ddrb;
    case 3:
    default:
        return (p->crb & 0x3F) | (p->irqb1 ? 0x80 : 0) | ((p->irqb2 && !(p->crb & 0x20)) ? 0x40 : 0);
    }
}

void pia6520_write(pia6520_t *p, uint8_t rs, uint8_t data) {
    switch (rs & 3) {
    case 0:
        if (p->cra & 0x04) p->ora = data;
        else               p->ddra = data;
        break;
    case 1:
        /* The CA2 output latch is high in input mode and follows bit 3 in 11x; 10x keeps it.
         * IRQA2 is held clear while CA2 is an output. */
        if (!(data & 0x20)) p->ca2_pulse = 0;
        else if (data & 0x10) p->ca2_pulse = !(data & 0x08);
        p->cra = data & 0x3F;
        if (p->cra & 0x20) p->irqa2 = 0;
        break;
    case 2:
        if (p->crb & 0x04) {
            p->orb = data;
            if ((p->crb & 0x30) == 0x20) p->cb2_pulse = 1;
        } else {
            p->ddrb = data;
        }
        break;
    case 3: {
        /* The CB2 output latch works as CA2's. Turning CB2 into an output clears IRQB2 and the
         * detector starts from the level now driven. */
        bool was_out = (p->crb & 0x20) != 0;
        if (!(data & 0x20)) p->cb2_pulse = 0;
        else if (data & 0x10) p->cb2_pulse = !(data & 0x08);
        p->crb = data & 0x3F;
        if ((p->crb & 0x20) && !was_out) {
            p->irqb2 = 0;
            p->cb2_in_prev = (uint8_t)pia6520_cb2_out(p);
        }
        break;
    }
    }
}

bool pia6520_irqa(const pia6520_t *p) {
    return (p->irqa1 && (p->cra & 0x01)) ||
           (p->irqa2 && !(p->cra & 0x20) && (p->cra & 0x08));
}

bool pia6520_irqb(const pia6520_t *p) {
    return (p->irqb1 && (p->crb & 0x01)) ||
           (p->irqb2 && !(p->crb & 0x20) && (p->crb & 0x08));
}

int pia6520_ca2_out(const pia6520_t *p) {
    if (!(p->cra & 0x20)) return -1;
    if (p->cra & 0x10) return (p->cra & 0x08) ? 1 : 0;
    return p->ca2_pulse ? 0 : 1;
}

int pia6520_cb2_out(const pia6520_t *p) {
    if (!(p->crb & 0x20)) return -1;
    if (p->crb & 0x10) return (p->crb & 0x08) ? 1 : 0;
    return p->cb2_pulse ? 0 : 1;
}
